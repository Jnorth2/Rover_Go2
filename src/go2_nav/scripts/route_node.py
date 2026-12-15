#!/usr/bin/env python3
"""
Walks routes of GPS waypoints through Nav2. Runs on the robot.

The groundstation's web map (go2_map_ui.py) sends a whole route once; from then on
everything happens here. While a route is being walked, the groundstation has to be
heard every link_timeout seconds, or the robot stops.

    /route/start      go2_control_interface/StartRoute
    /route/stop       std_srvs/Trigger
    /route/heartbeat  std_msgs/Empty, from the groundstation
    /route/status     latched std_msgs/String with JSON: id, state (idle, running, stopped,
                      failed, done), msg, idx (point being walked to), points, strict,
                      remaining (m)

Waypoints stay in lat/lon and are converted to the map frame with the latest /georef.
"""
import json
import math
import signal
import time

import rclpy
import tf2_ros
from action_msgs.msg import GoalStatus
from go2_control_interface.srv import StartRoute
from nav2_msgs.action import ComputePathToPose, NavigateToPose
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from std_msgs.msg import Empty, String
from std_srvs.srv import Trigger

from go2_nav.geo import Georef, LATCHED

MAX_ROUTE_POINTS = 200


class RouteFollower:
    """
    Walks a lat/lon route (waypoints, then the goal) through Nav2.

    By default waypoints only say which way to go: whoever placed them can't see what is
    there. The robot heads for the next one from wherever it is, and moves on once it is
    near it, has gone past it, or Nav2 finds no way to it. Only the goal has to be reached.

    In a strict route the robot keeps to the lines between points and has to get to every
    waypoint; the route fails at the first one it can't reach.

    Nav2 can only plan inside its global costmap, a window around the robot, so the
    route is sent as a chain of NavigateToPose goals at most route_lookahead ahead.
    A new goal preempts the last one before the robot gets there, so it keeps walking.

    start(), stop() and link_seen() only change the state; _tick does everything that
    touches Nav2.
    """

    MAX_FAILURES = 3   # in a row, without getting anywhere
    # Nav2 errors that are about the waypoint. Others, such as no progress because teleop
    # blocks Nav2, would come up with any waypoint.
    NO_WAY = (ComputePathToPose.Result.GOAL_OUTSIDE_MAP, ComputePathToPose.Result.GOAL_OCCUPIED,
              ComputePathToPose.Result.NO_VALID_PATH)
    LOST = 'Localization lost, waiting for it to come back'
    MOVE_IT = 'Move or remove it, or turn off strict waypoints'
    STILL = 'The robot is not moving. Check that it is standing (□) and Nav2 is allowed (△)'

    def __init__(self, node):
        self._node = node
        # Plus the planner's tolerance, keep this below half of the global costmap's
        # width (nav2_params.yaml)
        node.declare_parameter('route_lookahead', 16.0)  # m
        # Near enough to a waypoint to go on to the next one
        node.declare_parameter('waypoint_radius', 3.0)  # m
        # A waypoint is also done once the robot has gone past it, up to this far away
        node.declare_parameter('waypoint_pass_distance', 25.0)  # m
        # What counts as having been at a waypoint in a strict route
        node.declare_parameter('strict_waypoint_radius', 1.5)  # m
        # Stop the route when the groundstation hasn't been heard for this long (s).
        # 0 = keep going without it, when nothing on the laptop can stop the robot either.
        node.declare_parameter('link_timeout', 5.0)

        self._points = []        # [(lat, lon)], last one is the goal
        self._strict = False
        self._idx = 0            # point being walked to
        self._leg_start = None   # (lat, lon)
        self._state = 'idle'     # idle, running, stopped, failed, done
        self._msg = ''
        self._id = 0             # changes with every started route
        self._remaining = None   # m
        self._link_at = 0.0      # when the groundstation was last heard

        self._seq = 0            # latest goal sent; replies to older ones are ignored
        self._sent_at = None     # waiting for Nav2 to accept the latest goal since
        self._handle = None      # last accepted goal
        self._target = None      # map xy of the latest goal
        self._failures = 0
        self._fail_xy = None
        self._retry_at = 0.0
        self._still = None       # (xy, time) since when the robot has been there

        self._client = ActionClient(node, NavigateToPose, 'navigate_to_pose')
        node.create_timer(0.2, self._tick)

    # ---------------------------------------------------------------- commands
    def start(self, points, strict=False):
        """Start a route from the robot's position. Returns an error text or None."""
        here = self._node.robot_xy()
        start = self._node.map_to_ll(*here) if here else None
        if start is None:
            return 'Not localized yet: drive about 3 m with GPS until the map shows "Localized".'
        if not self._client.server_is_ready():
            return 'Nav2 is not running (no navigate_to_pose action).'
        self._points, self._idx, self._leg_start = points, 0, start
        self._strict = strict
        self._state, self._msg = 'running', ''
        self._id += 1
        self._remaining = None
        self._seq += 1
        self._sent_at = self._target = self._fail_xy = self._still = None
        self._failures, self._retry_at = 0, 0.0
        self.link_seen()
        return None

    def stop(self):
        if self._state == 'running':
            self._end('stopped', 'Stopped')

    def link_seen(self):
        self._link_at = time.monotonic()

    def status(self):
        return {'id': self._id, 'state': self._state, 'msg': self._msg, 'idx': self._idx,
                'points': self._points, 'strict': self._strict,
                'remaining': None if self._remaining is None else round(self._remaining)}

    # ---------------------------------------------------------------- walking
    def cancel_active(self):
        """Cancel the goal Nav2 is working on; returns the future, or None."""
        handle, self._handle = self._handle, None
        return handle.cancel_goal_async() if handle else None

    def _end(self, state, msg):
        self._state, self._msg = state, msg
        self._target = None
        self._node.get_logger().info(f'Route {state}: {msg}')

    def _tick(self):
        if self._state != 'running':
            self.cancel_active()
            return
        now = time.monotonic()
        link_timeout = self._node.get_parameter('link_timeout').value
        if 0 < link_timeout < now - self._link_at:
            self._end('stopped', f'The robot lost the laptop for {link_timeout:g} s')
            self.cancel_active()
            return
        if self._sent_at is not None:
            if now - self._sent_at > 5.0:
                self._seq += 1
                self._sent_at = None
                self._fail('Nav2 did not answer')
            return
        if now < self._retry_at:
            return
        here = self._node.robot_xy()
        if here is None:
            self._msg = self.LOST
            return
        # Nav2 retries for minutes before it gives up on a robot that doesn't move
        if self._still is None or math.dist(here, self._still[0]) > 0.3:
            self._still = (here, now)
        if self._msg in ('', self.LOST, self.STILL):
            self._msg = self.STILL if now - self._still[1] > 10.0 else ''
        if self._failures and self._fail_xy and math.dist(here, self._fail_xy) > 2.0:
            self._failures = 0    # got somewhere since the last failure

        while self._idx < len(self._points) - 1 and self._waypoint_done(here):
            self._advance('reached')
        goal = self._node.ll_to_map(*self._points[self._idx])
        # For a point inside an obstacle, Nav2 walks to the nearest free spot, but can
        # nudge there forever because the robot doesn't quite fit. (Loose waypoints
        # are done by the time the robot is this close.)
        if (now - self._still[1] > 10.0
                and math.dist(here, goal) <= self._node.get_parameter('waypoint_radius').value):
            self._stopped_at_point(here, goal)
            return
        rest = self._points[self._idx:]
        self._remaining = math.dist(here, goal) + sum(
            math.dist(self._node.ll_to_map(*a), self._node.ll_to_map(*b))
            for a, b in zip(rest, rest[1:]))

        # Aim closer after a failure: the target may have been inside an obstacle
        ahead = self._node.get_parameter('route_lookahead').value / 2 ** self._failures
        dist = math.dist(here, goal)
        if self._strict:
            target = self._ahead_on_leg(here, goal, ahead)
        elif dist <= ahead:
            target = goal
        else:   # straight towards the point, not back to the line between points
            target = (here[0] + (goal[0] - here[0]) * ahead / dist,
                      here[1] + (goal[1] - here[1]) * ahead / dist)
        # Resend once the target has moved on by a quarter of what is left to walk
        # to the current one, or by 0.5 m when close (GPS alignment improving)
        if self._target is not None and math.dist(target, self._target) <= max(
                0.5, 0.25 * math.dist(here, self._target)):
            return
        self._send(target, math.atan2(goal[1] - here[1], goal[0] - here[0]), target == goal)

    def _ahead_on_leg(self, here, goal, ahead):
        """Point on the line of the current leg that is `ahead` from the robot."""
        start = self._node.ll_to_map(*self._leg_start)
        length = math.dist(start, goal)
        if length < 1e-3:
            return goal
        ux, uy = (goal[0] - start[0]) / length, (goal[1] - start[1]) / length
        along = (here[0] - start[0]) * ux + (here[1] - start[1]) * uy
        off = math.dist(here, (start[0] + ux * along, start[1] + uy * along))
        along = max(0.0, along) + math.sqrt(max(0.0, ahead ** 2 - off ** 2))
        return goal if along >= length else (start[0] + ux * along, start[1] + uy * along)

    def _stopped_at_point(self, here, point):
        """Nav2 got as close to the current point as it can."""
        left = math.dist(here, point)
        if self._idx == len(self._points) - 1:
            self._idx = len(self._points)
            self._remaining = 0.0
            self._end('done', 'Goal reached' if left < 1.0 else
                      f'Stopped {left:.1f} m from the goal, as close as Nav2 could get')
        elif self._strict and left > self._node.get_parameter('strict_waypoint_radius').value:
            self._end('failed', f'Stopped {left:.1f} m from the waypoint, as close as Nav2 could '
                                f'get. {self.MOVE_IT}')
        else:
            self._advance('reached')

    def _waypoint_done(self, here):
        """Near the current waypoint, or (unless strict) past it, as seen along the leg."""
        wp = self._node.ll_to_map(*self._points[self._idx])
        dist = math.dist(here, wp)
        if self._strict:
            return dist <= self._node.get_parameter('strict_waypoint_radius').value
        if dist <= self._node.get_parameter('waypoint_radius').value:
            return True
        start = self._node.ll_to_map(*self._leg_start)
        past = (here[0] - wp[0]) * (wp[0] - start[0]) + (here[1] - wp[1]) * (wp[1] - start[1])
        return past > 0 and dist <= self._node.get_parameter('waypoint_pass_distance').value

    def _advance(self, how):
        self._leg_start = self._points[self._idx]
        self._idx += 1
        self._failures = 0
        self._node.get_logger().info(f'Waypoint {self._idx} of {len(self._points) - 1} {how}')

    def _send(self, xy, yaw, at_point):
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = self._node.get_parameter('map_frame').value
        goal.pose.header.stamp = self._node.get_clock().now().to_msg()
        goal.pose.pose.position.x, goal.pose.pose.position.y = xy
        goal.pose.pose.orientation.z = math.sin(yaw / 2)
        goal.pose.pose.orientation.w = math.cos(yaw / 2)
        self._seq += 1
        seq, idx = self._seq, self._idx if at_point else None
        self._sent_at, self._target = time.monotonic(), xy
        self._client.send_goal_async(goal).add_done_callback(
            lambda f: self._on_reply(f.result(), seq, idx))

    def _on_reply(self, handle, seq, idx):
        if seq != self._seq:   # timed out or replaced in the meantime
            if handle.accepted:
                handle.cancel_goal_async()
            return
        self._sent_at = None
        if not handle.accepted:
            self._fail('Nav2 rejected the goal')
            return
        self._handle = handle   # if the route was stopped meanwhile, _tick cancels it
        if self._state == 'running':
            self._msg = ''
        handle.get_result_async().add_done_callback(
            lambda f: self._on_result(f.result(), seq, idx))

    def _on_result(self, res, seq, idx):
        # A goal that was preempted by the next one also ends here, with an old seq
        if seq != self._seq or self._state != 'running':
            return
        self._handle = self._target = None
        if res.status == GoalStatus.STATUS_SUCCEEDED:
            if idx is not None and idx == self._idx:
                point = self._node.ll_to_map(*self._points[idx])
                self._stopped_at_point(self._node.robot_xy() or point, point)
        elif res.status == GoalStatus.STATUS_CANCELED:
            self._end('stopped', 'Goal cancelled by something else')
        elif res.result.error_code == NavigateToPose.Result.NONE:
            # Nav2 reports an error code when it gives up; none means that another
            # goal (RViz, send_gps_goal) took over. Don't fight over the robot.
            self._end('stopped', 'Another Nav2 goal took over')
        else:
            code = res.result.error_code
            if code in self.NO_WAY and idx == self._idx and idx < len(self._points) - 1:
                if self._strict:
                    self._end('failed', f'Nav2 finds no way to the waypoint. {self.MOVE_IT}')
                else:
                    self._advance('skipped, no way to it')
            else:
                self._fail(f'Nav2 gave up: {res.result.error_msg or code}')

    def _fail(self, why):
        self._fail_xy = self._node.robot_xy() or self._fail_xy
        self._failures += 1
        self._target = None
        if self._failures >= self.MAX_FAILURES:
            self._end('failed', f'{why}. Check that the robot is standing (□) and Nav2 is allowed (△)')
        else:
            self._msg = f'{why}, retrying'
            self._retry_at = time.monotonic() + 2.0
            self._node.get_logger().warn(self._msg)


class RouteNode(Node):
    def __init__(self):
        super().__init__('route_follower')
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('base_frame', 'base_link')
        self._buf = tf2_ros.Buffer()
        self._tl = tf2_ros.TransformListener(self._buf, self)
        self._geo = None
        self._xy = None          # base_link in the map frame
        self._stamp = None       # TF stamp of _xy
        self._seen = 0.0         # when _stamp last changed (local clock)
        self._sent = None        # last published status

        self.route = RouteFollower(self)
        self._status_pub = self.create_publisher(String, 'route/status', LATCHED)
        self.create_subscription(String, 'georef', self._georef_cb, LATCHED)
        self.create_subscription(Empty, 'route/heartbeat', lambda _: self.route.link_seen(), 10)
        self.create_service(StartRoute, 'route/start', self._start_cb)
        self.create_service(Trigger, 'route/stop', self._stop_cb)
        self.create_timer(0.1, self._pose_tick)
        self.create_timer(0.5, self._publish_status)
        self._publish_status()

    # ---------------------------------------------------------------- for RouteFollower
    def robot_xy(self):
        """Localized position in the map frame, or None if it stopped updating."""
        return self._xy if time.monotonic() - self._seen <= 2.0 else None

    def map_to_ll(self, x, y):
        return self._geo.map_to_ll(x, y) if self._geo else None

    def ll_to_map(self, lat, lon):
        return self._geo.ll_to_map(lat, lon)

    # ---------------------------------------------------------------- ROS
    def _georef_cb(self, msg):
        # If georef_node restarts, its last alignment is still the best there is
        self._geo = Georef.from_json(msg.data) or self._geo

    def _pose_tick(self):
        try:
            t = self._buf.lookup_transform(
                self.get_parameter('map_frame').value, self.get_parameter('base_frame').value, Time())
        except tf2_ros.TransformException:
            return
        self._xy = t.transform.translation.x, t.transform.translation.y
        if t.header.stamp != self._stamp:
            self._stamp, self._seen = t.header.stamp, time.monotonic()

    def _start_cb(self, req, res):
        points = [(p.latitude, p.longitude) for p in req.points]
        if not 1 <= len(points) <= MAX_ROUTE_POINTS:
            error = f'Bad route: needs 1 to {MAX_ROUTE_POINTS} points'
        elif not all(abs(lat) <= 90 and abs(lon) <= 180 for lat, lon in points):   # also NaN
            error = 'Bad route: coordinates out of range'
        else:
            error = self.route.start(points, req.strict)
        self._publish_status()
        res.success, res.message = error is None, error or ''
        return res

    def _stop_cb(self, _, res):
        self.route.stop()
        self.route.cancel_active()
        self._publish_status()
        res.success = True
        return res

    def _publish_status(self):
        text = json.dumps(self.route.status())
        if text != self._sent:
            self._sent = text
            self._status_pub.publish(String(data=text))


def main():
    # Ctrl+C / SIGTERM must leave ROS up long enough to cancel the running goal
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    node = RouteNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.route.stop()
        cancel = node.route.cancel_active()
        if cancel:
            rclpy.spin_until_future_complete(node, cancel, timeout_sec=2.0)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
