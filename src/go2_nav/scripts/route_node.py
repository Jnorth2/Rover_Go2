#!/usr/bin/env python3
"""
Walks routes of GPS waypoints through Nav2, and does the URC tasks at the goal. Runs on
the robot.

Tasks (StartRoute.task):
    gps      stop at the goal
    aruco    find an ArUco marker within search_radius of the goal and stop next to it
    object   the same for an object the vision model knows (go2_vision's vision_node.py)
For the last two the robot walks to the goal, turns once on the spot to look around, then
walks a spiral out to the search radius. Once the same target has been seen confirm_count
times, it walks to it and stops within arrive_distance. Targets seen on the way there
count too, if they are inside the search area.

The groundstation's web map (go2_map_ui.py) sends a whole route once; from then on
everything happens here. While a route is being walked, the groundstation has to be
heard every link_timeout seconds, or the robot stops.

    /route/start      go2_control_interface/StartRoute
    /route/stop       std_srvs/Trigger
    /route/heartbeat  std_msgs/Empty, from the groundstation
    /route/status     latched std_msgs/String with JSON: id, state (idle, running, stopped,
                      failed, done), msg, idx (point being walked to), points, strict,
                      remaining (m), task, target, radius, phase (route, look, search,
                      approach), found ({lat, lon, label, distance} or null), search
                      ([[lat, lon]], the spiral)
    vision/detections std_msgs/String JSON from vision_node.py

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
from nav2_msgs.action import ComputePathToPose, NavigateToPose, Spin
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from builtin_interfaces.msg import Duration
from std_msgs.msg import Empty, String
from std_srvs.srv import Trigger

from go2_nav.geo import Georef, LATCHED

MAX_ROUTE_POINTS = 200
TASKS = ('gps', 'aruco', 'object')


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
        self._radius = None      # waypoint_radius and waypoint_pass_distance for this route,
        self._pass = None        # if not the parameters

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
    def start(self, points, strict=False, radius=None, pass_distance=None, fresh=True):
        """
        Start a route from the robot's position. Returns an error text or None.
        fresh=False: part of a task already running, the link timer keeps going.
        """
        here = self._node.robot_xy()
        start = self._node.map_to_ll(*here) if here else None
        if start is None:
            return 'Not localized yet: drive about 3 m with GPS until the map shows "Localized".'
        if not self._client.server_is_ready():
            return 'Nav2 is not running (no navigate_to_pose action).'
        self._points, self._idx, self._leg_start = points, 0, start
        self._strict, self._radius, self._pass = strict, radius, pass_distance
        self._state, self._msg = 'running', ''
        self._id += 1
        self._remaining = None
        self._seq += 1
        self._sent_at = self._target = self._fail_xy = self._still = None
        self._failures, self._retry_at = 0, 0.0
        if fresh:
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
                and math.dist(here, goal) <= self._param_radius()):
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

    def _param_radius(self):
        return self._radius if self._radius is not None else self._node.get_parameter('waypoint_radius').value

    def _waypoint_done(self, here):
        """Near the current waypoint, or (unless strict) past it, as seen along the leg."""
        wp = self._node.ll_to_map(*self._points[self._idx])
        dist = math.dist(here, wp)
        if self._strict:
            return dist <= self._node.get_parameter('strict_waypoint_radius').value
        if dist <= self._param_radius():
            return True
        start = self._node.ll_to_map(*self._leg_start)
        past = (here[0] - wp[0]) * (wp[0] - start[0]) + (here[1] - wp[1]) * (wp[1] - start[1])
        return past > 0 and dist <= (self._pass if self._pass is not None else
                                     self._node.get_parameter('waypoint_pass_distance').value)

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


class Mission:
    """
    A route, then for aruco and object tasks: look around, search, walk to the target.
    The route parts are walked by RouteFollower; this decides what to walk.
    """

    def __init__(self, node):
        self._node = node
        p = node.declare_parameter
        p('search_spacing', 3.0)       # m between the turns of the search spiral
        p('search_margin', 2.0)        # m the spiral goes past the search radius
        p('target_margin', 3.0)        # m outside the search area where a find still counts
        p('confirm_count', 3)          # sightings of the same target before going to it
        p('confirm_window', 3.0)       # s they have to fall into
        p('cluster_radius', 1.5)       # m; sightings this close are the same target
        p('min_confidence', 0.5)       # object detections below this are ignored
        p('arrive_distance', 1.5)      # m from the target that counts as there (URC: 2 m)
        p('approach_distance', 1.0)    # m short of the target that Nav2 is sent to
        p('look_around', True)         # turn once on the spot at the goal before searching
        self.route = RouteFollower(node)
        self._spin = ActionClient(node, Spin, 'spin')
        self._spin_handle = None     # while turning
        self._spin_state = 'idle'    # idle, sending, turning, done
        self._spin_token = None
        self._task, self._target, self._radius = 'gps', '', 0.0
        self._phase = 'route'
        self._state, self._msg = 'idle', ''
        self._points, self._strict = [], False
        self._search = []            # [(lat, lon)]
        self._sightings = []         # (time, x, y, label, weight) in the map frame
        self._found = None           # {'xy', 'label', 'n'}, once confirmed
        self._approach_to = None     # map xy the route was last sent to
        node.create_timer(0.2, self._tick)

    # ---------------------------------------------------------------- commands
    def start(self, points, strict, task, target, radius):
        task = task or 'gps'
        if task not in TASKS:
            return f'Unknown task {task}'
        if task != 'gps':
            if not self._node.count_publishers('vision/detections'):
                return 'No camera detections: start navigation.launch.py with use_vision:=true'
            if not 1.0 <= radius <= 50.0:
                return 'Search radius must be 1 to 50 m'
        error = self.route.start(points, strict)
        if error:
            return error
        self._cancel_spin()
        self._points, self._strict = points, strict
        self._task, self._target, self._radius = task, target.strip(), radius
        self._phase, self._state, self._msg = 'route', 'running', ''
        self._search, self._sightings, self._found, self._approach_to = [], [], None, None
        return None

    def stop(self):
        if self._state == 'running':
            self.route.stop()
            self._cancel_spin()
            self._end('stopped', 'Stopped')

    def link_seen(self):
        self.route.link_seen()

    def cancel_active(self):
        self._cancel_spin()
        return self.route.cancel_active()

    def status(self):
        r = self.route.status()
        if self._phase != 'route':         # the user's route is done
            r.update(idx=len(self._points), points=self._points, strict=self._strict)
        found = None
        if self._found:
            lat, lon = self._node.map_to_ll(*self._found['xy'])
            here = self._node.robot_xy()
            found = {'lat': lat, 'lon': lon, 'label': self._found['label'],
                     'distance': round(math.dist(here, self._found['xy']), 1) if here else None}
        r.update(state=self._state, msg=self._msg or r['msg'], task=self._task, target=self._target,
                 radius=self._radius, phase=self._phase, found=found,
                 search=[[round(a, 7), round(b, 7)] for a, b in self._search])
        if self._phase not in ('route', 'search'):
            r['remaining'] = None
        return r

    # ---------------------------------------------------------------- detections
    def detections(self, data):
        if self._state != 'running' or self._task == 'gps':
            return
        kind, now = self._task, time.monotonic()
        try:
            center = self._node.ll_to_map(*self._points[-1])
        except (AttributeError, IndexError):
            return
        reach = self._radius + self._node.get_parameter('target_margin').value
        for d in data.get('detections', []):
            if d.get('kind') != kind or d.get('x') is None:
                continue
            if self._target and d['label'].lower() != self._target.lower():
                continue
            if kind == 'object' and d['conf'] < self._node.get_parameter('min_confidence').value:
                continue
            xy = (d['x'], d['y'])
            if math.dist(xy, center) > reach:
                continue           # another team's, or last year's
            # Close and measured ones count most; a guess along the ground least
            weight = (0.3 if d.get('source') == 'ground' else 1.0) / (1.0 + (d.get('range') or 5.0)) ** 2
            self._sightings.append((now, xy[0], xy[1], d['label'], weight))
        self._sightings = self._sightings[-300:]
        self._update_found(now)

    def _update_found(self, now):
        cluster = self._node.get_parameter('cluster_radius').value
        if self._found is None:
            recent = [s for s in self._sightings if now - s[0] <= self._node.get_parameter('confirm_window').value]
            for s in reversed(recent):
                near = [t for t in recent if t[3] == s[3] and math.dist(t[1:3], s[1:3]) <= cluster]
                if len(near) >= self._node.get_parameter('confirm_count').value:
                    self._found = {'xy': self._mean(near), 'label': s[3], 'n': len(near)}
                    self._node.get_logger().info(
                        f"Found {self._name()} at map ({self._found['xy'][0]:.1f}, {self._found['xy'][1]:.1f})")
                    break
            return
        near = [t for t in self._sightings[-60:] if t[3] == self._found['label']
                and math.dist(t[1:3], self._found['xy']) <= cluster]
        if near:
            self._found['xy'], self._found['n'] = self._mean(near), len(near)

    @staticmethod
    def _mean(sightings):
        w = sum(s[4] for s in sightings)
        return (sum(s[1] * s[4] for s in sightings) / w, sum(s[2] * s[4] for s in sightings) / w)

    def _name(self):
        label = self._found['label'] if self._found else self._target
        if self._task == 'aruco':
            return f'ArUco {label}' if label else 'an ArUco marker'
        return label or 'an object'

    # ---------------------------------------------------------------- what to do next
    def _end(self, state, msg):
        self._state, self._msg = state, msg
        self._node.get_logger().info(f'Task {state}: {msg}')

    def _tick(self):
        if self._state != 'running':
            return
        route = self.route.status()
        here = self._node.robot_xy()
        # RouteFollower stops itself when the laptop is gone; the same while turning
        timeout = self._node.get_parameter('link_timeout').value
        if 0 < timeout < time.monotonic() - self.route._link_at:
            self.route.stop()
            self._cancel_spin()
            return self._end('stopped', f'The robot lost the laptop for {timeout:g} s')
        if self._found and here:
            dist = math.dist(here, self._found['xy'])
            if dist <= self._node.get_parameter('arrive_distance').value:
                self.route.stop()
                self.route.cancel_active()
                self._cancel_spin()
                self._phase = 'approach'
                return self._end('done', f'Reached {self._name()}: {dist:.1f} m from it')
            if self._phase != 'approach':
                self.route.stop()
                self.route.cancel_active()
                self._cancel_spin()
                self._phase, self._approach_to = 'approach', None
        if self._phase == 'route':
            if route['state'] == 'running':
                return
            if route['state'] != 'done':
                return self._end(route['state'], route['msg'])
            if self._task == 'gps':
                goal = self._node.ll_to_map(*self._points[-1])
                left = math.dist(here, goal) if here else None
                return self._end('done', route['msg'] if left is None else
                                 f'At the GPS point: {left:.1f} m from it' if left <= 2.0 else route['msg'])
            if self._node.get_parameter('look_around').value and self._spin.server_is_ready():
                self._phase, self._msg = 'look', f'Looking around for {self._name()}'
                self._start_spin()
            else:
                self._start_search()
        elif self._phase == 'look':
            if self._spin_state == 'done':
                self._spin_state = 'idle'
                self._start_search()
        elif self._phase == 'search':
            if route['state'] == 'running':
                self._msg = (f'Searching for {self._name()}: point {route["idx"] + 1} of {len(self._search)}'
                             + (f'. {route["msg"]}' if route['msg'] else ''))
            elif route['state'] == 'done':
                self._end('failed', f'Searched {self._radius:g} m around the goal and found no {self._name()}')
            else:
                self._end(route['state'], route['msg'])
        elif self._phase == 'approach':
            self._approach(here, route)

    def _approach(self, here, route):
        if here is None:
            self._msg = RouteFollower.LOST
            return
        target = self._found['xy']
        dist = math.dist(here, target)
        short = self._node.get_parameter('approach_distance').value
        goal = target if dist <= short else (target[0] + (here[0] - target[0]) * short / dist,
                                             target[1] + (here[1] - target[1]) * short / dist)
        moved = self._approach_to is None or math.dist(target, self._approach_to[1]) > 0.5
        if route['state'] == 'running' and not moved:
            self._msg = f'Going to {self._name()}, {dist:.1f} m away' + (f'. {route["msg"]}' if route['msg'] else '')
            return
        if route['state'] in ('done', 'failed') and not moved:
            return self._end('failed', f'Got only to {dist:.1f} m from {self._name()}. {route["msg"]}')
        error = self.route.start([self._node.map_to_ll(*goal)], radius=0.5, fresh=False)
        if error:
            return self._end('failed', error)
        self._approach_to = (goal, target)
        self._msg = f'Going to {self._name()}, {dist:.1f} m away'

    def _start_search(self):
        """An Archimedean spiral from the goal out past the search radius, a point every ~2 m."""
        spacing = self._node.get_parameter('search_spacing').value
        outer = self._radius + self._node.get_parameter('search_margin').value
        cx, cy = self._node.ll_to_map(*self._points[-1])
        here = self._node.robot_xy() or (cx, cy)
        start = math.atan2(here[1] - cy, here[0] - cx)     # begins on the robot's side
        pts, theta = [], 2 * math.pi * 0.5                  # the look-around covered the middle
        while spacing * theta / (2 * math.pi) <= outer:
            r = spacing * theta / (2 * math.pi)
            pts.append((cx + r * math.cos(start + theta), cy + r * math.sin(start + theta)))
            theta += 2.0 / max(r, 1.0)
        self._search = [self._node.map_to_ll(*p) for p in pts]
        self._phase = 'search'
        error = self.route.start(self._search, radius=1.0, pass_distance=2.0, fresh=False)
        if error:
            self._end('failed', error)

    def _start_spin(self):
        goal = Spin.Goal(target_yaw=2 * math.pi, time_allowance=Duration(sec=40))
        self._spin_state, self._spin_handle = 'sending', None
        token = object()             # tells this turn's replies from those of an older one
        self._spin_token = token

        def accepted(future):
            handle = future.result()
            if self._spin_token is not token or self._spin_state != 'sending':    # stopped meanwhile
                if handle.accepted:
                    handle.cancel_goal_async()
                return
            if not handle.accepted:
                self._spin_state = 'done'
                return
            self._spin_state, self._spin_handle = 'turning', handle
            handle.get_result_async().add_done_callback(lambda _: self._spin_done(token))
        self._spin.send_goal_async(goal).add_done_callback(accepted)

    def _spin_done(self, token):
        if self._spin_token is token and self._spin_state == 'turning':
            self._spin_state, self._spin_handle = 'done', None

    def _cancel_spin(self):
        handle, self._spin_handle = self._spin_handle, None
        self._spin_state, self._spin_token = 'idle', None
        if handle is not None:
            handle.cancel_goal_async()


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

        self.route = Mission(self)
        self._status_pub = self.create_publisher(String, 'route/status', LATCHED)
        self.create_subscription(String, 'georef', self._georef_cb, LATCHED)
        self.create_subscription(Empty, 'route/heartbeat', lambda _: self.route.link_seen(), 10)
        self.create_subscription(String, 'vision/detections', self._detections_cb, 10)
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
            error = self.route.start(points, req.strict, req.task, req.target, req.search_radius)
        self._publish_status()
        res.success, res.message = error is None, error or ''
        return res

    def _detections_cb(self, msg):
        try:
            data = json.loads(msg.data)
        except ValueError:
            return
        if self._geo is not None:
            self.route.detections(data)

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
