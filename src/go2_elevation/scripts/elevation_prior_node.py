#!/usr/bin/env python3
"""
Publishes terrain slope around the robot as a cost grid for Nav2 (/elevation_prior).

Runs on the robot. The slope comes from lidar surveys prepared by fetch_dem.py;
/georef (go2_nav's georef_node.py) says how the map frame lies on the earth. Once
that alignment is good, a window around the robot is cut out of the survey, rotated
into the map frame and published. It is sent again when the robot has moved or the
alignment has shifted. The costmap side is ElevationLayer (nav2_elevation.yaml).

Grid values: 0 = flat, rising to 99 = steep, 100 = lethal, -1 = no data.
"""
import json
import math

import numpy as np
import rclpy
import tf2_ros
from nav_msgs.msg import OccupancyGrid
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from scipy.ndimage import maximum_filter
from std_msgs.msg import String

from go2_elevation.slope_grid import DEFAULT_DIR, EARTH_R, load_sites


def slope_to_cost(slope, free, steep, lethal):
    """Degrees → 0..99, 100 from `lethal` up (0 disables), -1 for NaN."""
    known = np.isfinite(slope)
    s = np.nan_to_num(slope)
    cost = np.clip((s - free) / (steep - free), 0.0, 1.0) * 99
    if lethal > 0:
        cost[s >= lethal] = 100
    cost[~known] = -1
    return np.round(cost).astype(np.int8)


def dilate(slope, cells):
    """Each cell gets the steepest slope within `cells`; unknown cells stay unknown."""
    if cells < 1:
        return slope
    r = int(math.ceil(cells))
    yy, xx = np.mgrid[-r:r + 1, -r:r + 1]
    out = maximum_filter(np.nan_to_num(slope, nan=-1.0), footprint=xx * xx + yy * yy <= cells * cells)
    return np.where(np.isnan(slope), np.nan, out)


def map_to_ll(g, x, y):
    """Map frame → lat, lon with georef_node's alignment (same local plane as there)."""
    c, s = math.cos(g['theta']), math.sin(g['theta'])
    e, n = c * x - s * y + g['tx'], s * x + c * y + g['ty']
    lat = g['origin_lat'] + np.degrees(n / EARTH_R)
    lon = g['origin_lon'] + np.degrees(e / (EARTH_R * math.cos(math.radians(g['origin_lat']))))
    return lat, lon


class ElevationPrior(Node):
    def __init__(self):
        super().__init__('elevation_prior')
        p = self.declare_parameter
        p('data_dir', DEFAULT_DIR)
        p('base_frame', 'base_link')
        p('window', 60.0)             # m; costmap size + 2 * republish_distance or more
        p('resolution', 0.5)          # m
        p('republish_distance', 5.0)  # m the robot moves before the window follows
        p('republish_shift', 0.25)    # m the alignment moves at the window's corners
        p('min_fixes', 25)            # GPS pairs (0.2 m apart) behind the alignment
        p('max_fit_rms', 0.5)         # m
        p('free_slope', 10.0)         # deg; no cost up to here
        p('steep_slope', 30.0)        # deg; highest non-lethal cost
        p('lethal_slope', 35.0)       # deg; 0 = never lethal
        p('position_margin', 1.0)     # m; spreads steep ground by the position uncertainty
        p('offset_east', 0.0)         # m; added to the terrain, if it sits off what you see
        p('offset_north', 0.0)

        self.sites = load_sites(self.param('data_dir'))
        if self.sites:
            self.get_logger().info('Terrain: ' + ', '.join(
                f"{s.name} ({s.meta['resolution']:g} m)" for s in self.sites))
        else:
            self.get_logger().error(f"No terrain in {self.param('data_dir')}; "
                                    'copy it from the laptop (go2_elevation/README.md)')

        self._georef = None
        self._buf = tf2_ros.Buffer()
        self._tl = tf2_ros.TransformListener(self._buf, self)
        self._pub = self.create_publisher(
            OccupancyGrid, 'elevation_prior',
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(
            String, 'georef', self._georef_cb,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self._sent = None       # (centre x, y, georef, settings) of the published window
        self._status = None
        self.create_timer(1.0, self._tick)

    def param(self, name):
        return self.get_parameter(name).value

    def _georef_cb(self, msg):
        self._georef = json.loads(msg.data)

    def _say(self, text, warn=False):
        """Log a state once, when it changes."""
        if text != self._status:
            self._status = text
            (self.get_logger().warning if warn else self.get_logger().info)(text)

    def _tick(self):
        g = self._georef
        if g is None:
            return self._say('Waiting for /georef (georef_node.py, with_gps:=true)')
        if not g.get('aligned') or g['fixes_used'] < self.param('min_fixes') \
                or g['rms'] > self.param('max_fit_rms'):
            return self._say('Waiting for the map to be aligned with GPS (drive about 5 m with RTK)')
        try:
            t = self._buf.lookup_transform(g['map_frame'], self.param('base_frame'), Time())
        except tf2_ros.TransformException:
            return self._say(f"No TF {g['map_frame']} → {self.param('base_frame')}", warn=True)
        x, y = t.transform.translation.x, t.transform.translation.y
        settings = tuple(self.param(k) for k in (
            'window', 'resolution', 'free_slope', 'steep_slope', 'lethal_slope',
            'position_margin', 'offset_east', 'offset_north'))
        if self._sent and not self._moved(x, y, g, settings):
            return
        lat, lon = map_to_ll(g, x, y)
        site = next((s for s in self.sites if s.contains(lat, lon)), None)
        if site is None:
            return self._say(f'No terrain prepared for {lat:.5f}, {lon:.5f}', warn=True)
        self._publish(site, g, x, y)
        self._sent = (x, y, g, settings)
        self._say(f'Publishing slope from {site.name}')

    def _moved(self, x, y, g, settings):
        x0, y0, g0, settings0 = self._sent
        if settings != settings0 or g['map_frame'] != g0['map_frame'] \
                or math.hypot(x - x0, y - y0) > self.param('republish_distance'):
            return True
        h = self.param('window') / 2
        cx, cy = x0 + np.array([-h, -h, h, h]), y0 + np.array([-h, h, -h, h])
        (la, lo), (la0, lo0) = map_to_ll(g, cx, cy), map_to_ll(g0, cx, cy)
        shift = np.radians(np.hypot(la - la0, (lo - lo0) * math.cos(math.radians(la[0])))) * EARTH_R
        return shift.max() > self.param('republish_shift')

    def _publish(self, site, g, x, y):
        res, size = self.param('resolution'), self.param('window')
        margin = self.param('position_margin')
        pad = int(math.ceil(margin / res))      # so the margin also works at the edges
        n = int(round(size / res))
        # On multiples of the cell size, so cells don't shift between windows
        ox = (math.floor((x - size / 2) / res)) * res
        oy = (math.floor((y - size / 2) / res)) * res
        k = (np.arange(-pad, n + pad) + 0.5) * res
        gx, gy = np.meshgrid(ox + k, oy + k)
        lat, lon = map_to_ll(g, gx, gy)
        lat = lat - math.degrees(self.param('offset_north') / EARTH_R)
        lon = lon - np.degrees(self.param('offset_east') / (EARTH_R * np.cos(np.radians(lat))))
        slope = dilate(site.slope_at(lat, lon), margin / res)[pad:pad + n, pad:pad + n]
        cost = slope_to_cost(slope, self.param('free_slope'), self.param('steep_slope'),
                             self.param('lethal_slope'))
        msg = OccupancyGrid()
        msg.header.frame_id = g['map_frame']
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.info.map_load_time = msg.header.stamp
        msg.info.resolution = float(res)
        msg.info.width = msg.info.height = n
        msg.info.origin.position.x, msg.info.origin.position.y = float(ox), float(oy)
        msg.info.origin.orientation.w = 1.0
        msg.data = cost.ravel().tolist()
        self._pub.publish(msg)


def main():
    rclpy.init()
    node = ElevationPrior()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
