#!/usr/bin/env python3
"""
Works out how the map frame lies on the earth and publishes it on /georef.

Runs on the robot. Each good GPS fix is paired with where localization says the
antenna (TF map → gps) was at that moment, and a 2D rotation + translation from the
map frame to east/north is fitted to all pairs.

/georef is a latched std_msgs/String with JSON (go2_nav.geo.Georef reads it):
    aligned, pairs, max_std        always; max_std: fixes worse than this are not used (m)
    baseline                       extent of the pairs (m), once there are any
    origin_lat, origin_lon         local plane: metres east/north of this point
    theta, tx, ty                  east/north = R(theta) * map_xy + (tx, ty)
    rms, fixes_used, map_frame
"""
import json
import math

import numpy as np
import rclpy
import tf2_ros
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import NavSatFix
from std_msgs.msg import String

from go2_nav.geo import EARTH_R, LATCHED


def fit_rigid(P, Q, w):
    """Weighted 2D fit Q = R(theta) * P + t with outlier rejection: theta, t, rms, used."""
    keep = np.ones(len(P), bool)
    for _ in range(3):
        ww, Pk, Qk = w[keep], P[keep], Q[keep]
        pc = (ww[:, None] * Pk).sum(0) / ww.sum()
        qc = (ww[:, None] * Qk).sum(0) / ww.sum()
        A, B = Pk - pc, Qk - qc
        th = math.atan2((ww * (A[:, 0] * B[:, 1] - A[:, 1] * B[:, 0])).sum(),
                        (ww * (A * B).sum(1)).sum())
        R = np.array([[math.cos(th), -math.sin(th)], [math.sin(th), math.cos(th)]])
        t = qc - R @ pc
        res = np.linalg.norm(Q - (P @ R.T + t), axis=1)
        new_keep = res < max(0.5, 3.0 * np.median(res[keep]))
        if new_keep.sum() < 3 or (new_keep == keep).all():
            break
        keep = new_keep
    return th, t, float(np.sqrt(np.mean(res[keep] ** 2))), int(keep.sum())


class Georef(Node):
    def __init__(self):
        super().__init__('georef')
        self.declare_parameter('gps_topic', '/ublox_gps_node/fix')
        # Fixes worse than this don't go into the fit (m, 1-sigma)
        self.declare_parameter('max_horizontal_std', 0.3)
        # Travel needed before the rotation is trusted (m between furthest pairs)
        self.declare_parameter('min_baseline', 3.0)
        # Recent pairs count more (1/e per this many metres walked): RTAB-Map drifts on
        # long routes, and the fit has to be right where the robot is now
        self.declare_parameter('fit_distance', 50.0)
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('gps_frame', 'gps')

        self._buf = tf2_ros.Buffer()
        self._tl = tf2_ros.TransformListener(self._buf, self)
        self._origin = None
        self._pairs = []        # (map x, map y, east, north, weight, metres walked)
        self._aligned = False
        self._pub = self.create_publisher(String, 'georef', LATCHED)
        self._publish({'aligned': False, 'pairs': 0})
        self.create_subscription(NavSatFix, self.param('gps_topic'), self._gps_cb, 10)

    def param(self, name):
        return self.get_parameter(name).value

    def _gps_cb(self, msg):
        std = math.sqrt(max(msg.position_covariance[0], msg.position_covariance[4]))
        if msg.status.status < 0 or not std <= self.param('max_horizontal_std') \
                or msg.position_covariance_type == NavSatFix.COVARIANCE_TYPE_UNKNOWN:
            return
        try:
            t = self._buf.lookup_transform(self.param('map_frame'), self.param('gps_frame'), Time())
        except tf2_ros.TransformException:
            return
        x, y = t.transform.translation.x, t.transform.translation.y
        # One pair per 0.2 m of travel keeps the fit from being dominated by long stops
        step = math.dist((x, y), self._pairs[-1][:2]) if self._pairs else 0.0
        if self._pairs and step < 0.2:
            return
        if self._origin is None:
            self._origin = (msg.latitude, msg.longitude)
        lat0, lon0 = self._origin
        e = math.radians(msg.longitude - lon0) * EARTH_R * math.cos(math.radians(lat0))
        n = math.radians(msg.latitude - lat0) * EARTH_R
        walked = self._pairs[-1][5] + step if self._pairs else 0.0
        self._pairs.append((x, y, e, n, 1.0 / max(std * std, 1e-4), walked))
        # Pairs older than 6 fit distances weigh nothing; drop them
        self._pairs = self._pairs[-30 * int(self.param('fit_distance')):]
        self._publish(self._georef())

    def _publish(self, g):
        g['max_std'] = self.param('max_horizontal_std')
        self._pub.publish(String(data=json.dumps(g)))

    def _georef(self):
        a = np.array(self._pairs)
        P, Q = a[:, :2], a[:, 2:4]
        span = np.max(np.linalg.norm(P - P.mean(0), axis=1)) * 2
        if len(a) < 3 or span < self.param('min_baseline'):
            return {'aligned': False, 'pairs': len(a), 'baseline': float(span)}
        w = a[:, 4] * np.exp((a[:, 5] - a[-1, 5]) / self.param('fit_distance'))
        th, t, rms, used = fit_rigid(P, Q, w)
        if not self._aligned:
            self._aligned = True
            self.get_logger().info(f'Map aligned with GPS ({rms * 100:.0f} cm rms, {used} fixes)')
        return {'aligned': True, 'pairs': len(a), 'baseline': float(span), 'origin_lat': self._origin[0],
                'origin_lon': self._origin[1], 'theta': th, 'tx': float(t[0]), 'ty': float(t[1]),
                'rms': rms, 'fixes_used': used, 'map_frame': self.param('map_frame')}


def main():
    rclpy.init()
    node = Georef()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
