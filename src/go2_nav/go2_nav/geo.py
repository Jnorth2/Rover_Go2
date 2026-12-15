"""Map frame ↔ latitude/longitude, with the alignment georef_node.py publishes on /georef."""
import json
import math

from rclpy.qos import DurabilityPolicy, QoSProfile

EARTH_R = 6378137.0

# For topics whose last message is also for those who join later
LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


class Georef:
    """east/north = R(theta) * map_xy + (tx, ty), on a local plane around an origin."""

    def __init__(self, g):
        self.lat0, self.lon0 = g['origin_lat'], g['origin_lon']
        self.theta, self.tx, self.ty = g['theta'], g['tx'], g['ty']
        self.rms, self.map_frame = g['rms'], g['map_frame']
        self._c, self._s = math.cos(self.theta), math.sin(self.theta)
        self._r_lon = EARTH_R * math.cos(math.radians(self.lat0))

    @classmethod
    def from_json(cls, text):
        """None while the map isn't aligned yet."""
        g = json.loads(text)
        return cls(g) if g['aligned'] else None

    def map_to_ll(self, x, y):
        e = self._c * x - self._s * y + self.tx
        n = self._s * x + self._c * y + self.ty
        return self.lat0 + math.degrees(n / EARTH_R), self.lon0 + math.degrees(e / self._r_lon)

    def ll_to_map(self, lat, lon):
        e = math.radians(lon - self.lon0) * self._r_lon - self.tx
        n = math.radians(lat - self.lat0) * EARTH_R - self.ty
        return self._c * e + self._s * n, -self._s * e + self._c * n
