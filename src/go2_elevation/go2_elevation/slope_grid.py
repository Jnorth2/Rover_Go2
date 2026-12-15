"""Slope grids written by fetch_dem.py: lookup by lat/lon, and map tiles."""
import io
import json
import math
import os

import numpy as np

EARTH_R = 6378137.0
DEFAULT_DIR = os.path.expanduser('~/.ros/go2_elevation')

# Slope heat map (degrees, RGBA), blended in between; from 45 degrees up all the same. The
# colours follow log(1 + slope / 5): half of the ground is under 5 degrees, and differences
# there would hardly show on an even scale. web/slope_legend.js uses the same formula.
COLORS = [(5 * (10 ** (i / 9) - 1), (*rgb, 170)) for i, rgb in enumerate((
    (255, 255, 204), (255, 237, 160), (254, 217, 118), (254, 178, 76), (253, 141, 60),
    (252, 78, 42), (227, 26, 28), (189, 0, 38), (128, 0, 38), (60, 0, 25)))]


class SlopeGrid:
    """One site. The array is memory-mapped, so only the parts in use are read."""

    def __init__(self, path):
        with open(os.path.join(path, 'site.json')) as f:
            self.meta = m = json.load(f)
        self.name, self.x0, self.y1, self.cell = m['name'], m['x0'], m['y1'], m['cell']
        self.path = path
        self.codes = np.load(os.path.join(path, 'slope.npy'), mmap_mode='r')

    def contains(self, lat, lon):
        w, s, e, n = self.meta['bbox']
        return w <= lon <= e and s <= lat <= n

    def slope_at(self, lat, lon):
        """Slope in degrees at arrays of lat/lon (nearest cell), NaN where unknown."""
        x = EARTH_R * np.radians(lon)
        y = EARTH_R * np.log(np.tan(np.pi / 4 + np.radians(lat) / 2))
        return self._pick(np.floor((x - self.x0) / self.cell).astype(int),
                          np.floor((self.y1 - y) / self.cell).astype(int))

    def _pick(self, col, row):
        H, W = self.codes.shape
        inside = (col >= 0) & (col < W) & (row >= 0) & (row < H)
        out = np.full(np.shape(col), np.nan)
        code = self.codes[row[inside], col[inside]]
        out[inside] = np.where(code == self.meta['nodata'], np.nan, code * self.meta['slope_step'])
        return out

    def tile(self, z, x, y):
        """PNG bytes of a standard 256 px web map tile, or None outside the site."""
        from PIL import Image
        left, top, size = tile_bounds(z, x, y)
        if size / 256 < self.cell:      # zoomed in: smooth between the cells
            k = (np.arange(256) + 0.5) * size / 256
            codes = bilinear(self.codes, self.meta, self.meta['nodata'], *np.meshgrid(left + k, top - k))
        else:                           # several cells share a pixel: show the steepest
            got = tile_samples(self.codes, self.meta, z, x, y)
            if got is None:
                return None
            codes = got.max((1, 3)).astype(float)
            codes[codes < 0] = np.nan
        known = np.isfinite(codes)
        if not known.any():
            return None
        deg = np.where(known, codes, 0) * self.meta['slope_step']
        stops = np.log1p([s / 5 for s, _ in COLORS])
        rgba = np.stack([np.interp(np.log1p(deg / 5), stops, [c[k] for _, c in COLORS])
                         for k in range(4)], -1)
        rgba = np.where(known[..., None], rgba.round(), 0).astype(np.uint8)
        buf = io.BytesIO()
        Image.fromarray(rgba, 'RGBA').save(buf, 'PNG')
        return buf.getvalue()


def tile_bounds(z, x, y):
    """Left, top and size of a web map tile in Web Mercator metres."""
    size = 2 * math.pi * EARTH_R / 2 ** z
    return -math.pi * EARTH_R + x * size, math.pi * EARTH_R - y * size, size


def bilinear(array, meta, nodata, x, y):
    """Values of a site's grid at arrays of Web Mercator x, y, NaN where unknown."""
    c, r = (x - meta['x0']) / meta['cell'] - 0.5, (meta['y1'] - y) / meta['cell'] - 0.5
    H, W = array.shape
    inside = (c >= -0.5) & (c <= W - 0.5) & (r >= -0.5) & (r <= H - 0.5)
    c, r = np.clip(c, 0, W - 1.001), np.clip(r, 0, H - 1.001)
    ci, ri = c.astype(int), r.astype(int)
    fc, fr = c - ci, r - ri
    v = 0.0
    for dr, dc, w in ((0, 0, (1 - fr) * (1 - fc)), (0, 1, (1 - fr) * fc),
                      (1, 0, fr * (1 - fc)), (1, 1, fr * fc)):
        code = array[ri + dr, ci + dc]
        v = v + w * np.where(code == nodata, np.nan, code)
    return np.where(inside, v, np.nan)


def tile_samples(array, meta, z, x, y):
    """
    The part of a site's uint8 grid under a tile, as int16 of shape (256, n, 256, n): up to
    4 x 4 samples per pixel, -1 where there is no data. None outside the site.
    """
    left, top, size = tile_bounds(z, x, y)
    x0, y1, cell = meta['x0'], meta['y1'], meta['cell']
    H, W = array.shape
    n = min(4, max(1, round(size / 256 / cell)))
    k = (np.arange(256 * n) + 0.5) * size / (256 * n)
    col = np.floor((left + k - x0) / cell).astype(int)
    row = np.floor((y1 - (top - k)) / cell).astype(int)
    ci, ri = np.where((col >= 0) & (col < W))[0], np.where((row >= 0) & (row < H))[0]
    if not len(ci) or not len(ri):
        return None
    out = np.full((256 * n, 256 * n), -1, np.int16)
    part = array[row[ri[0]]:row[ri[-1]] + 1, col[ci[0]]:col[ci[-1]] + 1]
    part = part[np.ix_(row[ri] - row[ri[0]], col[ci] - col[ci[0]])].astype(np.int16)
    out[ri[0]:ri[-1] + 1, ci[0]:ci[-1] + 1] = np.where(part == meta['nodata'], -1, part)
    return out.reshape(256, n, 256, n)


def load_sites(data_dir=DEFAULT_DIR):
    """All prepared sites, finest first."""
    sites = []
    if os.path.isdir(data_dir):
        for name in sorted(os.listdir(data_dir)):
            path = os.path.join(data_dir, name)
            if os.path.exists(os.path.join(path, 'site.json')):
                sites.append(SlopeGrid(path))
    return sorted(sites, key=lambda s: s.meta['resolution'])
