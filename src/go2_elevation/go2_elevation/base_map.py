"""Background maps and the 3D map, without internet, from what fetch_map.py prepared."""
import io
import json
import math
import os
from collections import defaultdict

import numpy as np

from go2_elevation.slope_grid import tile_bounds, tile_samples

BIN = 1000.0    # Mercator metres; size of the squares features are looked up by
# Road class: first zoom it is drawn at, width in metres
ROADS = {'major': (9, 14), 'minor': (13, 8), 'track': (14, 4), 'path': (15, 2)}

NO_HEIGHT = 65535
HEIGHT_CELLS = 64       # per side of a 3D tile
ASSUMED_HEIGHT = 4.0    # metres, of buildings the survey has no height for


def height_step(meta):
    """Metres per step in height.npy; a centimetre unless the site has over 650 m of relief."""
    low, high = meta['elevation']
    return 0.01 * max(1, math.ceil((high - low) / 650))


class BaseMap:
    """Shaded relief with OpenStreetMap water and roads, buildings, satellite images, heights."""

    def __init__(self, site):
        """site: the SlopeGrid of the same area."""
        self.meta, self.path = site.meta, site.path
        shade, height, osm = (os.path.join(site.path, f) for f in ('shade.npy', 'height.npy', 'osm.json'))
        self.shade = np.load(shade, mmap_mode='r') if os.path.exists(shade) else None
        self.height = np.load(height, mmap_mode='r') if os.path.exists(height) else None
        self.places, self._bins = [], defaultdict(list)
        if os.path.exists(osm):
            with open(osm) as f:
                data = json.load(f)
            self.places = data['places']
            for kind, rings, *tall in data['shapes']:      # buildings: height in metres or null
                pts = [np.array(r, float) for r in rings]
                lo, hi = np.min([p.min(0) for p in pts], 0), np.max([p.max(0) for p in pts], 0)
                shape = (kind, pts, lo, hi, tall[0] if tall else None)
                for i in range(int(lo[0] // BIN), int(hi[0] // BIN) + 1):
                    for j in range(int(lo[1] // BIN), int(hi[1] // BIN) + 1):
                        self._bins[i, j].append(shape)

    def _shapes(self, left, top, size):
        found = {}
        for i in range(int(left // BIN), int((left + size) // BIN) + 1):
            for j in range(int((top - size) // BIN), int(top // BIN) + 1):
                for s in self._bins.get((i, j), ()):
                    if (s[2][0] <= left + size and s[3][0] >= left
                            and s[2][1] <= top and s[3][1] >= top - size):
                        found[id(s)] = s
        return found.values()

    def terrain(self, z, x, y):
        """PNG bytes of a 256 px web map tile, or None outside the site."""
        from PIL import Image, ImageDraw
        if self.shade is None:
            return None
        got = tile_samples(self.shade, self.meta, z, x, y)
        if got is None:
            return None
        known = got >= 0
        light = np.where(known, got, 0).sum((1, 3)) / np.maximum(known.sum((1, 3)), 1) / 254.0
        rgb = (70 + 185 * light)[..., None] * np.array([0.97, 0.95, 0.90])
        rgb[~known.any((1, 3))] = (225, 225, 225)
        S = 2   # drawn twice as large, for smooth lines
        im = Image.fromarray(rgb.astype(np.uint8), 'RGB').resize((256 * S, 256 * S), Image.BILINEAR)
        draw = ImageDraw.Draw(im)
        left, top, size = tile_bounds(z, x, y)
        k = 256 * S / size                      # pixels per Mercator metre
        groups = defaultdict(list)
        if z >= 9:
            for kind, rings, *_ in self._shapes(left - 30 / k, top + 30 / k, size + 60 / k):
                groups[kind].append([[((px - left) * k, (top - py) * k) for px, py in r] for r in rings])
        for rings in groups['water']:
            for r in rings:
                if len(r) > 2:
                    draw.polygon(r, fill=(160, 197, 222))
        for rings in groups['island']:
            for r in rings:
                if len(r) > 2:
                    draw.polygon(r, fill=(222, 218, 206))
        if z >= 12:
            for rings in groups['stream']:
                draw.line(rings[0], fill=(120, 168, 203), width=S)
        for rings in groups['rail']:
            if z >= 12:
                draw.line(rings[0], fill=(90, 90, 96), width=S)
        for part in ('case', 'fill'):
            for kind in ('path', 'track', 'minor', 'major'):
                first, metres = ROADS[kind]
                if z < first:
                    continue
                w = max({'major': 2.5, 'minor': 1.5}.get(kind, 1) * S, metres * k)
                for rings in groups[kind]:
                    if kind in ('path', 'track'):
                        if part == 'fill':
                            draw.line(rings[0], fill=(150, 95, 45), width=max(S, round(w / 2)))
                    elif part == 'case':
                        draw.line(rings[0], fill=(120, 110, 100), width=round(w) + S, joint='curve')
                    else:
                        fill = (250, 214, 130) if kind == 'major' else (255, 255, 255)
                        draw.line(rings[0], fill=fill, width=max(1, round(w)), joint='curve')
        buf = io.BytesIO()
        im.resize((256, 256), Image.LANCZOS).save(buf, 'PNG')
        return buf.getvalue()

    def buildings(self, z, x, y):
        """PNG bytes of a transparent tile with only the buildings, or None without any."""
        from PIL import Image, ImageDraw
        left, top, size = tile_bounds(z, x, y)
        S = 2
        k = 256 * S / size
        found = [s for s in self._shapes(left, top, size) if s[0] == 'building'] if z >= 14 else []
        if not found:
            return None
        im = Image.new('RGBA', (256 * S, 256 * S), (140, 120, 108, 0))
        draw = ImageDraw.Draw(im)
        for s in found:
            for i, ring in enumerate(s[1]):
                if len(ring) > 2:       # the first is the outline, the rest are courtyards
                    draw.polygon([((px - left) * k, (top - py) * k) for px, py in ring],
                                 fill=(140, 120, 108, 0) if i else (190, 172, 158, 255),
                                 outline=(140, 120, 108, 255))
        buf = io.BytesIO()
        im.resize((256, 256), Image.LANCZOS).save(buf, 'PNG')
        return buf.getvalue()

    # ---------------------------------------------------------------- 3D
    def height_at(self, x, y):
        """Elevation in metres at arrays of Web Mercator x, y (bilinear), NaN where unknown."""
        c = (x - self.meta['x0']) / self.meta['cell'] - 0.5
        r = (self.meta['y1'] - y) / self.meta['cell'] - 0.5
        H, W = self.height.shape
        inside = (c >= -0.5) & (c <= W - 0.5) & (r >= -0.5) & (r <= H - 0.5)
        c, r = np.clip(c, 0, W - 1.001), np.clip(r, 0, H - 1.001)
        ci, ri = c.astype(int), r.astype(int)
        fc, fr = c - ci, r - ri
        z = 0.0
        for dr, dc, w in ((0, 0, (1 - fr) * (1 - fc)), (0, 1, (1 - fr) * fc),
                          (1, 0, fr * (1 - fc)), (1, 1, fr * fc)):
            code = self.height[ri + dr, ci + dc]
            z = z + w * np.where(code == NO_HEIGHT, np.nan, code)
        return np.where(inside, self.meta['elevation'][0] + z * height_step(self.meta), np.nan)

    def height_tile(self, z, x, y):
        """Elevations on the corners of 64 x 64 cells, float32, from the north-west; or None."""
        if self.height is None:
            return None
        left, top, size = tile_bounds(z, x, y)
        k = np.arange(HEIGHT_CELLS + 1) * size / HEIGHT_CELLS
        got = self.height_at(*np.meshgrid(left + k, top - k))
        return got.astype('<f4').tobytes() if np.isfinite(got).any() else None

    def blocks(self, z, x, y):
        """
        JSON bytes of the buildings that start in a tile: [bottom, top, measured, rings], with
        elevations in metres and rings as [x, y, x, y, ...] from the tile's north-west corner.
        """
        if self.height is None:
            return None
        left, top, size = tile_bounds(z, x, y)
        found = [s for s in self._shapes(left, top, size)
                 if s[0] == 'building' and len(s[1][0]) > 3
                 and left <= s[2][0] < left + size and top - size <= s[2][1] < top]
        if not found:
            return None
        ground = self.height_at(*np.concatenate([s[1][0] for s in found]).T)
        out, i = [], 0
        for _, rings, _, _, tall in found:
            g = ground[i:i + len(rings[0])]
            i += len(rings[0])
            if np.isnan(g).any():
                continue
            out.append([round(float(g.min()) - 0.5, 2),
                        round(float(np.median(g)) + (tall or ASSUMED_HEIGHT), 2), tall is not None,
                        [((r - (left, top)).round(1)).ravel().tolist() for r in rings]])
        return json.dumps(out, separators=(',', ':')).encode()

    def satellite(self, z, x, y):
        """JPEG bytes; zoomed in further than the images go, an enlarged part of one."""
        for up in range(0, min(z, 8) + 1):
            path = os.path.join(self.path, 'imagery', str(z - up), str(x >> up), f'{y >> up}.jpg')
            if not os.path.exists(path):
                continue
            if up == 0:
                with open(path, 'rb') as f:
                    return f.read()
            from PIL import Image
            part, mask = 256 / 2 ** up, 2 ** up - 1
            l, t = (x & mask) * part, (y & mask) * part
            buf = io.BytesIO()
            Image.open(path).convert('RGB').resize(
                (256, 256), Image.BICUBIC, box=(l, t, l + part, t + part)).save(buf, 'JPEG', quality=85)
            return buf.getvalue()
        return None
