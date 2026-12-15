#!/usr/bin/env python3
"""
Prepare the 3D map and the background maps for the web map (go2_map_ui.py), so that both
work without internet.
Run it once with internet, on the laptop, after fetch_dem.py. The robot doesn't need them.

    ros2 run go2_elevation fetch_map.py                 # all sites
    ros2 run go2_elevation fetch_map.py mdrs            # one site

Adds to ~/.ros/go2_elevation/<site>/:
    shade.npy   shaded relief from dem.tif, uint8, 255 = no data
    height.npy  elevation from dem.tif, uint16, for the 3D map
    osm.json    roads, buildings, water and place names (OpenStreetMap contributors, ODbL);
                building heights from the survey, where sites.yaml names a surface
    imagery/    satellite image tiles, where sites.yaml names a source

Can be interrupted and run again: what is there is kept. To update, delete it first.
"""
import argparse
import json
import math
import os
import tempfile
import threading
import time
import urllib.error
import urllib.parse
import urllib.request
from collections import defaultdict
from concurrent.futures import ThreadPoolExecutor

import numpy as np
import yaml

from go2_elevation.base_map import NO_HEIGHT, height_step
from go2_elevation.slope_grid import DEFAULT_DIR, EARTH_R

AGENT = {'User-Agent': 'go2-offline-map/1.0'}
# The main server every other time; the others are often down
OVERPASS = ('https://overpass-api.de/api/interpreter',
            'https://overpass.kumi.systems/api/interpreter',
            'https://overpass-api.de/api/interpreter',
            'https://overpass.private.coffee/api/interpreter')
ROAD_KINDS = {
    **dict.fromkeys(('motorway', 'trunk', 'primary', 'secondary', 'tertiary', 'motorway_link',
                     'trunk_link', 'primary_link', 'secondary_link', 'tertiary_link'), 'major'),
    **dict.fromkeys(('residential', 'unclassified', 'living_street', 'road', 'service'), 'minor'),
    'track': 'track',
    **dict.fromkeys(('path', 'footway', 'cycleway', 'bridleway', 'pedestrian', 'steps'), 'path'),
}


def make_shade(path, meta):
    """Relief lit from the north-west, with a little light from the other sides."""
    import rasterio
    from rasterio.windows import Window
    out = os.path.join(path, 'shade.npy')
    if os.path.exists(out):
        return
    print('  shaded relief')
    H, W, cell, B = meta['height'], meta['width'], meta['cell'], 2048
    shade = np.lib.format.open_memmap(out + '.part', 'w+', np.uint8, (H, W))

    def block(rc):
        r0, c0 = rc
        h, w = min(B, H - r0), min(B, W - c0)
        with rasterio.open(os.path.join(path, 'dem.tif')) as d:
            z = d.read(1, window=Window(c0 - 1, r0 - 1, w + 2, h + 2), boundless=True,
                       fill_value=d.nodata)
            z = np.where(z == d.nodata, np.nan, z)
        ground = (cell / np.cosh((meta['y1'] - (np.arange(r0, r0 + h) + 0.5) * cell) / EARTH_R))[:, None]
        east = (z[1:-1, 2:] - z[1:-1, :-2]) / (2 * ground)
        north = (z[:-2, 1:-1] - z[2:, 1:-1]) / (2 * ground)
        norm = np.sqrt(1 + east ** 2 + north ** 2)
        light = 0.0
        for azimuth, weight in ((315, 0.6), (270, 0.2), (0, 0.2)):
            a = math.radians(azimuth)
            lit = (math.sin(math.radians(45)) - math.cos(math.radians(45)) *
                   (math.sin(a) * east + math.cos(a) * north)) / norm
            light = light + weight * np.clip(lit, 0, 1)
        # Flat ground, 0.71, becomes light grey
        code = np.clip(np.nan_to_num(light) * 1.25, 0, 1) * 254
        shade[r0:r0 + h, c0:c0 + w] = np.where(np.isfinite(light), code, 255).astype(np.uint8)
    with ThreadPoolExecutor(6) as pool:
        list(pool.map(block, [(r, c) for r in range(0, H, B) for c in range(0, W, B)]))
    shade.flush()
    os.replace(out + '.part', out)


def make_height(path, meta):
    """dem.tif in a form the map server can read without rasterio, and at any scale."""
    import rasterio
    from rasterio.windows import Window
    out = os.path.join(path, 'height.npy')
    if os.path.exists(out):
        return
    print('  heights for the 3D map')
    H, W, B = meta['height'], meta['width'], 2048
    low, step = meta['elevation'][0], height_step(meta)
    height = np.lib.format.open_memmap(out + '.part', 'w+', np.uint16, (H, W))

    def block(rc):
        r0, c0 = rc
        h, w = min(B, H - r0), min(B, W - c0)
        with rasterio.open(os.path.join(path, 'dem.tif')) as d:
            z = d.read(1, window=Window(c0, r0, w, h))
            known = z != d.nodata
        height[r0:r0 + h, c0:c0 + w] = np.where(known, np.round((z - low) / step), NO_HEIGHT)
    with ThreadPoolExecutor(6) as pool:
        list(pool.map(block, [(r, c) for r in range(0, H, B) for c in range(0, W, B)]))
    height.flush()
    os.replace(out + '.part', out)


def make_building_heights(path, meta, surface):
    """Adds to each building in osm.json its height: median of roof minus ground, or null."""
    import rasterio
    from rasterio.features import rasterize
    from rasterio.transform import Affine
    from rasterio.warp import Resampling, reproject, transform_bounds
    from rasterio.windows import Window, from_bounds

    from fetch_dem import arcgis_files, datum_shift
    file = os.path.join(path, 'osm.json')
    with open(file) as f:
        data = json.load(f)
    if data.get('heights'):
        return
    print(f"{meta['name']}: building heights")
    x0, y1, cell, GROUP = meta['x0'], meta['y1'], meta['cell'], 1000
    groups = defaultdict(list)      # buildings near each other share one read
    for shape in data['shapes']:
        if shape[0] == 'building':
            x, y = shape[1][0][0]
            groups[int((x - x0) / cell // GROUP), int((y1 - y) / cell // GROUP)].append(shape)
    local = threading.local()

    def measure(files, shapes):
        pts = np.concatenate([np.array(s[1][0]) for s in shapes])
        c0, c1 = ((pts[:, 0].min() - x0) / cell - 2, (pts[:, 0].max() - x0) / cell + 3)
        r0, r1 = ((y1 - pts[:, 1].max()) / cell - 2, (y1 - pts[:, 1].min()) / cell + 3)
        c0, r0 = max(0, int(c0)), max(0, int(r0))
        c1, r1 = min(meta['width'], int(c1)), min(meta['height'], int(r1))
        if c1 - c0 < 3 or r1 - r0 < 3:
            return 0
        ds = local.__dict__.setdefault('ds', {})

        def opened(p):
            if p not in ds:
                ds[p] = rasterio.open(p)
            return ds[p]
        dem = opened(os.path.join(path, 'dem.tif'))
        ground = dem.read(1, window=Window(c0, r0, c1 - c0, r1 - r0))
        ground = np.where(ground == dem.nodata, np.nan, ground)
        T = Affine(cell, 0, x0 + c0 * cell, 0, -cell, y1 - r0 * cell)
        roof = np.full(ground.shape, np.nan, np.float32)
        for p, (dx, dy) in files:
            d = opened(p)
            b = transform_bounds('EPSG:3857', d.crs, T.c - dx, T.f - dy - (r1 - r0) * cell,
                                 T.c - dx + (c1 - c0) * cell, T.f - dy, densify_pts=21)
            win = from_bounds(*b, transform=d.transform)
            c, r = max(0, int(win.col_off) - 2), max(0, int(win.row_off) - 2)
            c_end = min(d.width, int(win.col_off + win.width) + 3)
            r_end = min(d.height, int(win.row_off + win.height) + 3)
            if c_end - c < 2 or r_end - r < 2:
                continue
            win = Window(c, r, c_end - c, r_end - r)
            a = d.read(1, window=win).astype(np.float32)
            a[(a == np.float32(d.nodata if d.nodata is not None else -9999)) | (a < -500)] = np.nan
            part = np.full(ground.shape, np.nan, np.float32)
            reproject(a * surface.get('z_scale', 1.0), part, src_transform=d.window_transform(win),
                      src_crs=d.crs, dst_crs='EPSG:3857',
                      dst_transform=Affine(cell, 0, T.c - dx, 0, -cell, T.f - dy),
                      src_nodata=np.nan, dst_nodata=np.nan, resampling=Resampling.nearest)
            roof = np.where(np.isnan(roof), part, roof)
        above, n = roof - ground, 0
        for s in shapes:
            if len(s[1][0]) < 4:
                continue
            ring = np.array(s[1][0])
            c, r = (ring[:, 0].min() - T.c) / cell, (T.f - ring[:, 1].max()) / cell
            c_end, r_end = (ring[:, 0].max() - T.c) / cell, (T.f - ring[:, 1].min()) / cell
            c, r = max(0, int(c)), max(0, int(r))
            part = above[r:int(r_end) + 1, c:int(c_end) + 1]
            if not part.size:
                continue
            mask = rasterize([{'type': 'Polygon', 'coordinates': s[1]}], part.shape,
                             transform=T * Affine.translation(c, r), all_touched=True).astype(bool)
            h = part[mask & np.isfinite(part)]
            # Lower: built after the survey, or gone
            if len(h) and 1.5 <= (m := float(np.median(h))) < 150:
                s[2] = round(m, 1)
                n += 1
        return n

    for s in data['shapes']:
        if s[0] == 'building':
            s[2:] = [None]
    w, s, e, n = meta['bbox']
    with tempfile.TemporaryDirectory(dir=path) as cache, rasterio.Env(
            GDAL_DISABLE_READDIR_ON_OPEN='EMPTY_DIR', GDAL_HTTP_MAX_RETRY=5, GDAL_HTTP_RETRY_DELAY=2):
        files = (arcgis_files(surface, meta['bbox'], cache) if 'arcgis' in surface
                 else ['/vsicurl/' + surface['cog']])
        with rasterio.open(files[0]) as d:
            shift, _ = datum_shift(d.crs, (w + e) / 2, (s + n) / 2)
        files = [(p, shift) for p in files]
        with ThreadPoolExecutor(6) as pool:
            done = sum(pool.map(lambda g: measure(files, g), groups.values()))
    data['heights'] = True
    write_json(file, data)
    print(f'    measured {done} of {sum(map(len, groups.values()))}')


def write_json(file, data):
    with open(file + '.part', 'w') as f:
        json.dump(data, f, separators=(',', ':'))
    os.replace(file + '.part', file)


def overpass(query):
    wait = 10
    for attempt in range(12):
        try:
            req = urllib.request.Request(OVERPASS[attempt % len(OVERPASS)], headers=AGENT,
                                         data=urllib.parse.urlencode({'data': query}).encode())
            with urllib.request.urlopen(req, timeout=300) as r:
                d = json.load(r)
            if 'remark' not in d:     # a remark means it ran out of time or memory
                return d['elements']
            why = d['remark']
        except (OSError, ValueError) as e:
            why = e
        print(f'    no answer ({why}), trying again in {wait:.0f} s')
        time.sleep(wait)
        wait = min(60, wait * 1.5)
    return None


def join_rings(lines):
    """Lines that share end points → closed rings."""
    lines, rings = [list(line) for line in lines if len(line) > 1], []
    while lines:
        ring = lines.pop()
        while ring[0] != ring[-1]:
            for i, line in enumerate(lines):
                if line[0] == ring[-1]:
                    ring += lines.pop(i)[1:]
                elif line[-1] == ring[-1]:
                    ring += lines.pop(i)[-2::-1]
                else:
                    continue
                break
            else:
                break       # open, e.g. cut off at the edge of the area
        rings.append(ring)
    return rings


def make_osm(path, meta):
    out = os.path.join(path, 'osm.json')
    if os.path.exists(out):
        return True
    print(f"{meta['name']}: roads, buildings and water")
    w, s, e, n = meta['bbox']
    box = f'({s},{w},{n},{e})'

    def xy(points):
        return [[round(EARTH_R * math.radians(p['lon']), 1), round(EARTH_R * math.log(
            math.tan(math.pi / 4 + math.radians(p['lat']) / 2)), 1)] for p in points if p]
    shapes = []
    elements = overpass(f'''[out:json][timeout:240];(
        way[highway]{box}; way[railway=rail]{box}; way[building]{box}; way[natural=water]{box};
        relation[building]{box};
        way[waterway~"^(river|stream|canal)$"]{box}; relation[natural=water]{box};
        node[place~"^(city|town|village|hamlet|locality|suburb)$"]{box};
        node[natural=peak]{box};);out geom;''')
    if elements is None:
        return False
    places = []
    for el in elements:
        t = el.get('tags', {})
        if el['type'] == 'node':
            if 'name' in t:
                places.append({'name': t['name'], 'lat': el['lat'], 'lon': el['lon'],
                               'kind': t.get('place', 'peak')})
        elif el['type'] == 'relation' and 'building' in t:
            outer, inner = (join_rings([xy(m['geometry']) for m in el['members']
                                        if m.get('role') == role and 'geometry' in m])
                            for role in ('outer', 'inner'))
            # Courtyards, if it is clear what they belong to
            for ring in outer:
                shapes.append(('building', [ring] + (inner if len(outer) == 1 else [])))
        elif el['type'] == 'relation':
            for role, kind in (('outer', 'water'), ('inner', 'island')):
                for ring in join_rings([xy(m['geometry']) for m in el['members']
                                        if m.get('role') == role and 'geometry' in m]):
                    shapes.append((kind, [ring]))
        elif 'geometry' in el:
            kind = ('water' if t.get('natural') == 'water' else 'building' if 'building' in t
                    else 'stream' if 'waterway' in t else 'rail' if 'railway' in t
                    else ROAD_KINDS.get(t.get('highway')))
            line = xy(el['geometry'])
            if kind and len(line) > 1:
                shapes.append((kind, [line]))
    write_json(out, {'source': 'OpenStreetMap contributors, ODbL', 'places': places,
                     'shapes': shapes})
    print(f'    {len(shapes)} shapes, {len(places)} place names')
    return True


def make_imagery(path, meta, source):
    jobs = []
    w, s, e, n = meta['bbox']
    for z in range(8, source['max_zoom'] + 1):
        def tile(lon, lat):
            return (int((lon + 180) / 360 * 2 ** z),
                    int((1 - math.asinh(math.tan(math.radians(lat))) / math.pi) / 2 * 2 ** z))
        (x0, y0), (x1, y1) = tile(w, n), tile(e, s)
        for x in range(x0, x1 + 1):
            for y in range(y0, y1 + 1):
                file = os.path.join(path, 'imagery', str(z), str(x), f'{y}.jpg')
                if not os.path.exists(file):
                    jobs.append((source['url'].format(z=z, x=x, y=y), file))
    if not jobs:
        return
    print(f'  {len(jobs)} satellite image tiles')

    def get(job):
        url, file = job
        os.makedirs(os.path.dirname(file), exist_ok=True)
        for attempt in range(4):
            try:
                with urllib.request.urlopen(urllib.request.Request(url, headers=AGENT), timeout=60) as r:
                    data = r.read()
                if data[:2] != b'\xff\xd8':
                    return 1                        # not a JPEG
                with open(file + '.part', 'wb') as f:
                    f.write(data)
                os.replace(file + '.part', file)
                return 0
            except urllib.error.HTTPError as err:
                if err.code == 404:
                    return 1
            except OSError:
                pass
            time.sleep(2 ** attempt)
        return 1
    with ThreadPoolExecutor(6) as pool:
        missing = sum(pool.map(get, jobs))
    if missing:
        print(f'    {missing} tiles not available; run again to retry')


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('site', nargs='*', help='sites (default: all that fetch_dem.py prepared)')
    ap.add_argument('--sites-file', help='default: config/sites.yaml of go2_elevation')
    ap.add_argument('--data-dir', default=DEFAULT_DIR)
    args = ap.parse_args()
    if not args.sites_file:
        from ament_index_python.packages import get_package_share_directory
        args.sites_file = os.path.join(get_package_share_directory('go2_elevation'), 'config', 'sites.yaml')
    with open(args.sites_file) as f:
        sites = yaml.safe_load(f)
    prepared = []
    for name in args.site or sites:
        path = os.path.join(args.data_dir, name)
        if not os.path.exists(os.path.join(path, 'site.json')):
            print(f'{name}: not prepared, run fetch_dem.py {name} first')
            continue
        print(name)
        with open(os.path.join(path, 'site.json')) as f:
            meta = json.load(f)
        try:
            make_shade(path, meta)
            make_height(path, meta)
        except ImportError as e:
            raise SystemExit(f'{e}. Run: sudo apt install python3-rasterio python3-pyproj')
        if 'imagery' in sites.get(name, {}):
            make_imagery(path, meta, sites[name]['imagery'])
        prepared.append((path, meta, sites.get(name, {}).get('surface')))
    # Last, because the public servers can be busy for a long time
    missing = False
    for path, meta, surface in prepared:
        if not make_osm(path, meta):
            missing = True
        elif surface:
            make_building_heights(path, meta, surface)
    if missing:
        raise SystemExit('Some roads, buildings and water are missing: the OpenStreetMap servers '
                         'did not answer. Run this again later; what is done is kept.')


if __name__ == '__main__':
    main()
