#!/usr/bin/env python3
"""
Download lidar bare-earth elevation for the sites in config/sites.yaml and turn it
into the slope grids that elevation_prior_node.py uses.

    ros2 run go2_elevation fetch_dem.py                 # all sites
    ros2 run go2_elevation fetch_dem.py corvallis       # one site
    ros2 run go2_elevation fetch_dem.py --list

Needs internet, once, on the laptop:  sudo apt install python3-rasterio python3-pyproj

Writes to ~/.ros/go2_elevation/<site>/ (a few GB in total):
    slope.npy   uint8, slope in 0.5 degree steps, 255 = no data
    site.json   position of the grid, sources, coverage
    dem.tif     elevation in metres on the same grid

The grid is Web Mercator (what web maps use), so a lat/lon lookup is plain math.
The surveys are in NAD83, which is 1-2 m away from the WGS84 that GPS reports here;
the grid is shifted onto WGS84 (ITRF2014 at today's epoch).
"""
import argparse
import datetime
import json
import math
import os
import threading
import urllib.parse
import urllib.request
from concurrent.futures import ThreadPoolExecutor

import numpy as np
import yaml

EARTH_R = 6378137.0
BLOCK = 2048
PAD = 8
DEFAULT_DIR = os.path.expanduser('~/.ros/go2_elevation')


def merc(lon, lat):
    return (EARTH_R * math.radians(lon),
            EARTH_R * math.log(math.tan(math.pi / 4 + math.radians(lat) / 2)))


def unmerc(x, y):
    return math.degrees(x / EARTH_R), math.degrees(2 * math.atan(math.exp(y / EARTH_R)) - math.pi / 2)


def download(url, path, tries=4):
    """To a .part file first, so an interrupted run doesn't leave a broken file behind."""
    if os.path.exists(path):
        return path
    for attempt in range(tries):
        try:
            with urllib.request.urlopen(url, timeout=300) as r, open(path + '.part', 'wb') as f:
                while chunk := r.read(1 << 20):
                    f.write(chunk)
                size = r.headers.get('Content-Length')
            if size and os.path.getsize(path + '.part') != int(size):
                raise OSError('truncated download')
            os.replace(path + '.part', path)
            return path
        except OSError as e:
            if attempt == tries - 1:
                raise SystemExit(f'Download failed: {url}\n  {e}')


# ------------------------------------------------------------------ sources
def arcgis_files(src, bbox, cache):
    """The area as 2000 px GeoTIFFs (larger requests get HTTP 500), at native resolution and on the native pixel grid."""
    import rasterio
    from rasterio.warp import transform_bounds
    with urllib.request.urlopen(src['arcgis'] + '?f=json', timeout=60) as r:
        info = json.load(r)
    crs = 'EPSG:%d' % info['spatialReference']['latestWkid']
    px, step = src['pixel'], src['pixel'] * 2000
    w, s, e, n = transform_bounds('EPSG:4326', crs, *bbox, densify_pts=21)
    x0, y0 = math.floor(w / step) * step, math.floor(s / step) * step
    jobs = []
    for i in range(math.ceil((e - x0) / step)):
        for j in range(math.ceil((n - y0) / step)):
            b = (x0 + i * step, y0 + j * step, x0 + (i + 1) * step, y0 + (j + 1) * step)
            q = urllib.parse.urlencode({
                'bbox': ','.join(map(repr, b)), 'size': '2000,2000', 'format': 'tiff',
                'pixelType': 'F32', 'interpolation': 'RSP_NearestNeighbor',
                'noData': -9999, 'f': 'image'})
            jobs.append((f"{src['arcgis']}/exportImage?{q}",
                         os.path.join(cache, f'arcgis_{int(b[0])}_{int(b[1])}_{px}.tif')))

    def get(job):
        path = download(*job)
        try:
            with rasterio.open(path) as d:
                assert d.crs and abs(d.res[0] - px) < 1e-6
        except Exception as e:
            os.remove(path)
            raise SystemExit(f'Not the expected raster from {job[0]}: {e}')
        return path
    with ThreadPoolExecutor(4) as pool:
        return list(pool.map(get, jobs))


def tnm_files(src, bbox, cache):
    items, total = [], 1
    while len(items) < total:
        q = urllib.parse.urlencode({'datasets': src['tnm'], 'bbox': ','.join(map(str, bbox)),
                                    'max': 100, 'offset': len(items)})
        with urllib.request.urlopen('https://tnmaccess.nationalmap.gov/api/v1/products?' + q,
                                    timeout=120) as r:
            d = json.load(r)
        total = d['total']
        if not d['items']:
            break
        items += d['items']
    urls = sorted({i['downloadURL'] for i in items if src['match'] in i['title']})
    if not urls:
        raise SystemExit(f"The National Map returned nothing for {src}; try again later.")
    with ThreadPoolExecutor(6) as pool:
        return list(pool.map(lambda u: download(u, os.path.join(cache, u.rsplit('/', 1)[1])), urls))


def source_files(src, bbox, cache):
    if 'arcgis' in src:
        return arcgis_files(src, bbox, cache)
    if 'tnm' in src:
        return tnm_files(src, bbox, cache)
    return ['/vsicurl/' + src['cog']]


def datum_shift(crs, lon, lat):
    """
    (dx, dy) in Web Mercator to add to what GDAL makes of `crs` to get to WGS84 as GPS
    reports it. GDAL treats NAD83 as equal to WGS84 for lack of a better default.
    """
    import pyproj
    import rasterio.warp
    crs = pyproj.CRS(crs.to_wkt())
    if crs.is_compound:
        crs = crs.sub_crs_list[0]
    year = datetime.date.today().year + datetime.date.today().month / 12
    canada = 'CSRS' in crs.name or 'CSRS' in crs.geodetic_crs.name
    nad83_3d = 8254 if canada else 6319     # NAD83(CSRS)v7, NAD83(2011)
    lon83, lat83 = lon, lat                 # take the point as NAD83 coordinates
    x, y = pyproj.Transformer.from_crs(crs.geodetic_crs, crs, always_xy=True).transform(lon83, lat83)
    gx, gy = rasterio.warp.transform(crs.to_wkt(), 'EPSG:3857', [x], [y])
    to_itrf = pyproj.Transformer.from_crs(nad83_3d, 7912, always_xy=True)
    lon_w, lat_w, *_ = to_itrf.transform(lon83, lat83, 0.0, year)
    tx, ty = merc(lon_w, lat_w)
    k = math.cos(math.radians(lat))
    shift_m = [(tx - merc(lon83, lat83)[0]) * k, (ty - merc(lon83, lat83)[1]) * k]
    if not 0.5 < math.hypot(*shift_m) < 3.0:
        raise SystemExit(f'Implausible NAD83 to WGS84 shift {shift_m} m; check the PROJ install.')
    return (tx - gx[0], ty - gy[0]), shift_m


# ------------------------------------------------------------------ processing
def slope_deg(z, cell):
    """Horn's 3x3 slope in degrees. cell: ground size of a cell per row, metres."""
    z = np.pad(z, 1, constant_values=np.nan)
    a, b, c = z[:-2, :-2], z[:-2, 1:-1], z[:-2, 2:]
    d, f = z[1:-1, :-2], z[1:-1, 2:]
    g, h, i = z[2:, :-2], z[2:, 1:-1], z[2:, 2:]
    gx = ((c + 2 * f + i) - (a + 2 * d + g)) / (8 * cell)
    gy = ((g + 2 * h + i) - (a + 2 * b + c)) / (8 * cell)
    return np.degrees(np.arctan(np.hypot(gx, gy)))


def build(name, site, root, keep_cache):
    import rasterio
    from rasterio.enums import Resampling
    from rasterio.transform import Affine
    from rasterio.warp import reproject, transform_bounds
    from rasterio.windows import Window, from_bounds

    out = os.path.join(root, name)
    cache = os.path.join(out, 'cache')
    os.makedirs(cache, exist_ok=True)
    w, s, e, n = site['bbox']
    lat_c, lon_c = (s + n) / 2, (w + e) / 2
    x0, y1 = merc(w, n)
    x1, y0 = merc(e, s)
    cell = site['resolution'] / math.cos(math.radians(lat_c))   # Mercator metres
    W, H = math.ceil((x1 - x0) / cell), math.ceil((y1 - y0) / cell)
    print(f"{name}: {site['label']}, {W} x {H} cells of {site['resolution']} m")

    files = []      # (path, z_scale, shift, bounds in 3857 with the shift, source index)
    shift_m = None
    for k, src in enumerate(site['sources']):
        paths = source_files(src, site['bbox'], cache)
        print(f'  source {k + 1}: {len(paths)} file(s)')
        for p in paths:
            with rasterio.open(p) as d:
                shift, shift_m = datum_shift(d.crs, lon_c, lat_c)
                b = transform_bounds(d.crs, 'EPSG:3857', *d.bounds, densify_pts=21)
            files.append((p, src.get('z_scale', 1.0), shift,
                          (b[0] + shift[0], b[1] + shift[1], b[2] + shift[0], b[3] + shift[1]), k))
    print(f'  NAD83 to WGS84: {shift_m[0]:+.2f} m east, {shift_m[1]:+.2f} m north')

    local = threading.local()

    def opened(path):
        ds = local.__dict__.setdefault('ds', {})
        if path not in ds:
            ds[path] = rasterio.open(path)
        return ds[path]

    def block(rc):
        r0, c0 = rc
        h, wd = min(BLOCK, H - r0), min(BLOCK, W - c0)
        T = Affine(cell, 0, x0 + (c0 - PAD) * cell, 0, -cell, y1 - (r0 - PAD) * cell)
        shape = (h + 2 * PAD, wd + 2 * PAD)
        bb = (T.c, T.f - shape[0] * cell, T.c + shape[1] * cell, T.f)
        rows = y1 - (np.arange(r0 - PAD, r0 + h + PAD) + 0.5) * cell
        ground = (cell / np.cosh(rows / EARTH_R))[:, None]
        inner = slice(PAD, PAD + h), slice(PAD, PAD + wd)
        z, sl = np.full(shape, np.nan, np.float32), np.full(shape, np.nan, np.float32)
        used = np.zeros(len(site['sources']), np.int64)
        # Slope per source, then merged: surveys differ in height where they meet, and
        # that step would look like a cliff
        for k in range(len(site['sources'])):
            if not np.isnan(sl[inner]).any():
                break
            zk = elevation([f for f in files if f[4] == k], T, shape, bb)
            sk = slope_deg(zk, ground)
            take = np.isnan(sl) & np.isfinite(sk)
            sl[take] = sk[take]
            used[k] = int(take[inner].sum())
            take = np.isnan(z) & np.isfinite(zk)
            z[take] = zk[take]
        code = np.where(np.isfinite(sl), np.round(np.nan_to_num(sl) * 2), 255).astype(np.uint8)
        return r0, c0, code[inner], z[inner], used

    def elevation(files, T, shape, bb):
        """The files of one source, put together on the output grid."""
        z = np.full(shape, np.nan, np.float32)
        for path, zs, sh, fb, _ in files:
            hole = np.isnan(z)
            if not hole.any() or fb[0] > bb[2] or fb[2] < bb[0] or fb[1] > bb[3] or fb[3] < bb[1]:
                continue
            d = opened(path)
            sb = transform_bounds('EPSG:3857', d.crs, bb[0] - sh[0], bb[1] - sh[1],
                                  bb[2] - sh[0], bb[3] - sh[1], densify_pts=21)
            win = from_bounds(*sb, transform=d.transform)
            c, r = math.floor(win.col_off) - 4, math.floor(win.row_off) - 4
            c_end, r_end = c + math.ceil(win.width) + 9, r + math.ceil(win.height) + 9
            c, r = max(c, 0), max(r, 0)
            c_end, r_end = min(c_end, d.width), min(r_end, d.height)
            if c_end - c < 2 or r_end - r < 2:
                continue
            win = Window(c, r, c_end - c, r_end - r)
            a = d.read(1, window=win).astype(np.float32)
            bad = ~np.isfinite(a) | (a < -500) | (a * zs > 9000)
            if d.nodata is not None:
                bad |= a == np.float32(d.nodata)
            a = a * zs
            a[bad] = np.nan
            if bad.all():
                continue
            part = np.full(shape, np.nan, np.float32)
            reproject(a, part, src_transform=d.window_transform(win), src_crs=d.crs,
                      dst_transform=Affine(cell, 0, T.c - sh[0], 0, -cell, T.f - sh[1]),
                      dst_crs='EPSG:3857', src_nodata=np.nan, dst_nodata=np.nan,
                      resampling=Resampling.cubic)
            take = hole & np.isfinite(part)
            z[take] = part[take]
        return z

    slope = np.lib.format.open_memmap(os.path.join(out, 'slope.npy.part'), 'w+', np.uint8, (H, W))
    jobs = [(r, c) for r in range(0, H, BLOCK) for c in range(0, W, BLOCK)]
    prof = dict(driver='GTiff', width=W, height=H, count=1, dtype='float32', crs='EPSG:3857',
                transform=Affine(cell, 0, x0, 0, -cell, y1), nodata=-9999.0, tiled=True,
                blockxsize=512, blockysize=512, compress='deflate', predictor=3, zlevel=4,
                num_threads='all_cpus', bigtiff='yes')
    hist, used = np.zeros(256, np.int64), np.zeros(len(site['sources']), np.int64)
    zmin, zmax = np.inf, -np.inf
    env = rasterio.Env(GDAL_DISABLE_READDIR_ON_OPEN='EMPTY_DIR', GDAL_HTTP_MAX_RETRY=5,
                       GDAL_HTTP_RETRY_DELAY=2, GDAL_HTTP_MULTIRANGE='YES')
    part_tif = os.path.join(out, 'dem.part.tif')
    with env, rasterio.open(part_tif, 'w', **prof) as dem, ThreadPoolExecutor(8) as pool:
        # A few rows of blocks at a time, so results don't pile up in memory
        for start in range(0, len(jobs), 16):
            for r0, c0, code, z, u in pool.map(block, jobs[start:start + 16]):
                h, wd = code.shape
                slope[r0:r0 + h, c0:c0 + wd] = code
                dem.write(np.where(np.isfinite(z), z, -9999.0).astype(np.float32), 1,
                          window=Window(c0, r0, wd, h))
                hist += np.bincount(code.ravel(), minlength=256)
                used += u
                if np.isfinite(z).any():
                    zmin, zmax = min(zmin, np.nanmin(z)), max(zmax, np.nanmax(z))
            print(f'\r  {min(start + 16, len(jobs))}/{len(jobs)} blocks', end='', flush=True)
    print()
    slope.flush()
    valid = int(hist[:255].sum())
    if not valid:
        raise SystemExit(f'{name}: no elevation data at all in this area.')
    cdf = np.cumsum(hist[:255]) / valid
    meta = {
        'name': name, 'label': site['label'], 'bbox': site['bbox'],
        'resolution': site['resolution'], 'x0': x0, 'y1': y1, 'cell': cell,
        'width': W, 'height': H, 'slope_step': 0.5, 'nodata': 255,
        'coverage': valid / (W * H), 'elevation': [float(zmin), float(zmax)],
        'source_share': (used / max(used.sum(), 1)).round(4).tolist(),
        'sources': site['sources'], 'datum_shift_m': shift_m,
        'slope_percentiles': {p: float(np.searchsorted(cdf, p / 100) / 2) for p in (50, 90, 99)},
        'fetched': datetime.date.today().isoformat(),
    }
    os.replace(os.path.join(out, 'slope.npy.part'), os.path.join(out, 'slope.npy'))
    os.replace(part_tif, os.path.join(out, 'dem.tif'))
    with open(os.path.join(out, 'site.json'), 'w') as f:
        json.dump(meta, f, indent=1)
    if not keep_cache:
        for p in os.listdir(cache):
            os.remove(os.path.join(cache, p))
        os.rmdir(cache)
    print(f"  {100 * meta['coverage']:.1f}% covered, {zmin:.0f} to {zmax:.0f} m, "
          f"slope percentiles {meta['slope_percentiles']}, by source {meta['source_share']}")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('site', nargs='*', help='sites to fetch (default: all)')
    ap.add_argument('--sites-file', help='default: config/sites.yaml of go2_elevation')
    ap.add_argument('--data-dir', default=DEFAULT_DIR)
    ap.add_argument('--keep-cache', action='store_true', help='keep the downloaded originals')
    ap.add_argument('--list', action='store_true', help='list the sites and exit')
    args = ap.parse_args()
    if not args.sites_file:
        from ament_index_python.packages import get_package_share_directory
        args.sites_file = os.path.join(get_package_share_directory('go2_elevation'), 'config', 'sites.yaml')
    with open(args.sites_file) as f:
        sites = yaml.safe_load(f)
    if args.list:
        for k, v in sites.items():
            have = os.path.exists(os.path.join(args.data_dir, k, 'site.json'))
            print(f"{k:12} {v['resolution']} m  {'ready  ' if have else 'missing'}  {v['label']}")
        return
    unknown = set(args.site) - set(sites)
    if unknown:
        ap.error(f"unknown site {', '.join(unknown)}; have {', '.join(sites)}")
    try:
        import pyproj, rasterio  # noqa: F401, E401
    except ImportError as e:
        raise SystemExit(f'{e}. Run: sudo apt install python3-rasterio python3-pyproj')
    for name in args.site or sites:
        build(name, sites[name], args.data_dir, args.keep_cache)


if __name__ == '__main__':
    main()
