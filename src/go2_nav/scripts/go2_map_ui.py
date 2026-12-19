#!/usr/bin/env python3
"""
Web map of the Go2 (Leaflet), served from the groundstation. Shows where the robot is
and sends it routes of waypoints placed on the map.

This only displays data and sends commands. On the robot, georef_node.py works out how
the map frame lies on the earth (/georef) and route_node.py walks the routes
(/route/...); both run with navigation.launch.py with_gps:=true.

The robot marker and trail come from localization: TF map → base_link, i.e.
RTAB-Map + EKF. Raw GPS positions are never drawn.

The slope layer is drawn from the lidar surveys prepared by go2_elevation's
fetch_dem.py. It is only for looking at; the planner gets the same data from
elevation_prior_node.py on the robot.

Works without internet: Leaflet and three.js are served from go2_nav/web, and the page
switches to the maps go2_elevation's fetch_map.py prepared when the online ones don't load.

/3d.html (the "3D" button) shows the same areas in 3D, from web/3d.html and web/3d.js.
It only displays; routes are placed and started on the 2D map.

Open http://localhost:8080 (port and bind address are parameters).
"""
import json
import math
import os
import re
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import rclpy
import tf2_ros
from ament_index_python.packages import get_package_share_directory
from geographic_msgs.msg import GeoPoint
from go2_control_interface.srv import StartRoute
from nav_msgs.msg import Path
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import CompressedImage, NavSatFix
from std_msgs.msg import Empty, String
from std_srvs.srv import Trigger

from go2_nav.geo import Georef, LATCHED

try:
    from go2_elevation.base_map import BaseMap
    from go2_elevation.slope_grid import COLORS as SLOPE_COLORS, load_sites
except ImportError:      # not built here; the page then has no slope layer or offline maps
    SLOPE_COLORS, load_sites = [], lambda: []

# Merryfield Hall, Oregon State University (OpenStreetMap)
MERRYFIELD = (44.5672596, -123.2743300)
# Shown when no terrain is prepared: Corvallis city limits [west, south, east, north]
CORVALLIS = {'name': 'Corvallis', 'bbox': [-123.3362174, 44.5199325, -123.2310359, 44.6072430]}

MAX_ROUTE_POINTS = 200   # as in route_node.py
NO_ROUTE = {'id': 0, 'state': 'idle', 'msg': '', 'idx': 0, 'points': [], 'strict': False,
            'remaining': None}


class MapUiNode(Node):
    def __init__(self):
        super().__init__('go2_map_ui')
        self.declare_parameter('port', 8080)
        # With any other address, everyone who can reach the laptop can drive the robot
        self.declare_parameter('host', '127.0.0.1')
        self.declare_parameter('gps_topic', '/ublox_gps_node/fix')
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('trail_spacing', 0.10)  # m between trail points

        self._lock = threading.Lock()
        self._buf = tf2_ros.Buffer()
        self._tl = tf2_ros.TransformListener(self._buf, self)

        self._georef = {'aligned': False, 'pairs': 0}   # latest /georef
        self._geo = None             # Georef, once aligned
        self._route = NO_ROUTE       # latest /route/status
        self._trail = []             # base_link xy in map frame
        self._pose = None            # (x, y, yaw) in map frame
        self._pose_stamp = None      # TF stamp of _pose
        self._pose_seen = 0.0        # when _pose_stamp last changed (local clock)
        self._plan = []              # Nav2's current path, map frame
        self._gps = {}

        self.create_subscription(
            NavSatFix, self.get_parameter('gps_topic').value, self._gps_cb, 10)
        self.create_subscription(Path, 'plan', self._plan_cb, 10)
        self.create_subscription(String, 'georef', self._georef_cb, LATCHED)
        self.create_subscription(String, 'route/status', self._route_cb, LATCHED)
        self.create_subscription(String, 'vision/info', self._vision_cb, LATCHED)
        self._vision = None          # latest vision/info
        self._vision_at = 0.0
        # Camera pictures only cross the network while the page shows them
        self._camera_sub = None
        self._camera_jpg = None      # (bytes, when)
        self._camera_wanted = 0.0
        self.create_timer(2.0, self._camera_tick)
        self._start = self.create_client(StartRoute, 'route/start')
        self._stop = self.create_client(Trigger, 'route/stop')
        # Lets the robot notice when the laptop is gone
        self._heartbeat = self.create_publisher(Empty, 'route/heartbeat', 10)
        self.create_timer(1.0, lambda: self._heartbeat.publish(Empty()))
        self.create_timer(0.1, self._pose_tick)

    # ---------------------------------------------------------------- commands (HTTP threads)
    def start_route(self, points, strict, task='gps', target='', radius=0.0):
        """Returns an error text or None."""
        req = StartRoute.Request(
            points=[GeoPoint(latitude=lat, longitude=lon) for lat, lon in points], strict=strict,
            task=task, target=target, search_radius=float(radius))
        res = self._call(self._start, req)
        if res is None:
            return ('No answer from the robot. Is navigation.launch.py running there with '
                    'with_gps:=true?')
        return None if res.success else res.message

    def stop_route(self):
        if self._call(self._stop, Trigger.Request()) is None:
            return 'The robot did not confirm the stop. Use the joystick.'

    @staticmethod
    def _call(client, request, timeout=3.0):
        """Response or None. The ROS thread keeps spinning meanwhile."""
        if not client.service_is_ready():
            return None
        done = threading.Event()
        future = client.call_async(request)
        future.add_done_callback(lambda _: done.set())
        if not done.wait(timeout):
            client.remove_pending_request(future)
            return None
        return future.result()

    # ---------------------------------------------------------------- ROS
    def _georef_cb(self, msg):
        geo = Georef.from_json(msg.data)
        with self._lock:
            if geo and self._geo and (geo.lat0, geo.lon0) != (self._geo.lat0, self._geo.lon0):
                self._trail = []     # the robot's stack was restarted: another map frame
            self._georef, self._geo = json.loads(msg.data), geo

    def _route_cb(self, msg):
        with self._lock:
            self._route = json.loads(msg.data)

    def _vision_cb(self, msg):
        with self._lock:
            self._vision, self._vision_at = json.loads(msg.data), time.monotonic()

    def camera_jpg(self):
        """Latest annotated camera picture (bytes) if it is fresh, else None."""
        with self._lock:
            self._camera_wanted = time.monotonic()
            if self._camera_sub is None:
                self._camera_sub = self.create_subscription(
                    CompressedImage, 'vision/annotated/compressed', self._camera_cb, 1)
            jpg = self._camera_jpg
        return jpg[0] if jpg and time.monotonic() - jpg[1] < 3.0 else None

    def _camera_cb(self, msg):
        with self._lock:
            self._camera_jpg = (bytes(msg.data), time.monotonic())

    def _camera_tick(self):
        with self._lock:
            if self._camera_sub is not None and time.monotonic() - self._camera_wanted > 10.0:
                self.destroy_subscription(self._camera_sub)
                self._camera_sub, self._camera_jpg = None, None

    def _plan_cb(self, msg: Path):
        step = len(msg.poses) // 100 + 1
        plan = [(p.pose.position.x, p.pose.position.y) for p in msg.poses[::step]]
        with self._lock:
            self._plan = plan

    def _lookup_xy(self, child):
        t = self._buf.lookup_transform(
            self.get_parameter('map_frame').value, child, Time())
        q = t.transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        return t.transform.translation.x, t.transform.translation.y, yaw, t.header.stamp

    def _pose_tick(self):
        try:
            x, y, yaw, stamp = self._lookup_xy(self.get_parameter('base_frame').value)
        except tf2_ros.TransformException:
            return
        with self._lock:
            self._pose = (x, y, yaw)
            if stamp != self._pose_stamp:
                self._pose_stamp, self._pose_seen = stamp, time.monotonic()
            spacing = self.get_parameter('trail_spacing').value
            if not self._trail or math.hypot(x - self._trail[-1][0], y - self._trail[-1][1]) >= spacing:
                self._trail.append((x, y))

    def _gps_cb(self, msg: NavSatFix):
        with self._lock:
            self._gps = {'status': msg.status.status, 'std': math.sqrt(
                max(msg.position_covariance[0], msg.position_covariance[4]))}

    # ---------------------------------------------------------------- state for the page
    def state(self):
        with self._lock:
            g, geo, route = self._georef, self._geo, self._route
            gps = dict(self._gps)
            if gps and 'max_std' in g:
                gps['used'] = gps['status'] >= 0 and gps['std'] <= g['max_std']
            out = {'gps': gps, 'pairs': g['pairs'], 'baseline': g.get('baseline'),
                   'aligned': False, 'have_pose': self._pose is not None,
                   'trail_len': len(self._trail), 'route': route,
                   # vision/info is sent every 5 s while vision_node.py runs
                   'vision': self._vision if time.monotonic() - self._vision_at < 12.0 else None}
            if geo is None or self._pose is None:
                return out
            x, y, yaw = self._pose
            lat, lon = geo.map_to_ll(x, y)
            # Heading in degrees clockwise from north, for the marker
            heading = (90.0 - math.degrees(yaw + geo.theta)) % 360.0
            out.update({
                'aligned': True, 'lat': lat, 'lon': lon, 'heading': heading,
                'fresh': time.monotonic() - self._pose_seen <= 2.0,
                # At most ~2000 points, and always up to the robot
                'trail': [geo.map_to_ll(px, py) for px, py in
                          self._trail[::len(self._trail) // 2000 + 1] + [(x, y)]],
                'plan': [geo.map_to_ll(px, py) for px, py in self._plan]
                if route['state'] == 'running' else [],
                'fit_rms': geo.rms, 'fit_used': g['fixes_used'],
            })
            return out

    def clear_trail(self):
        with self._lock:
            self._trail = self._trail[-1:]


PAGE = r"""<!doctype html>
<html lang="en"><head>
<meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1">
<title>Go2 Map</title>
<link rel="icon" href="data:,">
<link rel="stylesheet" href="/leaflet/leaflet.css">
<script src="/leaflet/leaflet.js"></script>
<script src="/slope_legend.js"></script>
<style>
  :root { --bg:#ffffff; --fg:#1d1d1f; --muted:#6b6b70; --panel:rgba(255,255,255,.94); --accent:#d73f09; --route:#1a66d6; --ok:#1a7f37; --warn:#b35900; --line:#e2e2e6; }
  @media (prefers-color-scheme: dark) { :root { --bg:#141416; --fg:#ececef; --muted:#9a9aa2; --panel:rgba(28,28,31,.94); --ok:#4cc26b; --warn:#f0a23b; --line:#333338; } }
  html,body { margin:0; height:100%; background:var(--bg); color:var(--fg); font:14px/1.4 system-ui,-apple-system,"Segoe UI",sans-serif; }
  #map { position:absolute; inset:0; }
  #panel { position:absolute; top:12px; left:56px; z-index:1000; background:var(--panel); border:1px solid var(--line);
           border-radius:10px; padding:10px 12px; width:270px; max-width:calc(100vw - 104px);
           max-height:calc(100vh - 48px); overflow-y:auto; box-shadow:0 2px 10px rgba(0,0,0,.15); }
  #panel h1 { font-size:15px; margin:0 0 6px; }
  #panel h1 + * { margin-top:0; }
  #route { margin-top:12px; padding-top:10px; border-top:1px solid var(--line); }
  .row { display:flex; justify-content:space-between; gap:12px; color:var(--muted); }
  .row b { color:var(--fg); font-weight:600; font-variant-numeric:tabular-nums; }
  #status { margin:6px 0; font-weight:600; }
  .ok { color:var(--ok); } .warn { color:var(--warn); }
  .btns { display:flex; gap:6px; margin-top:8px; flex-wrap:wrap; }
  button { font:inherit; padding:4px 10px; border-radius:6px; border:1px solid var(--line); background:var(--bg); color:var(--fg); cursor:pointer; }
  button:hover:enabled { border-color:var(--accent); }
  button:disabled { opacity:.45; cursor:default; }
  button[aria-pressed=true] { background:var(--route); border-color:var(--route); color:#fff; }
  #go { background:var(--accent); border-color:var(--accent); color:#fff; font-weight:600; }
  form { display:flex; gap:6px; }
  input { font:inherit; flex:1; min-width:0; padding:4px 8px; border-radius:6px; border:1px solid var(--line); background:var(--bg); color:var(--fg); }
  #offline { margin-top:8px; color:var(--warn); font-size:12px; }
  #slope-info { margin-top:8px; color:var(--muted); font-size:12px; }
  #slope-legend { color:var(--fg); }
  .seg span { color:var(--muted); align-self:center; min-width:38px; }
  #task-opts { margin-top:8px; display:grid; grid-template-columns:auto 1fr; gap:6px 8px; align-items:center; color:var(--muted); }
  #task-opts input, #task-opts select { font:inherit; padding:3px 6px; border-radius:6px; border:1px solid var(--line); background:var(--bg); color:var(--fg); min-width:0; }
  #task-help { color:var(--muted); font-size:12px; margin-top:6px; }
  #cam-box { margin-top:8px; }
  #cam-box img { width:100%; border-radius:6px; display:block; background:#000; }
  #cam-box div { color:var(--muted); font-size:12px; }
  .found { background:#b35900; border-radius:4px; }
  #strict-row { display:flex; align-items:center; gap:6px; margin-top:8px; cursor:pointer; }
  #strict { flex:none; margin:0; accent-color:var(--route); }
  #strict-help { color:var(--muted); font-size:12px; }
  #points { list-style:none; margin:8px 0 0; padding:0; max-height:28vh; overflow-y:auto; }
  #points li { display:flex; align-items:center; gap:8px; padding:2px 0; font-variant-numeric:tabular-nums; }
  #points li.done { color:var(--muted); }
  #points li span:nth-child(2) { flex:1; }
  #points button { padding:0 7px; }
  #note { margin-top:8px; overflow-wrap:anywhere; }
  .pin { display:flex; align-items:center; justify-content:center; box-sizing:border-box; width:24px; height:24px; flex:none; border-radius:50%;
         background:#1a66d6; border:2px solid #fff; color:#fff; font:600 12px/1 system-ui,sans-serif; box-shadow:0 1px 4px rgba(0,0,0,.4); }
  .pin.goal { background:#1a7f37; border-radius:5px; }
  .pin.done { background:#85858c; }
  .place { background:none; border:0; box-shadow:none; color:#222; font-weight:600; text-shadow:0 0 3px #fff,0 0 3px #fff,0 0 3px #fff; }
  .place::before { display:none; }
  .placing { cursor:crosshair !important; }
  .robot { width:28px; height:28px; }
  .robot svg { width:28px; height:28px; overflow:visible; }
</style></head><body>
<div id="map"></div>
<div id="panel">
  <h1>Go2 position</h1>
  <div id="status" class="warn">Connecting…</div>
  <div class="row"><span>GPS</span><b id="gps">–</b></div>
  <div class="row"><span>Alignment</span><b id="fit">–</b></div>
  <div class="row"><span>Trail</span><b id="trail">–</b></div>
  <div class="row"><span>Camera</span><b id="vision">–</b></div>
  <div class="btns">
    <button id="follow">Follow: on</button>
    <button id="clear">Clear trail</button>
    <button id="slope" aria-pressed="false">Slope</button>
    <button id="buildings" aria-pressed="false">Buildings</button>
    <button id="view3d">3D</button>
    <button id="camera" aria-pressed="false">Camera</button>
  </div>
  <div id="cam-box" hidden><img id="cam-img" alt="What the robot's camera sees, with its finds marked"><div id="cam-note"></div></div>
  <div class="btns" id="areas"></div>
  <div id="offline" hidden>No internet: using the stored maps.</div>
  <div id="slope-info" hidden>
    <div id="slope-legend"></div>
    <div>Bare ground only: buildings, walls and steps may be missing, and water looks flat.</div>
  </div>
  <div id="route">
    <h1>Route</h1>
    <div class="btns seg"><span>Task</span>
      <button id="task-gps" aria-pressed="true">GPS point</button><button id="task-aruco">ArUco</button><button id="task-object">Object</button>
    </div>
    <div id="task-opts" hidden>
      <label for="target-aruco" id="label-aruco">Marker ID</label><input id="target-aruco" placeholder="any" inputmode="numeric" autocomplete="off">
      <label for="target-object" id="label-object">Object</label><select id="target-object"><option value="">any</option></select>
      <label for="radius">Search radius</label><span><input id="radius" type="number" min="1" max="50" step="1" value="10" style="width:5em"> m</span>
    </div>
    <div id="task-help"></div>
    <form id="gps-form">
      <input id="gps-input" placeholder="44.56726, -123.27433" aria-label="Goal latitude, longitude" autocomplete="off">
      <button>Set goal</button>
    </form>
    <div class="btns">
      <button id="tool-goal" aria-pressed="false">Goal on map</button>
      <button id="tool-wp" aria-pressed="false">Waypoints</button>
    </div>
    <label id="strict-row"><input type="checkbox" id="strict"> Strict waypoints</label>
    <div id="strict-help"></div>
    <ol id="points"></ol>
    <div id="length" class="row"></div>
    <div id="note"></div>
    <div class="btns">
      <button id="go" disabled>Go</button>
      <button id="stop" disabled>Stop</button>
      <button id="clear-route">Clear route</button>
    </div>
  </div>
</div>
<script>
const $ = id => document.getElementById(id);
const MERRYFIELD = [__LAT__, __LON__];
// Prepared areas: [{ name, bbox: [west, south, east, north] }]
const AREAS = __AREAS__;
for (const a of AREAS) a.bounds = L.latLngBounds([a.bbox[1], a.bbox[0]], [a.bbox[3], a.bbox[2]]);
const map = L.map('map', { zoomControl: true, maxZoom: 21 });
// The whole area, beside the panel where there is room for both
function showArea(a) {
  map.fitBounds(a.bounds, { paddingTopLeft: [innerWidth > 800 ? 350 : 0, 0] });
  localStorage.setItem('go2-area', a.name);
}
showArea(AREAS.find(a => a.name === localStorage.getItem('go2-area')) ?? AREAS[0]);
const streets = L.tileLayer('https://tile.openstreetmap.org/{z}/{x}/{y}.png',
  { maxZoom: 21, maxNativeZoom: 19, attribution: '&copy; OpenStreetMap contributors' }).addTo(map);
const satellite = L.tileLayer('https://server.arcgisonline.com/ArcGIS/rest/services/World_Imagery/MapServer/tile/{z}/{y}/{x}',
  { maxZoom: 21, maxNativeZoom: 19, attribution: 'Imagery &copy; Esri' });
// Served by this page's own server, so also there without internet. Names come as markers.
const OSM = '&copy; OpenStreetMap contributors';
const terrain = L.layerGroup([
  L.tileLayer('/terrain/{z}/{x}/{y}.png?__STARTED__',
    { maxZoom: 21, maxNativeZoom: 19, attribution: `Terrain: DOGAMI, USGS, NRCan; ${OSM}` })]);
const names = L.layerGroup();
for (const p of __PLACES__) {
  const el = document.createElement('span');
  el.textContent = p.name;
  L.marker([p.lat, p.lon], { icon: L.divIcon({ className: '', iconSize: [0, 0] }), interactive: false })
    .bindTooltip(el, { permanent: true, direction: 'center', className: 'place' }).addTo(names);
}
// Towns and peaks only clutter the map when zoomed far out
const showNames = () => { if (map.getZoom() >= 12) names.addTo(terrain); else terrain.removeLayer(names); };
map.on('zoomend', showNames); showNames();
const layerControl = L.control.layers({ 'Streets': streets, 'Satellite': satellite, 'Terrain': terrain }).addTo(map);

// Without internet: terrain instead of streets, and the satellite images stored here.
// Reload the page to go back online.
let offline = false, tileErrors = 0;
function goOffline() {
  if (offline) return;
  offline = true;
  satellite.options.attribution = 'Imagery: USGS';
  satellite.setUrl('/satellite/{z}/{x}/{y}.jpg?__STARTED__');
  if (map.hasLayer(streets)) { streets.remove(); terrain.addTo(map); }
  layerControl.removeLayer(streets);
  $('offline').hidden = false;
}
for (const l of [streets, satellite])
  l.on('tileload', () => { tileErrors = 0; }).on('tileerror', () => { if (++tileErrors >= 4) goOffline(); });
// With the robot on the network but no internet, tiles can hang for long before they fail
fetch('https://tile.openstreetmap.org/0/0/0.png', { mode: 'no-cors', cache: 'no-store', signal: AbortSignal.timeout(4000) })
  .catch(goOffline);
L.marker(MERRYFIELD, { title: 'Merryfield Hall' }).addTo(map).bindTooltip('Merryfield Hall');

const trail = L.polyline([], { color: '#d73f09', weight: 4, opacity: .9 }).addTo(map);
const robotIcon = L.divIcon({ className: 'robot', iconSize: [28, 28], iconAnchor: [14, 14],
  html: '<svg viewBox="-14 -14 28 28"><g id="arrow"><circle r="9" fill="#d73f09" stroke="#fff" stroke-width="2.5"/>' +
        '<path d="M0,-13 L5,-5 L-5,-5 Z" fill="#d73f09" stroke="#fff" stroke-width="1.5"/></g></svg>' });
let robot = null, follow = true;

function setFollow(on) { follow = on; $('follow').textContent = 'Follow: ' + (on ? 'on' : 'off'); }
const post = (url, body) => fetch(url, { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(body ?? {}) });
$('follow').onclick = () => setFollow(!follow);
function viewButton(text, show) {
  const b = document.createElement('button');
  b.textContent = text;
  b.onclick = () => { setFollow(false); show(); };
  $('areas').append(b);
}
for (const a of AREAS) viewButton(a.name, () => showArea(a));
viewButton('Merryfield', () => map.setView(MERRYFIELD, 18));
$('clear').onclick = () => post('/clear');
map.on('dragstart', () => setFollow(false));

// Ground slope over either base map. __SLOPE__ is [[degrees, [r, g, b, a]], ...], or
// empty without go2_elevation or its terrain data.
const SLOPE = __SLOPE__;
const slope = L.tileLayer('/slope/{z}/{x}/{y}.png?__STARTED__',
  { zIndex: 5, maxZoom: 21, maxNativeZoom: 18, attribution: 'Terrain: DOGAMI, USGS, NRCan' });
function setSlope(on) {
  if (on) slope.addTo(map); else slope.remove();
  $('slope').setAttribute('aria-pressed', on);
  $('slope-info').hidden = !on;
  localStorage.setItem('go2-slope', on ? '1' : '');
}
// Buildings over the terrain or satellite map. The streets map has them painted in.
const buildings = L.tileLayer('/buildings/{z}/{x}/{y}.png?__STARTED__',
  { zIndex: 4, minZoom: 14, maxZoom: 21, maxNativeZoom: 19, attribution: OSM });
let showBuildings = localStorage.getItem('go2-buildings') !== '0';
function drawBuildings() {
  const painted = map.hasLayer(streets);
  if (showBuildings && !painted) buildings.setOpacity(map.hasLayer(satellite) ? .55 : 1).addTo(map);
  else buildings.remove();
  $('buildings').disabled = painted || !SLOPE.length;
  $('buildings').title = painted ? 'The streets map always shows them. Choose Terrain or Satellite first.' : '';
  $('buildings').setAttribute('aria-pressed', showBuildings || painted);
}
$('buildings').onclick = () => {
  showBuildings = !showBuildings;
  localStorage.setItem('go2-buildings', showBuildings ? '1' : '0');
  drawBuildings();
};
map.on('layeradd layerremove', e => { if ([streets, satellite, terrain].includes(e.layer)) drawBuildings(); });
drawBuildings();

$('view3d').onclick = () => {
  const c = map.getCenter();
  open(`/3d.html#${c.lat.toFixed(6)},${c.lng.toFixed(6)},${map.getZoom()}`, 'go2-3d');
};
if (!__HAS_3D__) { $('view3d').disabled = true; $('view3d').title = 'Run go2_elevation\'s fetch_map.py, then restart the map page'; }

if (SLOPE.length) {
  slopeLegend($('slope-legend'), SLOPE);
  $('slope').onclick = () => setSlope(!map.hasLayer(slope));
  setSlope(!!localStorage.getItem('go2-slope'));
} else {
  $('slope').disabled = true;
  $('slope').title = 'Build go2_elevation and run its fetch_dem.py, then restart the map page';
}

// ---------------------------------------------------------------- route
// Waypoints are walked in order, then the goal. Points are { lat, lng, done }.
const SPEED = 0.5;                       // m/s, vx_max in nav2_params.yaml
let wps = [], goal = null, tool = null;  // tool: what a click on the map places
let here = null;                         // robot [lat, lon] once localized
let running = false, syncKey = '';
const routeLayer = L.layerGroup().addTo(map);
const plan = L.polyline([], { color: '#8a2be2', weight: 3, opacity: .9, interactive: false }).addTo(map);
let legs = [];

const all = () => goal ? [...wps, goal] : [...wps];
const km = m => m < 1000 ? `${Math.round(m)} m` : `${(m / 1000).toFixed(2)} km`;
function note(text, cls = '') { $('note').textContent = text; $('note').className = cls; }
function save() {
  localStorage.setItem('go2-route', JSON.stringify({ wps, goal, strict: $('strict').checked, task,
    aruco: $('target-aruco').value, object: $('target-object').value, radius: $('radius').value }));
}

// ---------------------------------------------------------------- task at the goal
// gps: stop at it. aruco / object: look around, search the circle, stop next to the target.
let task = 'gps';
const TASK_HELP = {
  gps: 'Stops at the goal.',
  aruco: 'At the goal: looks around, then searches the circle, and stops within 1.5 m of the marker.',
  object: 'At the goal: looks around, then searches the circle, and stops within 1.5 m of the object.',
};
const searchArea = L.circle([0, 0], { radius: 1, color: '#1a7f37', weight: 2, dashArray: '6 6', fillOpacity: .06, interactive: false });
const spiral = L.polyline([], { color: '#1a7f37', weight: 2, opacity: .8, dashArray: '2 6', interactive: false }).addTo(map);
let foundMarker = null;
const radius = () => Math.min(50, Math.max(1, +$('radius').value || 10));
const target = () => task === 'aruco' ? $('target-aruco').value.trim() : task === 'object' ? $('target-object').value : '';
function targetName(t = task, x = target()) {
  return t === 'aruco' ? (x ? `ArUco ${x}` : 'an ArUco marker') : t === 'object' ? (x || 'an object') : '';
}
function setTask(t) {
  task = t;
  for (const k of ['gps', 'aruco', 'object']) $('task-' + k).setAttribute('aria-pressed', k === t);
  $('task-opts').hidden = t === 'gps';
  for (const k of ['aruco', 'object']) $('target-' + k).hidden = $('label-' + k).hidden = k !== t;
  $('task-help').textContent = TASK_HELP[t];
  drawSearch();
}
function drawSearch() {
  if (goal && task !== 'gps') searchArea.setLatLng(goal).setRadius(radius()).addTo(map); else searchArea.remove();
}
function setClasses(names) {
  const sel = $('target-object'), keep = sel.value;
  const have = [...sel.options].map(o => o.value).slice(1);
  if (JSON.stringify(have) === JSON.stringify(names)) return;
  sel.replaceChildren(new Option('any', ''), ...names.map(n => new Option(n, n)));
  sel.value = names.includes(keep) ? keep : '';
}
for (const k of ['gps', 'aruco', 'object']) $('task-' + k).onclick = () => { if (!running) { setTask(k); save(); hint(); } };
for (const id of ['target-aruco', 'target-object', 'radius']) $(id).onchange = () => { drawSearch(); save(); };
$('radius').oninput = drawSearch;

function showFound(f) {
  if (!f) { foundMarker?.remove(); foundMarker = null; return; }
  const text = `${f.label ? (task === 'aruco' ? 'ArUco ' + f.label : f.label) : 'Target'}${f.distance != null ? `, ${f.distance} m from the robot` : ''}`;
  if (!foundMarker) foundMarker = L.marker([f.lat, f.lon], { zIndexOffset: 900, icon: L.divIcon({
    className: '', iconSize: [24, 24], html: '<span class="pin found">★</span>' }) }).addTo(map).bindTooltip('', { direction: 'top' });
  foundMarker.setLatLng([f.lat, f.lon]).setTooltipContent(text);
}

// What the robot's camera sees, with its finds drawn in, while the button is on
let camTimer = null, camUrl = null;
async function camTick() {
  try {
    const r = await fetch('/camera.jpg', { cache: 'no-store' });
    if (r.status === 200) {
      const url = URL.createObjectURL(await r.blob());
      $('cam-img').src = url; $('cam-img').hidden = false; $('cam-note').textContent = '';
      if (camUrl) URL.revokeObjectURL(camUrl);
      camUrl = url;
    } else { $('cam-img').hidden = true; $('cam-note').textContent = 'No picture from the robot (vision_node.py, use_vision:=true).'; }
  } catch (e) { $('cam-note').textContent = 'UI server not reachable'; }
  camTimer = setTimeout(camTick, 500);
}
$('camera').onclick = () => {
  const on = $('cam-box').hidden;
  $('cam-box').hidden = !on;
  $('camera').setAttribute('aria-pressed', on);
  clearTimeout(camTimer);
  if (on) camTick();
};
function setStrict(on) {
  $('strict').checked = on;
  $('strict-help').textContent = on ? 'Follows the lines and stops if it can\'t reach a waypoint.'
                                    : 'Waypoints are suggestions. Only the goal has to be reached.';
}
$('strict').onchange = e => { setStrict(e.target.checked); save(); };

// Points still to walk, starting at the robot
function ahead() { const p = all().filter(p => !p.done); return here ? [{ lat: here[0], lng: here[1] }, ...p] : p; }
function routeLength() { const p = ahead(); return p.slice(1).reduce((d, q, i) => d + map.distance(p[i], q), 0); }

function drawLegs() {
  const p = ahead();
  legs.forEach((l, i) => l.setLatLngs(p[i + 1] ? [p[i], p[i + 1]] : []));
  drawSearch();
  const d = routeLength();
  $('length').textContent = p.length > 1 ? `${km(d)}, about ${Math.max(1, Math.round(d / SPEED / 60))} min` : '';
}

function pin(p, i) {
  const el = document.createElement('span');
  el.className = 'pin' + (p === goal ? ' goal' : '') + (p.done ? ' done' : '');
  el.textContent = p.done ? '✓' : p === goal ? 'G' : i + 1;
  return el;
}

function render() {
  routeLayer.clearLayers();
  // One line per leg; clicking a leg puts a waypoint on it
  const p = ahead();
  legs = p.slice(1).map((q, i) => {
    const line = L.polyline([p[i], q], { color: '#1a66d6', weight: 4, dashArray: '8 8', bubblingMouseEvents: false }).addTo(routeLayer);
    line.on('click', e => { if (!running) { wps.splice(q === goal ? wps.length : wps.indexOf(q), 0, at(e.latlng)); edited(); } });
    return line;
  });
  $('points').replaceChildren(...all().map((p, i) => {
    L.marker(p, { draggable: !running && !p.done, zIndexOffset: 500,
                  icon: L.divIcon({ className: '', html: pin(p, i).outerHTML, iconSize: [24, 24] }) })
      .on('drag', e => { Object.assign(p, at(e.latlng)); drawLegs(); })
      .on('dragend', edited).addTo(routeLayer);
    const li = document.createElement('li'), text = document.createElement('span'), del = document.createElement('button');
    li.className = p.done ? 'done' : '';
    text.textContent = `${p.lat.toFixed(6)}, ${p.lng.toFixed(6)}`;
    del.textContent = '×'; del.title = 'Remove'; del.disabled = running;
    del.onclick = () => { if (p === goal) goal = null; else wps.splice(wps.indexOf(p), 1); edited(); };
    li.append(pin(p, i), text, del);
    return li;
  }));
  drawLegs();
  buttons();
}

function buttons() {
  $('go').disabled = running || !goal || !here;
  $('stop').disabled = !running;
  for (const id of ['clear-route', 'tool-goal', 'tool-wp', 'gps-input', 'strict', 'target-aruco', 'target-object', 'radius',
                    'task-gps', 'task-aruco', 'task-object']) $(id).disabled = running;
  $('gps-form').querySelector('button').disabled = running;
}

const at = ll => { const w = ll.wrap(); return { lat: w.lat, lng: w.lng, done: false }; };
function edited() { save(); render(); hint(); }
function hint() {
  note(tool === 'goal' ? 'Click the map to place the goal.'
     : tool === 'wp' ? 'Click the map to add waypoints in walking order. Drag to move them, click a leg to insert one.'
     : !goal ? 'Enter a GPS point or place the goal on the map.'
     : !here ? 'The route can start once the robot is localized.' : '');
}

function setTool(t) {
  tool = t;
  $('tool-goal').setAttribute('aria-pressed', t === 'goal');
  $('tool-wp').setAttribute('aria-pressed', t === 'wp');
  map.getContainer().classList.toggle('placing', !!t);
  if (t) { setFollow(false); map.doubleClickZoom.disable(); } else map.doubleClickZoom.enable();
  hint();
}
$('tool-goal').onclick = () => setTool(tool === 'goal' ? null : 'goal');
$('tool-wp').onclick = () => setTool(tool === 'wp' ? null : 'wp');
map.on('click', e => {
  if (running || !tool) return;
  if (tool === 'goal') setGoal(at(e.latlng));
  else { wps.push(at(e.latlng)); edited(); }
});
// With the goal in place, the next clicks add the waypoints leading to it
function setGoal(p) { goal = p; edited(); setTool('wp'); }

// "44.5672, -123.2743", "44.5672 N 123.2743 W" or 44°34'02.1"N 123°16'27.6"W → { lat, lng } or null
function parseGps(text) {
  const t = text.toUpperCase().replace(/[−–]/g, '-');
  const n = (t.match(/-?\d+(\.\d+)?/g) || []).map(Number), h = t.match(/[NSEW]/g) || [];
  if (![2, 4, 6].includes(n.length) || ![0, 2].includes(h.length)) return null;
  const k = n.length / 2;
  let c = [n.slice(0, k), n.slice(k)].map((v, i) => {
    const deg = Math.abs(v[0]) + (v[1] || 0) / 60 + (v[2] || 0) / 3600;
    return v[0] < 0 || 'SW'.includes(h[i] || '?') ? -deg : deg;
  });
  if ('EW'.includes(h[0] || '?')) c.reverse();
  return Math.abs(c[0]) <= 90 && Math.abs(c[1]) <= 180 ? { lat: c[0], lng: c[1], done: false } : null;
}
$('gps-form').onsubmit = e => {
  e.preventDefault();
  const p = parseGps($('gps-input').value);
  if (!p) return note('Enter latitude, longitude, for example 44.56726, -123.27433', 'warn');
  // Catches typing errors, such as a longitude without its minus sign
  if (!AREAS.some(a => a.bounds.pad(0.5).contains(p)) && !(here && map.distance(here, p) < 20000))
    return note(`That point is far from ${here ? 'the robot and from ' : ''}${AREAS.map(a => a.name).join(', ')}. Longitudes there are negative (west).`, 'warn');
  setGoal(p);
  if (here) map.fitBounds(L.latLngBounds([here, p]).pad(0.2), { maxZoom: 19 }); else map.setView(p, 17);
};

$('clear-route').onclick = () => { wps = []; goal = null; spiral.setLatLngs([]); showFound(null); setTool(null); edited(); };
$('go').onclick = async () => {
  // Continue an interrupted route from its next point; walk a finished one again
  const again = goal.done, pts = all().filter(p => again || !p.done);
  for (const p of pts) p.done = false;
  wps = pts.slice(0, -1); save(); setTool(null); render();
  const n = wps.length, strict = $('strict').checked;
  if (task === 'aruco' && target() && !/^\d+$/.test(target())) return note('The marker ID is a number, or leave it empty for any marker.', 'warn');
  const search = task === 'gps' ? '' : `, then search ${radius()} m around it for ${targetName()}`;
  if (!confirm(`Send the Go2 ${km(routeLength())} to the goal${n ? ` through ${n} ${strict ? 'strict' : 'suggested'} waypoint${n > 1 ? 's' : ''}` : ''}${search}?`)) return;
  try {
    const r = await (await post('/route', { points: pts.map(p => [p.lat, p.lng]), strict, task, target: target(), radius: radius() })).json();
    if (r.error) note(r.error, 'warn');
  } catch (e) { note('Could not reach the UI server', 'warn'); }
};
$('stop').onclick = async () => {
  try {
    const r = await (await post('/route/stop')).json();
    if (r.error) alert(r.error);
  } catch (e) { alert('Could not reach the UI server. Use the joystick.'); }
};

// While a route runs, the robot's copy is the truth (also after a page reload)
function syncRoute(r) {
  const was = running;
  running = r.state === 'running';
  if (!running && !was) return;
  const key = `${r.id}/${r.idx}/${r.state}/${r.phase}`;
  if (key !== syncKey) {
    syncKey = key;
    const pts = r.points.map(([lat, lng], i) => ({ lat, lng, done: i < r.idx }));
    goal = pts.pop(); wps = pts;
    setStrict(r.strict);
    if (r.task) {
      setTask(r.task);
      if (r.task === 'aruco') $('target-aruco').value = r.target;
      if (r.task === 'object') { if (r.target && ![...$('target-object').options].some(o => o.value === r.target)) $('target-object').append(new Option(r.target, r.target)); $('target-object').value = r.target; }
      if (r.task !== 'gps') $('radius').value = r.radius;
    }
    save(); render();
  }
  spiral.setLatLngs(r.search ?? []);
  showFound(r.found);
  if (running && r.phase && r.phase !== 'route') note(r.msg, '');
  else if (running) {
    const to = r.idx < wps.length ? `waypoint ${r.idx + 1} of ${wps.length}` : 'the goal';
    note(`Walking to ${to}${r.remaining === null ? '' : `, ${km(r.remaining)} left`}.${r.msg ? ' ' + r.msg + '.' : ''}`, r.msg ? 'warn' : '');
  } else if (r.state === 'failed') note(`Route failed. ${r.msg}, then press Go to continue.`, 'warn');
  else note(r.msg + (r.state === 'stopped' ? '. Press Go to continue.' : '.'), r.state === 'done' ? 'ok' : 'warn');
}

let saved = {};
try { saved = JSON.parse(localStorage.getItem('go2-route')) ?? {}; } catch (e) {}
wps = saved.wps ?? []; goal = saved.goal ?? null; setStrict(!!saved.strict);
$('target-aruco').value = saved.aruco ?? ''; $('radius').value = saved.radius ?? 10;
if (saved.object) { $('target-object').append(new Option(saved.object, saved.object)); $('target-object').value = saved.object; }
setTask(['aruco', 'object'].includes(saved.task) ? saved.task : 'gps');
render(); hint();

const GPS_STATUS = { '-1': 'no fix', '0': 'fix', '1': 'SBAS', '2': 'RTK fixed' };
function set(id, text, cls) { const el = document.getElementById(id); el.textContent = text; if (cls !== undefined) el.className = cls; }

async function tick() {
  try {
    const s = await (await fetch('/state', { cache: 'no-store' })).json();
    const g = s.gps || {};
    set('gps', g.status === undefined ? 'no messages' :
        `${GPS_STATUS[g.status] ?? g.status}, ±${(g.std * 100).toFixed(1)} cm${g.used === false ? ' (not used)' : ''}`);
    set('trail', `${s.trail_len} pts`);
    const v = s.vision;
    set('vision', !v ? 'vision not running' : !v.camera ? 'no camera info' :
        `${v.fps} fps${v.objects ? '' : ', markers only'}`, v && v.camera && v.fps > 0 ? '' : 'warn');
    if (v?.classes?.length) setClasses(v.classes);
    if (!s.have_pose) set('status', 'Waiting for map → base_link TF', 'warn');
    else if (!s.aligned) {
      const b = s.baseline != null ? `, ${s.baseline.toFixed(1)} m travelled` : '';
      set('status', `Aligning to GPS: ${s.pairs} fixes${b} (need 3 m)`, 'warn');
      set('fit', '–');
    } else {
      if (s.fresh) set('status', 'Localized', 'ok'); else set('status', 'No position updates from the robot', 'warn');
      set('fit', `${(s.fit_rms * 100).toFixed(0)} cm rms, ${s.fit_used} fixes`);
      trail.setLatLngs(s.trail);
      const ll = [s.lat, s.lon], first = !here;
      here = ll;
      if (first) { if (follow) map.setView(ll, 18); render(); if (!running) hint(); }
      else drawLegs();
      plan.setLatLngs(s.plan);
      if (!robot) robot = L.marker(ll, { icon: robotIcon, zIndexOffset: 1000 }).addTo(map);
      robot.setLatLng(ll);
      const g2 = robot.getElement() && robot.getElement().querySelector('#arrow');
      if (g2) g2.setAttribute('transform', `rotate(${s.heading})`);
      if (follow) map.panTo(ll, { animate: true, duration: 0.25 });
    }
    syncRoute(s.route);
  } catch (e) { set('status', 'UI server not reachable', 'warn'); }
  setTimeout(tick, 300);
}
tick();
</script></body></html>
""".replace('__LAT__', str(MERRYFIELD[0])).replace('__LON__', str(MERRYFIELD[1]))


def parse_route(body):
    """{"points": [[lat, lon], ...], "strict": bool, "task", "target", "radius"}, last point
    is the goal → [(lat, lon)], strict, task, target, radius"""
    data = json.loads(body)
    points = [(float(lat), float(lon)) for lat, lon in data['points']]
    if not 1 <= len(points) <= MAX_ROUTE_POINTS:
        raise ValueError(f'needs 1 to {MAX_ROUTE_POINTS} points')
    if not all(abs(lat) <= 90 and abs(lon) <= 180 for lat, lon in points):   # also NaN
        raise ValueError('coordinates out of range')
    task = data.get('task') or 'gps'
    if task not in ('gps', 'aruco', 'object'):
        raise ValueError(f'unknown task {task}')
    return (points, bool(data.get('strict', False)), task, str(data.get('target') or '')[:40],
            float(data.get('radius') or 0.0))


def make_handler(node: MapUiNode):
    sites = load_sites()
    maps = [BaseMap(s) for s in sites]
    web = os.path.join(get_package_share_directory('go2_nav'), 'web')
    # Only what is in the folder, so a request can't reach other files
    files = {'/' + os.path.relpath(os.path.join(d, f), web): os.path.join(d, f)
             for d, _, names in os.walk(web) for f in names}
    types = {'.html': 'text/html; charset=utf-8', '.js': 'text/javascript', '.css': 'text/css', '.png': 'image/png'}
    # Labels are like "Drumheller, Alberta (...)"
    areas = sorted(({'name': s.meta['label'].split(',')[0], 'bbox': s.meta['bbox']} for s in sites),
                   key=lambda a: a['name']) or [CORVALLIS]
    started = str(int(time.time()))
    page = (PAGE.replace('__SLOPE__;', json.dumps(SLOPE_COLORS if sites else []) + ';')
            .replace('__AREAS__', json.dumps(areas))
            # Else the browser keeps showing tiles, also empty ones, from before a map was downloaded
            .replace('__STARTED__', started)
            .replace('__HAS_3D__', json.dumps(any(m.height is not None for m in maps)))
            # </script> in a place name must not end the script
            .replace('__PLACES__', json.dumps([p for m in maps for p in m.places]).replace('<', '\\u003c')))
    # For the 3D page: the areas it can show
    sites3d = json.dumps({'started': started, 'slopeColors': SLOPE_COLORS, 'areas': [
        {'name': m.meta['label'].split(',')[0], 'bbox': m.meta['bbox'],
         'elevation': m.meta['elevation'], 'resolution': m.meta['resolution'], 'places': m.places}
        for m in maps if m.height is not None]})
    node.get_logger().info('Slope layer: ' + (', '.join(s.name for s in sites) or
                                              'none (needs go2_elevation and its fetch_dem.py)'))
    stored = [s.name for s, m in zip(sites, maps) if m.shade is not None]
    node.get_logger().info('Maps for use without internet: ' + (', '.join(stored) or
                                                                'none (run fetch_map.py)'))

    class Handler(BaseHTTPRequestHandler):
        def _send(self, code, body, ctype, cache='no-store'):
            data = body if isinstance(body, bytes) else body.encode()
            self.send_response(code)
            self.send_header('Content-Type', ctype)
            self.send_header('Content-Length', str(len(data)))
            self.send_header('Cache-Control', cache)
            try:
                self.end_headers()
                self.wfile.write(data)
            except ConnectionError:
                pass    # the browser gave up on it, as it does with tiles on every pan and zoom

        def do_GET(self):
            if self.path in ('/', '/index.html'):
                self._send(200, page, 'text/html; charset=utf-8')
            elif self.path.startswith('/camera.jpg'):
                jpg = node.camera_jpg()
                self._send(200 if jpg else 204, jpg or b'', 'image/jpeg')
            elif self.path == '/state':
                self._send(200, json.dumps(node.state()), 'application/json')
            elif self.path in files:
                with open(files[self.path], 'rb') as f:
                    self._send(200, f.read(), types.get(os.path.splitext(self.path)[1], 'text/plain'),
                               # Only the libraries never change
                               'max-age=86400' if self.path.count('/') > 1 else 'no-store')
            elif self.path == '/sites.json':
                self._send(200, sites3d, 'application/json')
            elif tile := re.fullmatch(r'/(slope|terrain|buildings|satellite|height|blocks)/(\d{1,2})/(\d{1,8})/(\d{1,8})\.\w+',
                                      self.path.split('?')[0]):
                zxy = tuple(map(int, tile.groups()[1:]))
                draw = {'slope': [s.tile for s in sites], 'terrain': [m.terrain for m in maps],
                        'buildings': [m.buildings for m in maps],
                        'satellite': [m.satellite for m in maps] + [m.terrain for m in maps],
                        'height': [m.height_tile for m in maps],
                        'blocks': [m.blocks for m in maps]}[tile[1]]
                body = next(filter(None, (d(*zxy) for d in draw)), None) or b''
                ctype = {'height': 'application/octet-stream', 'blocks': 'application/json'}.get(
                    tile[1], 'image/png' if body[:4] == b'\x89PNG' else 'image/jpeg')
                # 204: nothing there, the layer just stays empty
                self._send(200 if body else 204, body, ctype, 'max-age=3600')
            else:
                self._send(404, 'not found', 'text/plain')

        def _from_our_page(self):
            """Posts can move the robot, so other websites open in the browser must not
            be able to send them. JSON posts from another origin need a CORS preflight,
            which is never answered; the Host check stops DNS rebinding."""
            host = (self.headers.get('Host') or '').rsplit(':', 1)[0]
            return (self.headers.get('Content-Type') == 'application/json'
                    and (self.server.server_address[0] != '127.0.0.1'
                         or host in ('localhost', '127.0.0.1')))

        def do_POST(self):
            body = self.rfile.read(int(self.headers.get('Content-Length') or 0))
            error = None
            if not self._from_our_page():
                self._send(403, 'forbidden', 'text/plain')
                return
            if self.path == '/clear':
                node.clear_trail()
            elif self.path == '/route':
                try:
                    points, strict, task, target, radius = parse_route(body)
                except (ValueError, TypeError, KeyError) as e:
                    self._send(400, json.dumps({'error': f'Bad route: {e}'}), 'application/json')
                    return
                error = node.start_route(points, strict, task, target, radius)
            elif self.path == '/route/stop':
                error = node.stop_route()
            else:
                self._send(404, 'not found', 'text/plain')
                return
            self._send(409 if error else 200, json.dumps({'error': error}), 'application/json')

        def log_message(self, *args):
            pass
    return Handler


def main(args=None):
    rclpy.init(args=args)
    node = MapUiNode()
    host, port = node.get_parameter('host').value, node.get_parameter('port').value
    server = ThreadingHTTPServer((host, port), make_handler(node))
    threading.Thread(target=server.serve_forever, daemon=True).start()
    node.get_logger().info(f'Go2 map UI at http://{"localhost" if host in ("127.0.0.1", "0.0.0.0") else host}:{port}')
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    server.shutdown()
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
