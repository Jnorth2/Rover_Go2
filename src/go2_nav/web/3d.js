// 3D view of the areas prepared by go2_elevation: the surveyed ground as tiles that get finer
// near the camera, buildings from OpenStreetMap, and the robot with its route.
// Scene units are metres: x east, y up, z south, from the middle of the area at its lowest point.
import * as THREE from 'three';
import { MapControls } from './three/addons/controls/MapControls.js';
import { Line2 } from './three/addons/lines/Line2.js';
import { LineGeometry } from './three/addons/lines/LineGeometry.js';
import { LineMaterial } from './three/addons/lines/LineMaterial.js';

const $ = id => document.getElementById(id);
const R = 6378137, WORLD = 2 * Math.PI * R, rad = Math.PI / 180;
const mercX = lon => R * lon * rad, mercY = lat => R * Math.asinh(Math.tan(lat * rad));
const CELLS = 64;                // per side of a tile, HEIGHT_CELLS in base_map.py
const TILE_PX = 380;             // a tile is split when it covers more of the screen than this
const KEEP_TILES = 700;
const BLOCK_Z = 15, BLOCK_RANGE = 3000;     // buildings: tile zoom, metres around the view centre
const stored = (key, otherwise) => localStorage.getItem(key) ?? otherwise;
const pressed = (id, on) => $(id).setAttribute('aria-pressed', on);

const info = await (await fetch('/sites.json')).json();
const query = '?' + info.started;

// ---------------------------------------------------------------- scene
let renderer;
try {
  renderer = new THREE.WebGLRenderer({ antialias: true });
} catch (e) {
  $('status').textContent = 'This browser can\'t show 3D (WebGL is off or not supported).';
  throw e;
}
renderer.setPixelRatio(Math.min(devicePixelRatio, 2));
document.body.prepend(renderer.domElement);
const scene = new THREE.Scene();
scene.background = new THREE.Color('#cfdde8');
scene.add(new THREE.HemisphereLight('#ffffff', '#b0a89c', 2.2));
const sun = new THREE.DirectionalLight('#ffffff', 1.6);
sun.position.set(-1, 1.6, -1);   // from the north-west, like the relief shading
scene.add(sun);
const camera = new THREE.PerspectiveCamera(50, 1, 1, 1e5);
const controls = new MapControls(camera, renderer.domElement);
Object.assign(controls, { enableDamping: true, dampingFactor: .12, maxPolarAngle: 88 * rad,
                          minDistance: 8, maxDistance: 60000 });
const world = new THREE.Group();     // everything that is on the ground; its y scale is the height factor
scene.add(world);

let site = null;                 // the area on show
let dirty = true, frame = 0;
let exag = 1, layer = stored('go2-3d-layer', 'terrain');
let slopeOn = !!localStorage.getItem('go2-slope'), buildingsOn = stored('go2-buildings', '1') !== '0';
let look = 0;                    // counts changes of map or slope, to redraw the tiles

const pxPerRad = () => innerHeight / (2 * Math.tan(camera.fov / 2 * rad));
const toWorld = (lat, lon) => [(mercX(lon) - site.ox) * site.k, -(mercY(lat) - site.oy) * site.k];
const toLatLon = (x, z) => [Math.atan(Math.sinh((site.oy - z / site.k) / R)) / rad, (site.ox + x / site.k) / R / rad];
const inside = (a, lat, lon) => a.bbox[0] <= lon && lon <= a.bbox[2] && a.bbox[1] <= lat && lat <= a.bbox[3];

// ---------------------------------------------------------------- map images
// Esri's images are finer than the stored ones, but need internet
const online = fetch('https://server.arcgisonline.com/ArcGIS/rest/services/World_Imagery/MapServer/tile/0/0/0',
  { cache: 'no-store', signal: AbortSignal.timeout(4000) }).then(r => r.ok, () => false);
online.then(credits);
async function credits() {
  $('credit').textContent = 'Elevation: DOGAMI, USGS, NRCan · © OpenStreetMap contributors' +
    (layer === 'satellite' ? (await online ? ' · Imagery © Esri' : ' · Imagery: USGS') : '');
}

async function bitmap(url) {
  const r = await fetch(url);
  return r.status === 200 ? createImageBitmap(await r.blob()) : null;
}
// Draws a tile, or enlarges part of a coarser one where the images end
async function esri(ctx, z, x, y) {
  for (let up = Math.max(0, z - 19); up <= 8 && up <= z; up++) {
    const im = await bitmap('https://server.arcgisonline.com/ArcGIS/rest/services/World_Imagery/MapServer/tile/' +
                            `${z - up}/${y >> up}/${x >> up}?blankTile=false`);
    if (!im) continue;
    const s = im.width / 2 ** up, m = 2 ** up - 1;
    ctx.drawImage(im, (x & m) * s, (y & m) * s, s, s, 0, 0, 256, 256);
    return true;
  }
  return false;
}
async function paint(n) {
  const canvas = document.createElement('canvas'), at = `${n.z}/${n.x}/${n.y}`;
  canvas.width = canvas.height = 256;
  const ctx = canvas.getContext('2d');
  ctx.fillStyle = '#e1e1e1';
  ctx.fillRect(0, 0, 256, 256);
  const over = slopeOn ? bitmap(`/slope/${at}.png${query}`) : null;
  let done = false;
  if (layer === 'satellite' && await online) done = await esri(ctx, n.z, n.x, n.y).catch(() => false);
  if (!done) {
    const im = await bitmap(`/${layer}/${at}.png${query}`);
    if (im) ctx.drawImage(im, 0, 0);
  }
  const top = await over;
  if (top) ctx.drawImage(top, 0, 0);
  const t = new THREE.CanvasTexture(canvas);
  t.colorSpace = THREE.SRGBColorSpace;
  t.anisotropy = 8;
  return t;
}

// ---------------------------------------------------------------- ground tiles
function tile(z, x, y) {
  const key = `${z}/${x}/${y}`;
  let n = site.tiles.get(key);
  if (!n) {
    const size = WORLD / 2 ** z * site.k;
    n = { key, z, x, y, size, state: 'new', used: 0, look: -1, low: 0, high: site.relief,
          x0: (x * WORLD / 2 ** z - WORLD / 2 - site.ox) * site.k,
          z0: -(WORLD / 2 - y * WORLD / 2 ** z - site.oy) * site.k };
    site.tiles.set(key, n);
  }
  return n;
}
const children = n => [0, 1, 2, 3].map(i => tile(n.z + 1, 2 * n.x + (i & 1), 2 * n.y + (i >> 1)));

function mesh(n) {
  // One more row all around hangs down, to hide gaps next to coarser tiles
  const N = CELLS + 3, pos = new Float32Array(N * N * 3), uv = new Float32Array(N * N * 2), index = [];
  const cell = n.size / CELLS, skirt = n.size * .04;
  for (let j = 0, v = 0; j < N; j++)
    for (let i = 0; i < N; i++, v++) {
      const c = Math.min(Math.max(i - 1, 0), CELLS), r = Math.min(Math.max(j - 1, 0), CELLS);
      const edge = i === 0 || j === 0 || i === N - 1 || j === N - 1, h = n.h[r * (CELLS + 1) + c];
      pos.set([c * cell, (Number.isNaN(h) ? 0 : h) - (edge ? skirt : 0), r * cell], v * 3);
      uv.set([c / CELLS, 1 - r / CELLS], v * 2);
      if (i && j) {
        const known = [[c, r], [Math.max(i - 2, 0), r], [c, Math.max(j - 2, 0)], [Math.max(i - 2, 0), Math.max(j - 2, 0)]]
          .every(([a, b]) => !Number.isNaN(n.h[b * (CELLS + 1) + a]));
        if (known) index.push(v - N - 1, v - 1, v - N, v - N, v - 1, v);
      }
    }
  const g = new THREE.BufferGeometry();
  g.setAttribute('position', new THREE.BufferAttribute(pos, 3));
  g.setAttribute('uv', new THREE.BufferAttribute(uv, 2));
  g.setIndex(index);
  const m = new THREE.Mesh(g, new THREE.MeshBasicMaterial({ side: THREE.DoubleSide }));
  m.position.set(n.x0, 0, n.z0);
  m.visible = false;
  return m;
}

async function load(n, s) {
  const want = look;
  if (n.state !== 'ready') {
    n.state = 'loading';
    const r = await fetch(`/height/${n.key}.bin${query}`);
    if (r.status === 204) { n.state = 'empty'; return; }
    if (!r.ok) throw new Error(r.status);
    const h = new Float32Array(await r.arrayBuffer());
    n.low = Infinity; n.high = -Infinity;
    for (let i = 0; i < h.length; i++) {
      h[i] -= s.low;
      if (h[i] < n.low) n.low = h[i];
      if (h[i] > n.high) n.high = h[i];
    }
    n.h = h;
  }
  const texture = await paint(n);
  if (s !== site) { texture.dispose(); return; }      // another area was chosen meanwhile
  if (!n.mesh) world.add(n.mesh = mesh(n));
  n.mesh.material.map?.dispose();
  n.mesh.material.map = texture;
  n.mesh.material.needsUpdate = true;
  n.look = want;
  n.state = 'ready';
  s.grown = true;
}
function drop(n) {
  if (n.mesh) { world.remove(n.mesh); n.mesh.material.map?.dispose(); n.mesh.material.dispose(); n.mesh.geometry.dispose(); }
  site.tiles.delete(n.key);
}

const box = new THREE.Box3(), frustum = new THREE.Frustum(), matrix = new THREE.Matrix4();
function bounds(n) {
  box.min.set(n.x0, n.low * exag - 1, n.z0);
  box.max.set(n.x0 + n.size, n.high * exag + 1, n.z0 + n.size);
  return box;
}
const busy = new Set();
function pump(want, limit, start) {
  for (const n of want) {
    if (busy.size >= limit) return;
    if (busy.has(n) || n.retry > performance.now()) continue;
    busy.add(n);
    start(n).catch(() => { if (n.state !== 'ready') n.state = 'new'; n.retry = performance.now() + 2000; })
      .finally(() => { busy.delete(n); dirty = true; });
  }
}

function updateGround() {
  matrix.multiplyMatrices(camera.projectionMatrix, camera.matrixWorldInverse);
  frustum.setFromProjectionMatrix(matrix);
  const want = [], show = new Set(), near = pxPerRad() / TILE_PX;
  const ask = n => {
    n.used = frame;
    if (n.state === 'empty' || (n.state === 'ready' && n.look === look)) return;
    const b = bounds(n);
    want.push([frustum.intersectsBox(b) ? 0 : 1, n.z, b.distanceToPoint(camera.position), n]);
  };
  const visit = n => {
    ask(n);
    if (n.state !== 'ready') return;
    if (n.z < site.maxZ && bounds(n).distanceToPoint(camera.position) < near * n.size) {
      const c = children(n);
      c.forEach(ask);
      if (c.every(k => k.state === 'ready' || k.state === 'empty')) { c.forEach(visit); return; }
    }
    show.add(n);
  };
  site.roots.forEach(visit);
  for (const n of site.tiles.values()) if (n.mesh) n.mesh.visible = show.has(n);
  if (site.tiles.size > KEEP_TILES)
    for (const n of [...site.tiles.values()].filter(n => n.used < frame && !busy.has(n)).sort((a, b) => a.used - b.used)
      .slice(0, site.tiles.size - KEEP_TILES)) drop(n);
  want.sort((a, b) => a[0] - b[0] || a[1] - b[1] || a[2] - b[2]);
  const s = site;
  pump(want.map(w => w[3]), 6, n => load(n, s));
  return want.length;
}

// Ground height in metres above the area's lowest point, from the finest tile that is loaded
function ground(x, z) {
  let n = site.roots.find(t => x >= t.x0 && x < t.x0 + t.size && z >= t.z0 && z < t.z0 + t.size);
  if (!n?.h) return NaN;
  for (;;) {
    const q = `${n.z + 1}/${2 * n.x + (x >= n.x0 + n.size / 2)}/${2 * n.y + (z >= n.z0 + n.size / 2)}`;
    const c = site.tiles.get(q);
    if (!c?.h) break;
    n = c;
  }
  const u = Math.min((x - n.x0) / n.size * CELLS, CELLS - 1e-6), v = Math.min((z - n.z0) / n.size * CELLS, CELLS - 1e-6);
  const i = Math.max(0, Math.floor(u)), j = Math.max(0, Math.floor(v)), a = u - i, b = v - j, o = j * (CELLS + 1) + i;
  return (n.h[o] * (1 - a) + n.h[o + 1] * a) * (1 - b) + (n.h[o + CELLS + 1] * (1 - a) + n.h[o + CELLS + 2] * a) * b;
}

// ---------------------------------------------------------------- buildings
const blockMaterial = new THREE.MeshLambertMaterial({ vertexColors: true, side: THREE.DoubleSide });
const edgeMaterial = new THREE.LineBasicMaterial({ color: '#5f5147' });
const MEASURED = new THREE.Color('#cdbfb2'), UNKNOWN = new THREE.Color('#9fb4cc');

async function loadBlocks(b, s) {
  b.state = 'loading';
  const r = await fetch(`/blocks/${b.key}.json${query}`);
  if (!r.ok) throw new Error(r.status);
  const list = r.status === 204 ? [] : await r.json();
  if (s !== site) return;
  const pos = [], color = [], edge = [];
  for (const [bottom, top, measured, rings] of list) {
    const y0 = bottom - s.low, y1 = top - s.low, start = pos.length;
    const loops = rings.map(flat => {
      const p = [];
      for (let k = 0; k < flat.length; k += 2) p.push(new THREE.Vector2(flat[k] * s.k, -flat[k + 1] * s.k));
      if (p.length > 1 && p[0].distanceToSquared(p.at(-1)) < .01) p.pop();
      return p;
    }).filter(p => p.length > 2);
    if (!loops.length) continue;
    for (const p of loops)
      p.forEach((a, i) => {
        const c = p[(i + 1) % p.length];
        pos.push(a.x, y0, a.y, a.x, y1, a.y, c.x, y0, c.y, c.x, y0, c.y, a.x, y1, a.y, c.x, y1, c.y);
        edge.push(a.x, y1, a.y, c.x, y1, c.y, a.x, y0, a.y, a.x, y1, a.y);
      });
    const flat = loops.flat();
    for (const f of THREE.ShapeUtils.triangulateShape(loops[0], loops.slice(1)))
      for (const i of [f[0], f[2], f[1]]) pos.push(flat[i].x, y1, flat[i].y);
    const c = measured ? MEASURED : UNKNOWN;
    for (let i = start; i < pos.length; i += 3) color.push(c.r, c.g, c.b);
  }
  b.state = 'ready';
  if (!pos.length) return;
  const g = new THREE.BufferGeometry(), e = new THREE.BufferGeometry();
  g.setAttribute('position', new THREE.Float32BufferAttribute(pos, 3));
  g.setAttribute('color', new THREE.Float32BufferAttribute(color, 3));
  g.computeVertexNormals();
  e.setAttribute('position', new THREE.Float32BufferAttribute(edge, 3));
  b.mesh = new THREE.Mesh(g, blockMaterial);
  b.edges = new THREE.LineSegments(e, edgeMaterial);
  b.mesh.add(b.edges);
  b.mesh.position.set(b.x0, 0, b.z0);
  world.add(b.mesh);
}
function dropBlocks(b) {
  if (b.mesh) { world.remove(b.mesh); b.mesh.geometry.dispose(); b.edges.geometry.dispose(); }
  site.blocks.delete(b.key);
}
function updateBuildings() {
  const size = WORLD / 2 ** BLOCK_Z * site.k, t = controls.target, want = [];
  const far = camera.position.distanceTo(t);
  const on = buildingsOn && far < 12000;
  if (on) {
    const col = x => Math.floor((x / site.k + site.ox + WORLD / 2) / WORLD * 2 ** BLOCK_Z);
    const row = z => Math.floor((WORLD / 2 - site.oy + z / site.k) / WORLD * 2 ** BLOCK_Z);
    for (let x = col(t.x - BLOCK_RANGE); x <= col(t.x + BLOCK_RANGE); x++)
      for (let y = row(t.z - BLOCK_RANGE); y <= row(t.z + BLOCK_RANGE); y++) {
        const key = `${BLOCK_Z}/${x}/${y}`;
        let b = site.blocks.get(key);
        if (!b) site.blocks.set(key, b = { key, state: 'new',
          x0: (x * WORLD / 2 ** BLOCK_Z - WORLD / 2 - site.ox) * site.k,
          z0: -(WORLD / 2 - y * WORLD / 2 ** BLOCK_Z - site.oy) * site.k });
        b.used = frame;
        if (b.state === 'new') want.push([Math.hypot(b.x0 + size / 2 - t.x, b.z0 + size / 2 - t.z), b]);
      }
  }
  for (const b of [...site.blocks.values()]) {
    if (b.mesh) { b.mesh.visible = on && b.used === frame; b.edges.visible = far < 2500; }
    if (site.blocks.size > 150 && b.used < frame && !busy.has(b)) dropBlocks(b);
  }
  want.sort((a, b) => a[0] - b[0]);
  const s = site;
  pump(want.map(w => w[1]), 8, b => loadBlocks(b, s));    // two more than the ground, so it can't hold them up
  return want.length;
}

// ---------------------------------------------------------------- labels, robot and route
function label(text, style) {
  const c = document.createElement('canvas'), ctx = c.getContext('2d'), S = 2, font = `600 ${12 * S}px system-ui, sans-serif`;
  ctx.font = font;
  const h = 24 * S, w = style ? h : Math.ceil(ctx.measureText(text).width) + 10 * S;
  c.width = w; c.height = h;
  Object.assign(ctx, { font, textAlign: 'center', textBaseline: 'middle', lineJoin: 'round' });
  if (style) {
    ctx.beginPath();
    if (style === 'goal') ctx.roundRect(2 * S, 2 * S, w - 4 * S, h - 4 * S, 4 * S); else ctx.arc(w / 2, h / 2, w / 2 - 2 * S, 0, 7);
    ctx.fillStyle = style === 'goal' ? '#1a7f37' : '#1a66d6';
    ctx.fill();
    Object.assign(ctx, { strokeStyle: '#fff', lineWidth: 2 * S, fillStyle: '#fff' });
    ctx.stroke();
  } else {
    Object.assign(ctx, { strokeStyle: '#fff', lineWidth: 4 * S, fillStyle: '#222' });
    ctx.strokeText(text, w / 2, h / 2);
  }
  ctx.fillText(text, w / 2, h / 2);
  const map = new THREE.CanvasTexture(c);
  map.colorSpace = THREE.SRGBColorSpace;
  const s = new THREE.Sprite(new THREE.SpriteMaterial({ map, sizeAttenuation: false, depthTest: false, transparent: true }));
  s.userData = { w: w / S, h: h / S };
  s.center.set(.5, style ? .5 : 0);
  s.renderOrder = style ? 5 : 4;
  return s;
}
function place(object, x, z, up = 0) {       // false while the ground there isn't loaded
  const g = ground(x, z);
  object.visible = !Number.isNaN(g);
  if (object.visible) object.position.set(x, g * exag + up, z);
  return object.visible;
}
const marks = new THREE.Group();             // not in world: the height factor must not stretch them
scene.add(marks);
let pins = [], names = [];
function clearSprites(list) {
  for (const s of list) { marks.remove(s); s.material.map.dispose(); s.material.dispose(); }
  list.length = 0;
}

const robot = new THREE.Group();
{
  const s = new THREE.Shape([[0, 1], [.7, -.8], [0, -.4], [-.7, -.8]].map(p => new THREE.Vector2(...p)));
  for (const [scale, color, order] of [[1.45, '#ffffff', 6], [1, '#d73f09', 7]]) {
    const m = new THREE.Mesh(new THREE.ShapeGeometry(s), new THREE.MeshBasicMaterial({ color, side: THREE.DoubleSide, depthTest: false, transparent: true }));
    m.scale.setScalar(scale);
    m.rotation.x = -Math.PI / 2;
    m.renderOrder = order;
    robot.add(m);
  }
  robot.visible = false;
  scene.add(robot);
}
let here = null;                             // { lat, lon, heading }

function line(color, width, dashed = false) {
  const m = new LineMaterial({ color, linewidth: width, dashed, transparent: true, opacity: .95, depthTest: false });
  const l = new Line2(new LineGeometry(), m);
  Object.assign(l, { visible: false, frustumCulled: false, renderOrder: 3, points: [] });
  scene.add(l);
  return l;
}
const trail = line('#d73f09', 4), plan = line('#8a2be2', 3), route = line('#1a66d6', 4);
// Lay a line of [lat, lon] on the ground
function drape(l, points = l.points) {
  l.points = points;
  const out = [];
  const p = points.map(([lat, lon]) => toWorld(lat, lon));
  let length = 0;
  for (let i = 1; i < p.length; i++) length += Math.hypot(p[i][0] - p[i - 1][0], p[i][1] - p[i - 1][1]);
  const step = Math.max(2, length / 1500);
  for (let i = 1; i < p.length; i++) {
    const [ax, az] = p[i - 1], [bx, bz] = p[i], n = Math.max(1, Math.ceil(Math.hypot(bx - ax, bz - az) / step));
    for (let k = i === 1 ? 0 : 1; k <= n; k++) {
      const x = ax + (bx - ax) * k / n, z = az + (bz - az) * k / n, g = ground(x, z);
      if (!Number.isNaN(g)) out.push(x, g * exag + .3, z);
    }
  }
  l.visible = out.length >= 6;
  if (l.visible) {
    l.geometry.dispose();
    l.geometry = new LineGeometry();
    l.geometry.setPositions(out);
  }
}

// The 2D page's route while planning, the robot's own copy while it walks
let shownRoute = '';
function showRoute(r) {
  let pts = [];
  if (r?.state === 'running') pts = r.points.map(([lat, lon], i) => ({ lat, lon, done: i < r.idx }));
  else try {
    const saved = JSON.parse(localStorage.getItem('go2-route')) ?? {};
    pts = [...(saved.wps ?? []), ...(saved.goal ? [saved.goal] : [])].map(p => ({ lat: p.lat, lon: p.lng, done: p.done, wp: p !== saved.goal }));
  } catch (e) {}
  if (r?.state === 'running') pts.forEach((p, i) => { p.wp = i < pts.length - 1; });
  const ahead = pts.filter(p => !p.done), key = JSON.stringify(pts) + site.name;
  if (key !== shownRoute) {
    shownRoute = key;
    clearSprites(pins);
    pts.forEach((p, i) => {
      if (p.done) return;
      const s = label(p.wp ? String(i + 1) : 'G', p.wp ? 'wp' : 'goal');
      s.userData.at = [p.lat, p.lon];
      pins.push(s); marks.add(s);
    });
  }
  const from = here && inside(site, here.lat, here.lon) ? [[here.lat, here.lon]] : [];
  const points = [...from, ...ahead.map(p => [p.lat, p.lon])];
  if (JSON.stringify(points) !== JSON.stringify(route.points)) drape(route, points);
}

function updateMarks() {
  const k = 1 / pxPerRad();
  for (const s of [...names, ...pins]) {
    const [x, z] = toWorld(...s.userData.at);
    place(s, x, z, 1);
    s.scale.set(s.userData.w * k, s.userData.h * k, 1);
    if (s.userData.near) s.visible &&= camera.position.distanceTo(s.position) < s.userData.near;
  }
  robot.visible = !!here && inside(site, here.lat, here.lon) && place(robot, ...toWorld(here.lat, here.lon), .5);
  if (robot.visible) {
    robot.rotation.y = -here.heading * rad;
    // Real size (0.7 m long) when close, else 14 px
    robot.scale.setScalar(Math.max(.4, 14 * k * camera.position.distanceTo(robot.position)));
  }
}

async function tick() {
  try {
    const s = await (await fetch('/state', { cache: 'no-store' })).json();
    const text = !s.have_pose ? 'Waiting for the robot\'s position' : !s.aligned ? 'Aligning to GPS'
      : s.fresh ? 'Localized' : 'No position updates from the robot';
    $('status').textContent = text + (s.route.state === 'running' ? ', walking a route' : '');
    $('status').className = s.aligned && s.fresh ? 'ok' : 'warn';
    here = s.aligned ? { lat: s.lat, lon: s.lon, heading: s.heading } : null;
    $('robot').disabled = !here || !info.areas.some(a => inside(a, here.lat, here.lon));
    if (site) {
      showRoute(s.route);
      if (s.trail?.length !== trail.points.length || here) drape(trail, s.trail ?? []);
      drape(plan, s.plan ?? []);
      dirty = true;
    }
  } catch (e) { $('status').textContent = 'UI server not reachable'; $('status').className = 'warn'; }
  setTimeout(tick, 500);
}

// ---------------------------------------------------------------- view
function openArea(a, lat, lon, zoom) {
  if (!site || site.name !== a.name) {
    if (site) { for (const n of [...site.tiles.values()]) drop(n); for (const b of [...site.blocks.values()]) dropBlocks(b); }
    const [w, s, e, n] = a.bbox, k = Math.cos((s + n) / 2 * rad);
    site = { name: a.name, bbox: a.bbox, k, ox: (mercX(w) + mercX(e)) / 2, oy: (mercY(s) + mercY(n)) / 2,
             low: a.elevation[0], relief: a.elevation[1] - a.elevation[0], tiles: new Map(), blocks: new Map(), grown: true,
             maxZ: Math.ceil(Math.log2(WORLD * k / CELLS / a.resolution)) };
    const z = Math.floor(Math.log2(WORLD / Math.max(mercX(e) - mercX(w), mercY(n) - mercY(s))));
    const col = m => Math.floor((m / WORLD + .5) * 2 ** z), row = m => Math.floor((.5 - m / WORLD) * 2 ** z);
    site.roots = [];
    for (let x = col(mercX(w)); x <= col(mercX(e)); x++)
      for (let y = row(mercY(n)); y <= row(mercY(s)); y++) site.roots.push(tile(z, x, y));
    clearSprites(names);
    for (const p of a.places) {
      const l = label(p.name);
      // Peaks and hamlets only clutter the map from far away
      l.userData.at = [p.lat, p.lon];
      l.userData.near = ['city', 'town'].includes(p.kind) ? 1e6 : 9000;
      names.push(l); marks.add(l);
    }
    for (const l of [trail, plan, route]) drape(l, []);
    shownRoute = '';
    for (const b of $('areas').children) b.setAttribute('aria-pressed', b.textContent === a.name);
    localStorage.setItem('go2-area', a.name);
  }
  const [w, s, e, n] = a.bbox;
  if (lat === undefined) { lat = (s + n) / 2; lon = (w + e) / 2; }
  const [x, z] = toWorld(lat, lon);
  // As far away as a 2D map of that zoom, or with the whole area in view
  const far = zoom === undefined ? Math.max(mercX(e) - mercX(w), mercY(n) - mercY(s)) * site.k * 1.1
                                 : WORLD * site.k / 256 / 2 ** zoom * pxPerRad();
  controls.target.set(x, 0, z);
  camera.position.set(x, far * Math.sin(50 * rad), z + far * Math.cos(50 * rad));
  settled = false;
  dirty = true;
}

// Keep the point the view turns around on the ground, and the camera above it
let settled = false;
function stayOnGround() {
  const t = controls.target, g = ground(t.x, t.z);
  if (!Number.isNaN(g)) {
    let d = g * exag - t.y;
    if (settled && Math.abs(d) > .05) d *= .25;
    settled = true;
    if (Math.abs(d) > .01) { t.y += d; camera.position.y += d; dirty = true; }
  }
  const under = ground(camera.position.x, camera.position.z) * exag + 2;
  if (camera.position.y < under) { camera.position.y = under; dirty = true; }
  const far = camera.position.distanceTo(t);
  camera.near = Math.max(.3, Math.min(far, camera.position.y - (Number.isNaN(under) ? 0 : under) + 2) / 20);
  camera.far = far + 80000;
  camera.updateProjectionMatrix();
}

function resize() {
  renderer.setSize(innerWidth, innerHeight);
  camera.aspect = innerWidth / innerHeight;
  camera.updateProjectionMatrix();
  dirty = true;
}
addEventListener('resize', resize);

// Position and height under the mouse
const ray = new THREE.Raycaster(), mouse = new THREE.Vector2();
renderer.domElement.addEventListener('pointermove', e => {
  if (e.buttons || !site) return;
  mouse.set(e.clientX / innerWidth * 2 - 1, 1 - e.clientY / innerHeight * 2);
  ray.setFromCamera(mouse, camera);
  const { origin: o, direction: d } = ray.ray;
  let t = 0, text = '';
  for (let i = 0; i < 400 && t < 1e5; i++) {
    const x = o.x + d.x * t, z = o.z + d.z * t, g = ground(x, z), gap = o.y + d.y * t - g * exag;
    if (gap < .2) {
      const [lat, lon] = toLatLon(x, z);
      text = `${lat.toFixed(6)}, ${lon.toFixed(6)} · ${(g + site.low).toFixed(1)} m · `;
      break;
    }
    // Outside the area there is no ground to go by
    t += Number.isNaN(gap) ? Math.max(5, t * .02) : Math.max(.1, gap * .4);
  }
  $('at').textContent = text;
});

// ---------------------------------------------------------------- panel
function buttons() {
  for (const l of ['terrain', 'satellite']) pressed(l, layer === l);
  pressed('slope', slopeOn); pressed('buildings', buildingsOn);
  $('slope-key').hidden = !slopeOn; $('building-key').hidden = !buildingsOn;
  for (const b of document.querySelectorAll('[data-exag]')) b.setAttribute('aria-pressed', +b.dataset.exag === exag);
  credits();
  dirty = true;
}
for (const l of ['terrain', 'satellite']) $(l).onclick = () => { layer = l; localStorage.setItem('go2-3d-layer', l); look++; buttons(); };
$('slope').onclick = () => { slopeOn = !slopeOn; localStorage.setItem('go2-slope', slopeOn ? '1' : ''); look++; buttons(); };
$('buildings').onclick = () => { buildingsOn = !buildingsOn; localStorage.setItem('go2-buildings', buildingsOn ? '1' : '0'); buttons(); };
for (const b of document.querySelectorAll('[data-exag]'))
  b.onclick = () => {
    exag = +b.dataset.exag;
    world.scale.y = exag;
    settled = false;
    for (const l of [trail, plan, route]) drape(l);
    buttons();
  };
$('robot').onclick = () => openArea(info.areas.find(a => inside(a, here.lat, here.lon)), here.lat, here.lon, 19);
$('north').onclick = () => {
  const t = controls.target, flat = Math.hypot(camera.position.x - t.x, camera.position.z - t.z);
  camera.position.set(t.x, camera.position.y, t.z + Math.max(flat, .01));
  dirty = true;
};
$('slope-key').replaceChildren(...info.slopeColors.filter(([deg, c]) => c[3] && deg < 90).map(([deg, c], i, all) => {
  const el = document.createElement('span'), swatch = document.createElement('i');
  swatch.style.background = `rgb(${c.slice(0, 3)})`;
  el.append(swatch, `${deg}°${i === all.length - 1 ? '+' : ''}`);
  return el;
}));
for (const a of info.areas) {
  const b = document.createElement('button');
  b.textContent = a.name;
  b.onclick = () => openArea(a);
  $('areas').append(b);
}

function loop() {
  requestAnimationFrame(loop);
  if (controls.update()) dirty = true;
  if (!dirty || document.hidden) return;
  dirty = false;
  frame++;
  stayOnGround();
  camera.updateMatrixWorld();
  const waiting = updateGround() + updateBuildings();
  if (site.grown && !busy.size) { site.grown = false; for (const l of [trail, plan, route]) drape(l); }
  updateMarks();
  $('needle').setAttribute('transform', `rotate(${controls.getAzimuthalAngle() / rad})`);
  renderer.render(scene, camera);
  window.go2 = { waiting, busy: busy.size, tiles: site.tiles.size, calls: renderer.info.render.calls, triangles: renderer.info.render.triangles };
  if (waiting && !busy.size) setTimeout(() => { dirty = true; }, 500);      // something failed; try again
}

if (!info.areas.length) {
  $('status').textContent = 'No 3D data. Run go2_elevation\'s fetch_dem.py and fetch_map.py, then restart the map page.';
} else {
  resize();
  const at = location.hash.slice(1).split(',').map(Number);
  const given = at.length === 3 && at.every(Number.isFinite) && info.areas.find(a => inside(a, at[0], at[1]));
  if (given) openArea(given, ...at);
  else openArea(info.areas.find(a => a.name === localStorage.getItem('go2-area')) ?? info.areas[0]);
  addEventListener('hashchange', () => location.reload());     // the 2D page sent another place
  buttons();
  loop();
  tick();
}
