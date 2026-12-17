// Live twin map: 3D Tiles of the site + the robot (sim replay) + mission goals.
//
// Rendering rules (see the "Rendering the 3D map" plan):
//  * only the tiles the view needs are downloaded, at the detail it needs (3D Tiles LOD)
//  * a frame is drawn only when something changed (camera, tiles, robot)
//  * resolution drops automatically if the device cannot keep up
import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { TilesRenderer } from '3d-tiles-renderer';

const $ = (id) => document.getElementById(id);
const params = new URLSearchParams(location.search);

// ---------------------------------------------------------------- scene
const viewport = $('viewport');
const renderer = new THREE.WebGLRenderer({ antialias: true, powerPreference: 'high-performance' });
renderer.setPixelRatio(Math.min(devicePixelRatio, 2));
renderer.setClearColor(0x15191c);
viewport.appendChild(renderer.domElement);

const scene = new THREE.Scene();
// world (three.js, y up) <- levelRoot (z up, floors horizontal) <- mapRoot (the robot's SLAM map frame)
// The map frame starts at the sensor's tilt; meta.T_level (from the tiler) levels it for display.
// Tiles, robot, trail and goals live in the map frame, so they stay consistent with the robot.
const levelRoot = new THREE.Group();
levelRoot.rotation.x = -Math.PI / 2;
scene.add(levelRoot);
const mapRoot = new THREE.Group();
mapRoot.matrixAutoUpdate = false;
levelRoot.add(mapRoot);
scene.updateMatrixWorld(true);

const camera = new THREE.PerspectiveCamera(55, 1, 0.05, 400);
const controls = new OrbitControls(camera, renderer.domElement);
controls.enableDamping = true;
controls.dampingFactor = 0.12;
controls.screenSpacePanning = true;
controls.maxPolarAngle = Math.PI * 0.495;

// Surroundings: a daylight sky, open ground beyond the scanned area and a light distance haze, so
// the site reads like a place rather than a model in a void. ?sky=0 gives the plain dark grid.
const skyOn = params.get('sky') !== '0';
const grid = new THREE.GridHelper(80, 80, 0x2a3034, 0x1f2427);
let sky = null, ground = null;
if (skyOn) {
  const horizon = new THREE.Color(0xd9e2ea);
  sky = new THREE.Mesh(new THREE.SphereGeometry(350, 32, 16), new THREE.ShaderMaterial({
    side: THREE.BackSide, depthWrite: false, fog: false,
    uniforms: { top: { value: new THREE.Color(0x5b8fcf) }, horizon: { value: horizon }, below: { value: new THREE.Color(0xa59c8c) } },
    vertexShader: 'varying vec3 vDir; void main() { vDir = normalize(position); gl_Position = projectionMatrix * modelViewMatrix * vec4(position, 1.0); }',
    fragmentShader: `uniform vec3 top; uniform vec3 horizon; uniform vec3 below; varying vec3 vDir;
      void main() { float h = vDir.y; vec3 c = h > 0.0 ? mix(horizon, top, pow(min(h * 1.6, 1.0), 0.7)) : mix(horizon, below, min(-h * 6.0, 1.0));
        gl_FragColor = vec4(c, 1.0); }`,
  }));
  sky.renderOrder = -1;
  scene.add(sky);
  ground = new THREE.Mesh(new THREE.CircleGeometry(340, 64), new THREE.MeshBasicMaterial({ color: 0x8f8574 }));
  ground.rotation.x = -Math.PI / 2;
  scene.add(ground);
  scene.fog = new THREE.Fog(horizon, 90, 330);
  renderer.setClearColor(horizon);
} else {
  scene.add(grid);
}

// ---------------------------------------------------------------- tiles
let dirty = true;
const markDirty = () => { dirty = true; };
// The site's tileset is re-composed by the server whenever a tile switches to its updated version
// (live revisit). A new renderer loads it in the background and replaces the shown one once it has
// drawn its first view, so nothing blinks; tiles that did not change come from the browser cache.
function makeTiles(version) {
  const t = new TilesRenderer(`${params.get('tileset') || '/tiles/tileset.json'}?v=${version}`);
  t.errorTarget = Number(params.get('error') || 4); // pixels of geometric error allowed on screen
  t.lruCache.maxBytesSize = Number(params.get('cacheMB') || 600) * 1e6;
  t.setCamera(camera);
  if (renderer.domElement.width) t.setResolutionFromRenderer(camera, renderer);
  ['load-model', 'tiles-load-end', 'needs-update', 'tile-visibility-change', 'load-tileset'].forEach((e) =>
    t.addEventListener(e, markDirty));
  mapRoot.add(t.group);
  return t;
}
let tiles = makeTiles(0), pendingTiles = null, tilesVersion = 0;
tiles.addEventListener('load-tileset', () => { $('loading').style.display = 'none'; });
function reloadTiles(version) {
  if (version <= tilesVersion) return;
  tilesVersion = version;
  if (pendingTiles) { mapRoot.remove(pendingTiles.group); pendingTiles.dispose(); }
  const t = makeTiles(version);
  t.group.visible = false;
  pendingTiles = t;
  t.addEventListener('tiles-load-end', () => {
    if (pendingTiles !== t || t.visibleTiles.size === 0) return;
    mapRoot.remove(tiles.group); tiles.dispose();
    tiles = t; pendingTiles = null; t.group.visible = true; window.dt.tiles = t; markDirty();
  });
}
controls.addEventListener('change', markDirty);

// map frame point -> three.js world
const mapToWorld = (p) => mapRoot.localToWorld(new THREE.Vector3(...p));

let meta = null;
fetch('/tiles/meta.json').then((r) => r.json()).then((m) => {
  meta = m;
  if (m.T_level) { mapRoot.matrix.set(...m.T_level.flat()); scene.updateMatrixWorld(true); }
  const [lo, hi] = m.bounds;
  const floor = m.floor_z ?? lo[2];
  const c = mapToWorld(lo.map((v, i) => (v + hi[i]) / 2));
  const size = Math.hypot(hi[0] - lo[0], hi[1] - lo[1]);
  controls.target.set(c.x, floor, c.z);
  camera.position.set(c.x - size * 0.55, floor + size * 0.6, c.z + size * 0.55);
  grid.position.y = floor - 0.02;
  if (ground) ground.position.set(c.x, floor - 0.22, c.z); // just under the scanned outside ground
  controls.update();
  markDirty();
});

// ---------------------------------------------------------------- robot
const robot = new THREE.Group(); // pose of the lidar in the map frame
mapRoot.add(robot);
const accent = 0xf2a33a;
// marker: drawn through walls and kept at a readable size on screen, so the robot is always findable
const marker = new THREE.Group();
robot.add(marker);
{
  const onTop = (m) => { m.depthTest = false; m.transparent = true; return m; };
  const puck = new THREE.Mesh(new THREE.CylinderGeometry(0.09, 0.09, 0.07, 24), onTop(new THREE.MeshBasicMaterial({ color: accent })));
  puck.rotation.x = Math.PI / 2; // cylinder axis y -> lidar z
  marker.add(puck);
  const arrow = new THREE.ArrowHelper(new THREE.Vector3(1, 0, 0), new THREE.Vector3(), 0.6, accent, 0.2, 0.14);
  arrow.line.material = onTop(arrow.line.material); arrow.cone.material = onTop(arrow.cone.material);
  marker.add(arrow);
  marker.traverse((o) => { o.renderOrder = 10; });
}
// stalk from the sensor down to the floor, so the robot reads from far away (map frame, not rotated with the robot)
const stalk = new THREE.Mesh(new THREE.CylinderGeometry(0.012, 0.012, 1, 8), new THREE.MeshBasicMaterial({ color: accent }));
scene.add(stalk); // world frame: vertical is y
let trailLine = null;
const trail = (() => {
  const n = 4000, pos = new Float32Array(n * 3);
  const g = new THREE.BufferGeometry();
  g.setAttribute('position', new THREE.BufferAttribute(pos, 3));
  g.setDrawRange(0, 0);
  const line = new THREE.Line(g, new THREE.LineBasicMaterial({ color: accent, transparent: true, opacity: 0.55 }));
  line.frustumCulled = false;
  mapRoot.add(line);
  trailLine = line;
  let count = 0, last = null;
  return {
    push(p) {
      if (last && Math.hypot(p[0] - last[0], p[1] - last[1], p[2] - last[2]) < 0.1) return;
      if (count >= n) { pos.copyWithin(0, 3); count = n - 1; }
      pos.set(p, count * 3); count++; last = p.slice();
      g.setDrawRange(0, count); g.attributes.position.needsUpdate = true;
    },
    clear() { count = 0; last = null; g.setDrawRange(0, 0); },
  };
})();

// rig, filled in by the server's hello
const rig = { T_lidar_cam: new THREE.Matrix4(), fovY: 68.7, aspect: 16 / 9, frames: 0, hz: 10 };
const OPTICAL_TO_THREE = new THREE.Matrix4().makeScale(1, -1, -1); // optical: z fwd, y down -> three: -z fwd, y up
let frustum = null;
function buildFrustum() {
  if (frustum) robot.remove(frustum);
  const d = 0.5, h = Math.tan(THREE.MathUtils.degToRad(rig.fovY) / 2) * d, w = h * rig.aspect;
  const c = [[-w, -h, d], [w, -h, d], [w, h, d], [-w, h, d]]; // optical frame
  const pts = [];
  for (let i = 0; i < 4; i++) pts.push([0, 0, 0], c[i], c[i], c[(i + 1) % 4]);
  const g = new THREE.BufferGeometry().setFromPoints(pts.map((p) => new THREE.Vector3(...p)));
  frustum = new THREE.LineSegments(g, new THREE.LineBasicMaterial({ color: 0xffffff }));
  frustum.matrixAutoUpdate = false;
  frustum.matrix.copy(rig.T_lidar_cam);
  robot.add(frustum);
}

// pose stream -> smooth 60 fps motion: play back ~100 ms behind the newest pose
const poses = []; // {t, p, q, at}
let simClock = { t: 0, at: 0, speed: 1, playing: true };
const LAG = 0.1;
function simNow() {
  const dt = simClock.playing ? (performance.now() - simClock.at) / 1000 * simClock.speed : 0;
  return simClock.t + dt - LAG * simClock.speed;
}
const _q0 = new THREE.Quaternion(), _q1 = new THREE.Quaternion();
function robotPoseAt(t) {
  if (poses.length === 0) return null;
  let i = poses.findIndex((s) => s.t >= t);
  if (i <= 0) i = i === 0 ? 0 : poses.length - 1;
  const b = poses[i], a = poses[Math.max(i - 1, 0)];
  const u = b.t > a.t ? THREE.MathUtils.clamp((t - a.t) / (b.t - a.t), 0, 1) : 1;
  const p = a.p.map((v, k) => v + (b.p[k] - v) * u);
  _q0.set(...a.q); _q1.set(...b.q);
  return { p, q: _q0.slerp(_q1, u).clone() };
}
let robotT = -1;
function updateRobot() {
  const s = robotPoseAt(simNow());
  if (!s) return false;
  const moved = robot.position.distanceToSquared(new THREE.Vector3(...s.p)) > 1e-8 || robot.quaternion.angleTo(s.q) > 1e-5;
  robot.position.set(...s.p);
  robot.quaternion.copy(s.q);
  // stalk from the sensor to the floor below it
  const w = mapToWorld(s.p);
  const floor = meta ? (meta.floor_z ?? meta.bounds[0][2]) : w.y - 1.2;
  const hgt = Math.max(w.y - floor, 0.05);
  stalk.scale.set(1, hgt, 1);
  stalk.position.set(w.x, w.y - hgt / 2, w.z);
  trail.push(s.p);
  return moved;
}

// ---------------------------------------------------------------- goals (mission)
const goalGroup = new THREE.Group();
mapRoot.add(goalGroup);
const goalMat = new THREE.MeshBasicMaterial({ color: 0x4cc38a });
function drawGoals(goals) {
  goalGroup.clear();
  const pts = [];
  for (const g of goals) {
    const pin = new THREE.Mesh(new THREE.ConeGeometry(0.12, 0.4, 16), goalMat);
    pin.rotation.x = -Math.PI / 2; // tip down (cone points +y -> -z)
    pin.position.set(g.p[0], g.p[1], g.p[2] + 0.2);
    goalGroup.add(pin);
    pts.push(new THREE.Vector3(...g.p).add(new THREE.Vector3(0, 0, 0.05)));
  }
  if (pts.length > 1) {
    goalGroup.add(new THREE.Line(new THREE.BufferGeometry().setFromPoints(pts),
      new THREE.LineDashedMaterial({ color: 0x4cc38a, dashSize: 0.2, gapSize: 0.1 })).computeLineDistances());
  }
  const list = $('goalList');
  list.innerHTML = goals.length ? goals.map((g) =>
    `<li class="mono">x ${g.p[0].toFixed(2)}  y ${g.p[1].toFixed(2)}  z ${g.p[2].toFixed(2)}</li>`).join('')
    : '<li class="muted">No goals. Use “Add goal” and click the map.</li>';
  markDirty();
}

// ---------------------------------------------------------------- live link
let ws = null;
const send = (m) => ws && ws.readyState === 1 && ws.send(JSON.stringify(m));
let duration = 1, walkStart = 0;
function connect() {
  ws = new WebSocket(`${location.protocol === 'https:' ? 'wss' : 'ws'}://${location.host}/ws`);
  ws.onopen = () => { $('link').className = 'dot on'; $('linkText').textContent = 'robot link live'; };
  ws.onclose = () => {
    $('link').className = 'dot off'; $('linkText').textContent = 'offline, retrying';
    setTimeout(connect, 1500);
  };
  ws.onmessage = (ev) => {
    const m = JSON.parse(ev.data);
    if (m.type === 'hello') {
      const c = m.rig.cameras.find((x) => x.name === 'front') || m.rig.cameras[0];
      rig.T_lidar_cam.compose(new THREE.Vector3(...c.xyz), new THREE.Quaternion(...c.quat_xyzw), new THREE.Vector3(1, 1, 1));
      rig.fovY = THREE.MathUtils.radToDeg(2 * Math.atan(m.rig.camera.height / 2 / m.rig.camera.fy));
      rig.aspect = m.rig.camera.width / m.rig.camera.height;
      rig.frames = m.frames[c.name] || 0; rig.hz = m.camera_hz; rig.cam = c.name;
      duration = m.duration; walkStart = m.start; $('scrub').min = m.start.toFixed(1); $('scrub').max = duration.toFixed(1);
      poses.length = 0; trail.clear(); shownFrame = -1;
      // a (re)connect or another run: the server's map counter may have restarted, so take the next
      // map_update whatever its number (otherwise a page left open keeps showing an old map)
      tilesVersion = -1;
      buildFrustum();
      if (m.live) setupLive(m.live, m.label); else clearLive();
      if (m.site) loadSite(m.site.version);
    } else if (m.type === 'pose') {
      const now = performance.now();
      if (poses.length && m.t < poses[poses.length - 1].t - 0.5) { poses.length = 0; trail.clear(); } // seek / loop
      poses.push({ t: m.t, p: m.p, q: m.q });
      while (poses.length > 60) poses.shift();
      simClock = { t: m.t, at: now, speed: m.speed, playing: m.playing };
      latestFrame = m.frame;
      $('play').textContent = m.playing ? 'Pause' : 'Play';
      if (!scrubbing) $('scrub').value = m.t;
      $('clock').textContent = `${Math.floor(m.t / 60)}:${String(Math.floor(m.t % 60)).padStart(2, '0')}`;
      pumpFrame();
    } else if (m.type === 'map_update') {
      if (m.version > 0) reloadTiles(m.version);
    } else if (m.type === 'missions') {
      drawGoals(m.goals);
    }
  };
}
connect();

// sim camera: fetch the newest frame only after the previous one arrived (no queue build-up)
let latestFrame = 0, shownFrame = -1, fetching = false;
const simImg = $('simcam'), overlayImg = $('overlayImg');
function pumpFrame() {
  if (fetching || latestFrame === shownFrame || !rig.cam) return;
  fetching = true;
  const f = latestFrame, w = mode === 'camera' ? 1280 : 480;
  const img = new Image();
  img.onload = () => {
    simImg.src = img.src; if (mode === 'camera') overlayImg.src = img.src;
    shownFrame = f; fetching = false; $('frameNo').textContent = `#${f}`;
    pumpFrame();
  };
  img.onerror = () => { fetching = false; };
  img.src = `/api/camera/${rig.cam}/${f}.jpg?w=${w}`;
}


// ---------------------------------------------------------------- live update: changes + freshness
// The robot is walking the site again. Changes appear when the robot has seen them; the freshness
// layer shows, per 4 m tile, whether this walk confirmed it, changed it, added to it, or not seen it.
let live = null;
const changeGroup = new THREE.Group();
mapRoot.add(changeGroup);
const freshGroup = new THREE.Group(); // levelled frame: flat footprints on the floor
levelRoot.add(freshGroup);
freshGroup.visible = false;
const KIND_COLOUR = { removed: 0xe5484d, added: 0x4cc38a, moved: 0xf2a33a };
const FRESH = { confirmed: 0x4cc38a, changed: 0xf2a33a, improved: 0x5b9cf5, unseen: 0x59636a, pending: 0x2a3034 };
function boxLines(lo, hi, colour) {
  const b = new THREE.Box3(new THREE.Vector3(...lo).subScalar(0.05), new THREE.Vector3(...hi).addScalar(0.05));
  const h = new THREE.Box3Helper(b, colour);
  h.material.depthTest = false; h.material.transparent = true; h.renderOrder = 9;
  return h;
}
const fmtT = (t) => `${Math.floor(t / 60)}:${String(Math.floor(t % 60)).padStart(2, '0')}`;
function clearLive() {
  live = null; changeGroup.clear(); freshGroup.clear();
  $('changesCard').style.display = 'none'; markDirty();
}
function setupLive(l, label) {
  live = { ...l, shown: -1, fresh: [] };
  changeGroup.clear();
  live.changes.forEach((c) => {
    const g = new THREE.Group();
    g.add(boxLines(c.lo, c.hi, c.kind === 'added' ? KIND_COLOUR.added : KIND_COLOUR.removed));
    if (c.kind === 'moved') {
      g.add(boxLines(c.to_lo, c.to_hi, KIND_COLOUR.added));
      const a = new THREE.Vector3(...c.lo).add(new THREE.Vector3(...c.hi)).multiplyScalar(0.5);
      const b = new THREE.Vector3(...c.to_lo).add(new THREE.Vector3(...c.to_hi)).multiplyScalar(0.5);
      const arrow = new THREE.ArrowHelper(b.clone().sub(a).normalize(), a, a.distanceTo(b), KIND_COLOUR.moved, 0.35, 0.2);
      arrow.line.material.depthTest = false; arrow.cone.material.depthTest = false;
      g.add(arrow);
    }
    g.visible = false;
    changeGroup.add(g);
    c.obj = g;
  });
  freshGroup.clear();
  const T = meta && meta.T_level ? new THREE.Matrix4().set(...meta.T_level.flat()) : new THREE.Matrix4();
  const floor = meta ? meta.floor_z : 0;
  live.tiles.forEach((tl) => {
    const b = tl.box, c = new THREE.Vector3(b[0], b[1], b[2]).applyMatrix4(T);
    const m = new THREE.Mesh(new THREE.PlaneGeometry(b[3] * 2 - 0.15, b[7] * 2 - 0.15),
      new THREE.MeshBasicMaterial({ color: FRESH.pending, transparent: true, opacity: 0.45, depthWrite: false }));
    m.position.set(c.x, c.y, floor + 0.03);
    freshGroup.add(m);
    live.fresh.push({ ...tl, mesh: m });
  });
  $('changesCard').style.display = 'block';
  const s = l.summary;
  $('liveSummary').textContent = `${label ? label + ': w' : 'W'}alk replayed on the twin as it was before. Changed tiles switch as the robot sees them.`;
  markDirty();
}
// returns true when something on screen changed
function updateLive(t) {
  const shown = live.changes.filter((c) => c.t_detect <= t);
  let changed = false;
  live.changes.forEach((c) => { const v = c.t_detect <= t; if (c.obj.visible !== v) { c.obj.visible = v; changed = true; } });
  live.fresh.forEach((f) => {
    const seen = f.status !== 'unseen' && ((f.t_switch ?? f.t ?? Infinity) <= t);
    const col = seen ? FRESH[f.status] : (t >= duration - 1 ? FRESH.unseen : FRESH.pending);
    if (f.mesh.material.color.getHex() !== col) { f.mesh.material.color.setHex(col); changed = true; }
  });
  if (shown.length !== live.shown || changed) {
    live.shown = shown.length;
    const seenTiles = live.fresh.filter((f) => f.status !== 'unseen' && (f.t_switch ?? f.t ?? Infinity) <= t).length;
    $('freshLine').textContent = `${seenTiles} of ${live.fresh.length} tiles seen this walk`;
    $('changeList').innerHTML = shown.length ? shown.map((c, i) =>
      `<li data-i="${live.changes.indexOf(c)}"><span class="kind k-${c.kind}">${c.kind}</span>` +
      `<span class="mono">${c.size_m2.toFixed(2)} m²</span><span class="mono muted">at ${fmtT(c.t_detect)}</span></li>`).join('')
      : '<li class="muted">Nothing changed yet.</li>';
  }
  return changed;
}
$('changeList').addEventListener('click', (e) => {
  const li = e.target.closest('li[data-i]');
  if (!li || mode === 'camera') return;
  const c = live.changes[Number(li.dataset.i)];
  const p = mapToWorld(c.lo.map((v, k) => (v + c.hi[k]) / 2));
  const back = camera.position.clone().sub(controls.target).normalize().multiplyScalar(7);
  if (mode === 'follow') setMode('map');
  controls.target.copy(p); camera.position.copy(p).add(back); markDirty();
});
// ---------------------------------------------------------------- site progress: one map, a version per run
const fmtDate = (iso) => new Date(iso).toLocaleString([], { day: 'numeric', month: 'short', hour: '2-digit', minute: '2-digit' });
function loadSite(current) {
  fetch('/api/site').then((r) => r.json()).then((s) => {
    $('siteCard').style.display = 'block';
    $('runList').innerHTML = s.versions.map((v) => {
      const k = v.kinds || {};
      const what = v.kind === 'consolidated' ? `all ${v.walks} walks fused into one map`
        : v.version === 1 ? 'first map of the site'
        : `${v.changes} change${v.changes === 1 ? '' : 's'}` +
          (Object.keys(k).length ? ` (${Object.entries(k).map(([a, b]) => `${b} ${a}`).join(', ')})` : '');
      const more = v.kind === 'consolidated' ? `${v.tiles_changed} of ${v.tiles} tiles new · textured ${v.textured_pct}%`
        : v.version === 1 ? `${v.tiles} tiles, ${v.mb} MB`
        : `${(v.result_m2?.improved ?? 0).toFixed(1)} m² filled in · ${v.tiles_changed} of ${v.tiles} tiles new`;
      const secs = v.seconds ? ` · updated in ${Math.round(v.seconds.total)} s` : '';
      return `<li data-n="${v.version}" class="${v.version === current ? 'on' : ''}">` +
        `<div class="runHead"><b>${v.kind === 'consolidated' ? 'Deep update' : 'Run ' + v.version}</b><span class="muted small">${fmtDate(v.created)}</span></div>` +
        `<div class="runLine">${what}</div><div class="runLine">${more}${secs}</div></li>`;
    }).join('');
  });
}
$('runList').addEventListener('click', (e) => {
  const li = e.target.closest('li[data-n]');
  if (li) send({ type: 'version', n: Number(li.dataset.n), at_end: true });
});
$('replayRun').onclick = () => { send({ type: 'seek', t: walkStart }); send({ type: 'play', on: true }); };
$('fresh').onclick = () => {
  freshGroup.visible = !freshGroup.visible; $('fresh').classList.toggle('on', freshGroup.visible); markDirty();
};

// ---------------------------------------------------------------- UI
let mode = 'map';
const saved = { pos: new THREE.Vector3(), target: new THREE.Vector3() };
function setMode(m) {
  if (m === mode) return;
  if (mode !== 'camera') { saved.pos.copy(camera.position); saved.target.copy(controls.target); }
  mode = m;
  document.querySelectorAll('#modes button').forEach((b) => b.classList.toggle('on', b.dataset.mode === m));
  $('stage').className = `mode-${m}`;
  controls.enabled = m !== 'camera';
  robot.visible = stalk.visible = trailLine.visible = goalGroup.visible = m !== 'camera';
  if (m === 'camera') {
    camera.fov = rig.fovY;
  } else if (m === 'follow') {
    camera.fov = 55;
    const r = robot.getWorldPosition(new THREE.Vector3());
    const back = camera.position.clone().sub(controls.target).setY(0).normalize().multiplyScalar(6);
    controls.target.copy(r);
    camera.position.copy(r).add(back).add(new THREE.Vector3(0, 4.5, 0));
    lastFollow.set(0, 0, 0);
  } else {
    camera.fov = 55;
    camera.position.copy(saved.pos); controls.target.copy(saved.target);
    camera.up.set(0, 1, 0);
  }
  shownFrame = -1; pumpFrame();
  resize(); markDirty();
}
document.querySelectorAll('#modes button').forEach((b) => b.addEventListener('click', () => setMode(b.dataset.mode)));
$('play').onclick = () => send({ type: 'play', on: !simClock.playing });
$('speed').onchange = (e) => send({ type: 'speed', x: Number(e.target.value) });
let scrubbing = false;
$('scrub').oninput = () => { scrubbing = true; };
$('scrub').onchange = (e) => { scrubbing = false; send({ type: 'seek', t: Number(e.target.value) }); };
$('overlay').onchange = (e) => { overlayImg.style.display = e.target.checked ? 'block' : 'none'; };
$('clearGoals').onclick = () => send({ type: 'clear_goals' });

let armed = false;
$('addGoal').onclick = () => { armed = !armed; $('addGoal').classList.toggle('armed', armed); };
const ray = new THREE.Raycaster();
let downAt = null;
renderer.domElement.addEventListener('pointerdown', (e) => { downAt = [e.clientX, e.clientY]; });
renderer.domElement.addEventListener('pointerup', (e) => {
  if (!armed || !downAt || Math.hypot(e.clientX - downAt[0], e.clientY - downAt[1]) > 4) return;
  const r = renderer.domElement.getBoundingClientRect();
  ray.setFromCamera(new THREE.Vector2(((e.clientX - r.left) / r.width) * 2 - 1, -((e.clientY - r.top) / r.height) * 2 + 1), camera);
  const hit = ray.intersectObject(tiles.group, true)[0];
  if (!hit) return;
  const p = mapRoot.worldToLocal(hit.point.clone());
  send({ type: 'goal', p: [p.x, p.y, p.z] });
  armed = false; $('addGoal').classList.remove('armed');
});

function resize() {
  const w = viewport.clientWidth, h = viewport.clientHeight;
  if (!w || !h) return;
  renderer.setSize(w, h, false);
  camera.aspect = w / h;
  camera.updateProjectionMatrix();
  tiles.setResolutionFromRenderer(camera, renderer);
  if (pendingTiles) pendingTiles.setResolutionFromRenderer(camera, renderer);
  markDirty();
}
new ResizeObserver(resize).observe(viewport);

// ---------------------------------------------------------------- frame loop
const _m = new THREE.Matrix4();
function placeRobotCamera() {
  // world <- map <- lidar <- camera optical <- three.js camera
  _m.copy(mapRoot.matrixWorld).multiply(robot.matrix).multiply(rig.T_lidar_cam).multiply(OPTICAL_TO_THREE);
  _m.decompose(camera.position, camera.quaternion, new THREE.Vector3());
}

const stats = { fps: 0, frames: 0, renderMs: 0, rendered: 0, since: performance.now() };
let autoOrbit = params.has('orbit');
let lastRender = 0;
const lastFollow = new THREE.Vector3();
let pixelRatio = renderer.getPixelRatio(), slowFor = 0;

function frame(now) {
  requestAnimationFrame(frame);
  const robotMoved = updateRobot();
  robot.updateMatrix();

  if (mode === 'camera') {
    placeRobotCamera();
    if (robotMoved) dirty = true;
  } else {
    if (mode === 'follow' && poses.length) {
      const p = robot.getWorldPosition(new THREE.Vector3());
      if (lastFollow.lengthSq() > 0) { const d = p.clone().sub(lastFollow); camera.position.add(d); controls.target.add(d); }
      lastFollow.copy(p);
    } else lastFollow.set(0, 0, 0);
    if (autoOrbit) {
      const a = 0.25 * 1 / 60, off = camera.position.clone().sub(controls.target);
      off.applyAxisAngle(new THREE.Vector3(0, 1, 0), a);
      camera.position.copy(controls.target).add(off);
      dirty = true;
    }
    controls.update();
    // robot moving alone: 30 fps is plenty in map view
    if (robotMoved && now - lastRender > 33) dirty = true;
  }

  camera.updateMatrixWorld();
  if (mode !== 'camera') {
    const d = camera.position.distanceTo(robot.getWorldPosition(new THREE.Vector3()));
    marker.scale.setScalar(Math.max(1, d / 7));
  }
  tiles.update();
  if (pendingTiles) pendingTiles.update();
  if (live && updateLive(simNow())) dirty = true;
  if (!dirty) return;
  dirty = false;
  const t0 = performance.now();
  if (sky) sky.position.copy(camera.position);
  renderer.render(scene, camera);
  stats.renderMs = performance.now() - t0;
  stats.frames++; lastRender = now;

  // adaptive resolution: if we cannot hold ~30 fps while drawing continuously, render fewer pixels
  const el = now - stats.since;
  if (el >= 1000) {
    stats.fps = stats.frames * 1000 / el; stats.frames = 0; stats.since = now;
    const continuous = autoOrbit || mode === 'camera' || mode === 'follow';
    const busy = tiles.stats.downloading + tiles.stats.parsing > 0; // loading stalls are not the GPU's fault
    if (continuous && !busy && stats.fps < 24 && !params.has('fixedres')) slowFor++; else slowFor = 0;
    if (slowFor >= 3 && pixelRatio > 0.5) { pixelRatio = Math.max(0.5, pixelRatio * 0.8); renderer.setPixelRatio(pixelRatio); resize(); slowFor = 0; }
    drawStats();
  }
}
requestAnimationFrame(frame);

// ---------------------------------------------------------------- stats
const gl = renderer.getContext();
const dbg = gl.getExtension('WEBGL_debug_renderer_info');
const gpuName = dbg ? gl.getParameter(dbg.UNMASKED_RENDERER_WEBGL) : 'unknown';
const tileNet = { b: 0, n: 0, byVersion: {} };
new PerformanceObserver((list) => {
  for (const e of list.getEntries()) {
    if (e.name.includes('/tiles/') || e.name.includes('/site/')) {
      tileNet.b += e.transferSize || e.encodedBodySize || 0; tileNet.n++;
      const v = e.name.match(/\/site\/(v\d+)\//); if (v) tileNet.byVersion[v[1]] = (tileNet.byVersion[v[1]] || 0) + 1;
    }
  }
  performance.clearResourceTimings();
}).observe({ type: 'resource', buffered: true });
const tileBytes = () => tileNet;
function snapshot() {
  const info = renderer.info, tb = tileBytes();
  return {
    fps: +stats.fps.toFixed(1), renderMs: +stats.renderMs.toFixed(2), calls: info.render.calls, triangles: info.render.triangles,
    geometries: info.memory.geometries, textures: info.memory.textures,
    tilesVisible: tiles.visibleTiles.size, tilesDownloading: tiles.stats.downloading, tilesParsing: tiles.stats.parsing,
    cacheMB: +(tiles.lruCache.cachedBytes / 1e6).toFixed(1), downloadedMB: +(tb.b / 1e6).toFixed(1), requests: tb.n,
    heapMB: performance.memory ? +(performance.memory.usedJSHeapSize / 1e6).toFixed(0) : null,
    pixelRatio: +renderer.getPixelRatio().toFixed(2), canvas: [renderer.domElement.width, renderer.domElement.height],
    gpu: gpuName, mode, tilesByVersion: { ...tb.byVersion }, tilesetVersion: tilesVersion,
  };
}
function drawStats() {
  if (params.has('nostats')) { $('stats').style.display = 'none'; return; }
  const s = snapshot();
  $('stats').textContent =
    `${s.fps.toFixed(0).padStart(3)} fps   draw ${s.renderMs.toFixed(1)} ms\n` +
    `${(s.triangles / 1e6).toFixed(2)} M tris  ${s.calls} calls\n` +
    `tiles ${s.tilesVisible} shown  ${s.tilesDownloading} loading\n` +
    `downloaded ${s.downloadedMB} MB  cache ${s.cacheMB} MB\n` +
    `${s.canvas[0]}×${s.canvas[1]} @${s.pixelRatio}`;
}

// handle for automated tests
window.dt = { snapshot, setMode, tiles, camera, controls, setAutoOrbit: (on) => { autoOrbit = on; }, send, markDirty };
