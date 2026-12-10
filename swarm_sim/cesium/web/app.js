// swarm-utm in CesiumJS: drone poses over a WebSocket, Google Photorealistic 3D Tiles and Cesium OSM Buildings.
// Local frame (x east, y north, z up, metres) -> longitude/latitude with an east-north-up frame at the world
// origin; heights = ground height at (x, y) from Cesium World Terrain + z + the ground offset.
const $ = (id) => document.getElementById(id);
const say = (t) => { $("msg").textContent = t || ""; };

const cfg = await (await fetch("/config.json", { cache: "no-store" })).json();
const ver = cfg.cesiumVersion || "1";
const base = `https://unpkg.com/cesium@${ver}/Build/Cesium/`;
window.CESIUM_BASE_URL = base;
await new Promise((res, rej) => {
  const s = document.createElement("script"); s.src = base + "Cesium.js"; s.onload = res; s.onerror = rej;
  document.head.appendChild(s);
  const l = document.createElement("link"); l.rel = "stylesheet"; l.href = base + "Widgets/widgets.css";
  document.head.appendChild(l);
}).catch(() => say("Could not load CesiumJS from unpkg.com (offline?)."));
const C = window.Cesium;
if (!C) throw new Error("CesiumJS missing");

if (!cfg.ionToken) say("No Cesium ion token: set CESIUM_ION_TOKEN before starting the server (see docs/cesium.md).");
C.Ion.defaultAccessToken = cfg.ionToken;

const viewer = new C.Viewer("cesiumContainer", {
  baseLayerPicker: false, geocoder: false, animation: false, timeline: false, sceneModePicker: false,
  homeButton: false, navigationHelpButton: false, fullscreenButton: false, infoBox: false, selectionIndicator: false,
  shouldAnimate: true,
});
const scene = viewer.scene;
scene.globe.depthTestAgainstTerrain = true;
scene.fog.enabled = false;
scene.highDynamicRange = false;

// ------------------------------------------------------------------ state
let hello = null;              // world description from the server
let enu0 = null;               // east-north-up frame at the world origin (ellipsoid height 0)
let terrain = null;            // sampled ground heights on a grid
let offset = 0;                // user ground offset, m
let google = null, osm = null;
const veh = new Map();         // id -> {cart, target, yaw, heading, trail[], ent, ...}
const boxEnts = [];
const staticEnts = [];
let camMode = "free", camFollow = null, droneSize = 6;
let lastClock = null;
const scratch = new C.Cartesian3();

// ------------------------------------------------------------------ coordinates
function localToCarto(x, y) {
  const p = C.Matrix4.multiplyByPoint(enu0, new C.Cartesian3(x, y, 0), scratch);
  return C.Cartographic.fromCartesian(p);
}
function groundAt(x, y) {
  if (!terrain) return offset;
  const g = terrain, fx = (x - g.x0) / g.step, fy = (y - g.y0) / g.step;
  const i = Math.min(Math.max(Math.floor(fx), 0), g.nx - 2), j = Math.min(Math.max(Math.floor(fy), 0), g.ny - 2);
  const u = Math.min(Math.max(fx - i, 0), 1), v = Math.min(Math.max(fy - j, 0), 1);
  const h = (a, b) => g.h[b * g.nx + a];
  return offset + h(i, j) * (1 - u) * (1 - v) + h(i + 1, j) * u * (1 - v) + h(i, j + 1) * (1 - u) * v + h(i + 1, j + 1) * u * v;
}
function toWorld(p, out) {
  const c = localToCarto(p[0], p[1]);
  return C.Cartesian3.fromRadians(c.longitude, c.latitude, groundAt(p[0], p[1]) + p[2], C.Ellipsoid.WGS84, out);
}

async function sampleTerrain() {
  const tp = await C.createWorldTerrainAsync();
  viewer.terrainProvider = tp;
  const half = hello.ground_half_m, step = 25, n = Math.ceil(2 * half / step) + 1;
  const pts = [];
  for (let j = 0; j < n; j++) for (let i = 0; i < n; i++) pts.push(localToCarto(-half + i * step, -half + j * step));
  const got = await C.sampleTerrainMostDetailed(tp, pts.map((c) => new C.Cartographic(c.longitude, c.latitude)));
  terrain = { x0: -half, y0: -half, step, nx: n, ny: n, h: got.map((c) => c.height || 0) };
  const mn = Math.min(...terrain.h), mx = Math.max(...terrain.h);
  say(`Terrain sampled: ground ${mn.toFixed(0)} to ${mx.toFixed(0)} m (ellipsoid height) over the area.`);
}

// ------------------------------------------------------------------ layers
async function setLayers(mode) {
  try {
    if (!google && (mode === "photo" || mode === "both")) {
      if (cfg.googleMapsApiKey) C.GoogleMaps.defaultApiKey = cfg.googleMapsApiKey;
      google = await C.createGooglePhotorealistic3DTileset();
      scene.primitives.add(google);
      applyQuality();
    }
    if (!osm && (mode === "osm" || mode === "both")) {
      osm = await C.createOsmBuildingsAsync();
      scene.primitives.add(osm);
    }
  } catch (e) {
    say(`Layer failed: ${e.message || e}\nCheck the ion token and that your ion account can use these assets.`);
  }
  if (google) google.show = mode === "photo" || mode === "both";
  if (osm) {
    osm.show = mode === "osm" || mode === "both";
    osm.style = new C.Cesium3DTileStyle(mode === "both"
      ? { color: "color('#ffd400', 0.28)" } : { color: "color('white')" });
  }
  scene.globe.show = mode === "osm";           // the photorealistic mesh brings its own ground
}
function applyQuality() {
  const q = $("quality").value;
  viewer.resolutionScale = { low: 0.6, med: 0.85, high: 1 }[q];
  if (google) google.maximumScreenSpaceError = { low: 32, med: 16, high: 8 }[q];
  if (osm) osm.maximumScreenSpaceError = { low: 24, med: 16, high: 8 }[q];
  scene.fxaa = q !== "low";
}

// ------------------------------------------------------------------ static world: hubs, no-fly
function clearStatic() { staticEnts.forEach((e) => viewer.entities.remove(e)); staticEnts.length = 0; }
function buildStatic() {
  clearStatic();
  for (const h of hello.hubs) {
    for (const [px, py] of h.pads) {
      const pos = toWorld([px, py, h.z + 0.5]);
      staticEnts.push(viewer.entities.add({
        position: pos, orientation: C.Transforms.headingPitchRollQuaternion(pos, new C.HeadingPitchRoll(0, 0, 0)),
        box: { dimensions: new C.Cartesian3(4, 4, 1), material: C.Color.fromCssColorString("#ffbf00") } }));
    }
    const lp = toWorld([h.x, h.y, h.z + 14]);
    staticEnts.push(viewer.entities.add({ position: lp, label: { text: h.name, font: "13px sans-serif",
      fillColor: C.Color.WHITE, outlineColor: C.Color.BLACK, outlineWidth: 3, style: C.LabelStyle.FILL_AND_OUTLINE,
      disableDepthTestDistance: Number.POSITIVE_INFINITY } }));
  }
  for (const n of hello.no_fly) {
    const g = Math.min(...n.polygon.map(([x, y]) => groundAt(x, y)));
    const ring = n.polygon.map(([x, y]) => { const c = localToCarto(x, y); return C.Cartesian3.fromRadians(c.longitude, c.latitude, 0); });
    staticEnts.push(viewer.entities.add({ polygon: { hierarchy: ring, height: g + n.floor, extrudedHeight: g + n.ceiling,
      material: C.Color.RED.withAlpha(0.16), outline: true, outlineColor: C.Color.RED.withAlpha(0.7) } }));
  }
}

// ------------------------------------------------------------------ vehicles
const OK = C.Color.fromCssColorString("#2ee59d"), NC = C.Color.fromCssColorString("#ff5a4f");
function vehicle(id) {
  let s = veh.get(id);
  if (s) return s;
  s = { id, cart: null, target: null, yaw: null, heading: 0, ok: true, trail: [], lastTrail: null, pred: [] };
  s.ent = viewer.entities.add({
    position: new C.CallbackProperty(() => s.cart, false),
    orientation: new C.CallbackProperty(() => s.cart
      ? C.Transforms.headingPitchRollQuaternion(s.cart, new C.HeadingPitchRoll(s.heading, 0, 0)) : undefined, false),
    box: { dimensions: new C.CallbackProperty(() => new C.Cartesian3(droneSize, droneSize, droneSize * 0.3), false),
           material: new C.ColorMaterialProperty(new C.CallbackProperty(() => (s.ok ? OK : NC), false)) },
    label: { text: `D${id}`, font: "12px sans-serif", fillColor: C.Color.WHITE, outlineColor: C.Color.BLACK, outlineWidth: 3,
      style: C.LabelStyle.FILL_AND_OUTLINE, pixelOffset: new C.Cartesian2(0, -18), disableDepthTestDistance: Number.POSITIVE_INFINITY },
    polyline: { positions: new C.CallbackProperty(() => s.trail, false), width: 2,
      material: new C.PolylineGlowMaterialProperty({ glowPower: 0.2, color: OK.withAlpha(0.85) }) },
  });
  s.predEnt = viewer.entities.add({ polyline: { positions: new C.CallbackProperty(() => ($("pred").checked ? s.pred : []), false),
    width: 2, material: new C.PolylineDashMaterialProperty({ color: C.Color.CYAN.withAlpha(0.8) }) } });
  veh.set(id, s);
  const o = document.createElement("option"); o.value = id; o.textContent = `D${id}`; $("veh").appendChild(o);
  if (camFollow === null) camFollow = id;
  return s;
}
function onFrame(m) {
  for (const v of m.veh) {
    const s = vehicle(v.id);
    s.target = toWorld(v.p);
    if (!s.cart) s.cart = C.Cartesian3.clone(s.target);
    if (v.yaw !== null) s.yaw = v.yaw;
    s.ok = v.ok;
    s.speed = Math.hypot(v.v[0], v.v[1]);
    s.alt = v.p[2];
    if (!s.lastTrail || C.Cartesian3.distance(s.lastTrail, s.target) > 3) {
      s.trail.push(C.Cartesian3.clone(s.target)); s.lastTrail = s.target;
      if (s.trail.length > 400) s.trail.shift();
    }
  }
  const ids = new Set(m.veh.map((v) => v.id));
  for (const [id, s] of veh) { s.ent.show = ids.has(id); s.predEnt.show = ids.has(id); }
  if (m.pred) {
    const hs = Object.keys(m.pred).sort((a, b) => a - b);
    for (const v of m.veh) {
      const pts = [toWorld(v.p)];
      for (const h of hs) { const p = m.pred[h][String(v.id)]; if (p) pts.push(toWorld(p)); }
      vehicle(v.id).pred = pts;
    }
  }
  const nc = m.veh.filter((v) => !v.ok).length;
  $("stats").textContent = `t = ${m.t.toFixed(1)} s   flying ${m.veh.length}   non-conforming ${nc}`;
  for (const e of m.ev || []) {
    const d = document.createElement("div"); if (e.warn) d.className = "warn";
    d.textContent = `${e.t.toFixed(0)} s ${e.text}`; $("events").prepend(d);
    while ($("events").childElementCount > 40) $("events").lastChild.remove();
  }
}
function onBoxes(m) {
  const show = $("boxes").checked;
  m.b.forEach((b, i) => {
    let e = boxEnts[i];
    const c = toWorld([b.lo[0] + b.size[0] / 2, b.lo[1] + b.size[1] / 2, b.lo[2] + b.size[2] / 2]);
    const color = (b.cert ? C.Color.fromCssColorString("#4aa3ff") : C.Color.fromCssColorString("#ff9f43")).withAlpha(0.18);
    if (!e) {
      e = boxEnts[i] = viewer.entities.add({ position: c, box: { dimensions: new C.Cartesian3(1, 1, 1), material: color,
        outline: true, outlineColor: color.withAlpha(0.7) } });
    }
    e.show = show; e.position = c;
    e.orientation = C.Transforms.headingPitchRollQuaternion(c, new C.HeadingPitchRoll(0, 0, 0));
    e.box.dimensions = new C.Cartesian3(b.size[0], b.size[1], b.size[2]);
    e.box.material = color; e.box.outlineColor = color.withAlpha(0.7);
  });
  for (let i = m.b.length; i < boxEnts.length; i++) boxEnts[i].show = false;
}

// ------------------------------------------------------------------ camera
const angDiff = (a, b) => Math.atan2(Math.sin(a - b), Math.cos(a - b));
scene.preRender.addEventListener((_s, time) => {
  const now = performance.now(), dt = Math.min(0.1, (now - (onFrame.prev || now)) / 1000); onFrame.prev = now;
  const k = 1 - Math.exp(-dt * 14), kh = 1 - Math.exp(-dt * 4);
  for (const s of veh.values()) {
    if (!s.target) continue;
    C.Cartesian3.lerp(s.cart, s.target, k, s.cart);
    if (s.yaw !== null) { const want = Math.PI / 2 - s.yaw; s.heading += angDiff(want, s.heading) * kh; }
  }
  const s = veh.get(camFollow);
  if (!s || !s.cart) return;
  if (camMode === "chase") {
    viewer.camera.lookAt(s.cart, new C.HeadingPitchRange(s.heading, C.Math.toRadians(-18), Math.max(40, droneSize * 9)));
  } else if (camMode === "fpv") {
    viewer.camera.lookAtTransform(C.Matrix4.IDENTITY);
    const up = C.Cartesian3.normalize(s.cart, new C.Cartesian3());
    const pos = C.Cartesian3.add(s.cart, C.Cartesian3.multiplyByScalar(up, droneSize * 0.4, new C.Cartesian3()), new C.Cartesian3());
    viewer.camera.setView({ destination: pos, orientation: { heading: s.heading, pitch: C.Math.toRadians(-12), roll: 0 } });
  }
});
function setCamera(mode) {
  camMode = mode;
  if (mode !== "chase") viewer.camera.lookAtTransform(C.Matrix4.IDENTITY);
  if (mode === "overview" && hello) {
    viewer.camera.setView({ destination: toWorld([0, -hello.ground_half_m * 0.7, 520]),
      orientation: { heading: 0, pitch: C.Math.toRadians(-38), roll: 0 } });
  }
}

// ------------------------------------------------------------------ websocket
let ws = null;
const send = (o) => { if (ws && ws.readyState === 1) ws.send(JSON.stringify(o)); };
function connect() {
  ws = new WebSocket(`ws://${location.hostname}:${cfg.wsPort}`);
  ws.onopen = () => say("");
  ws.onclose = () => { $("stats").textContent = "disconnected, retrying..."; setTimeout(connect, 1500); };
  ws.onmessage = async (ev) => {
    const m = JSON.parse(ev.data);
    if (m.type === "hello") {
      hello = m;
      const b = m.bounds_m || [-600, -330, 600, 330];
      hello.ground_half_m = Math.max(b[2] - b[0], b[3] - b[1]) / 2 + 200;
      $("title").textContent = `${m.world} (${m.mode})`;
      enu0 = C.Transforms.eastNorthUpToFixedFrame(C.Cartesian3.fromDegrees(m.origin.lon, m.origin.lat, 0));
      document.querySelectorAll("#transport, #seek").forEach((e) => { e.style.display = m.mode === "replay" ? "" : "none"; });
      try { await sampleTerrain(); } catch (e) { say(`Terrain failed (${e.message || e}); using a flat ground at 0 m.`); }
      buildStatic();
      await setLayers($("layers").value);
      setCamera($("cam").value === "free" ? "overview" : $("cam").value);
      if ($("cam").value === "free") $("cam").value = "overview";
    } else if (m.type === "frame" && enu0) onFrame(m);
    else if (m.type === "boxes" && enu0) onBoxes(m);
    else if (m.type === "clock") {
      lastClock = m; $("play").textContent = m.playing ? "Pause" : "Play";
      if (!$("seek").matches(":active") && hello) {
        const [a, b] = hello.span; $("seek").value = b > a ? Math.round(1000 * (m.t - a) / (b - a)) : 0;
      }
    }
  };
}

// ------------------------------------------------------------------ controls
$("play").onclick = () => send({ cmd: lastClock && lastClock.playing ? "pause" : "play" });
$("restart").onclick = () => send({ cmd: "restart" });
$("speed").onchange = () => send({ cmd: "speed", speed: Number($("speed").value) });
$("seek").oninput = () => { if (hello) { const [a, b] = hello.span; send({ cmd: "seek", t: a + (b - a) * $("seek").value / 1000 }); } };
$("cam").onchange = () => setCamera($("cam").value);
$("veh").onchange = () => { camFollow = Number($("veh").value); };
$("layers").onchange = () => setLayers($("layers").value);
$("quality").onchange = applyQuality;
$("dsize").onchange = () => { droneSize = Number($("dsize").value) || 6; };
$("goff").onchange = () => { offset = Number($("goff").value) || 0; if (hello) buildStatic(); };
$("boxes").onchange = () => { if (!$("boxes").checked) boxEnts.forEach((e) => { e.show = false; }); };
$("align").onclick = async () => {
  if (!hello || !scene.sampleHeightSupported) { say("Aligning needs the photorealistic tiles to be loaded."); return; }
  const h = hello.hubs[0]; if (!h) return;
  const c = localToCarto(h.x, h.y);
  try {
    const [r] = await scene.sampleHeightMostDetailed([new C.Cartographic(c.longitude, c.latitude)]);
    if (r.height === undefined) { say("No tile height at the first hub yet; move the camera closer and retry."); return; }
    offset += r.height - groundAt(h.x, h.y) + h.z; $("goff").value = offset.toFixed(1); buildStatic();
    say(`Ground aligned to the tiles at ${h.name} (offset ${offset.toFixed(1)} m). Check it visually: a roof or tree can skew it.`);
  } catch (e) { say(`Align failed: ${e.message || e}`); }
};
connect();
