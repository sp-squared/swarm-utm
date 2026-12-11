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
let camMode = "free", camFollow = null, droneSize = 6, droneModel = true, tiltOn = true;
// ?noseyaw=DEG turns the model about its vertical axis if its nose does not point along the direction of travel
const noseYaw = C.Math.toRadians(Number(new URLSearchParams(location.search).get("noseyaw")) || 0);
// ?spinaxis=x|y|z: the axis the rotors turn about in the model's own frame (y is up in glTF)
const SPIN_AXIS = { x: C.Cartesian3.UNIT_X, y: C.Cartesian3.UNIT_Y, z: C.Cartesian3.UNIT_Z }[new URLSearchParams(location.search).get("spinaxis") || "y"] || C.Cartesian3.UNIT_Y;
const G = 9.81, SPIN_PER_FRAME = 1.3;
let lastClock = null;
const scratch = new C.Cartesian3();
let ready = false, recording = false, stopRec = false;
let frameWaiters = [];
const gisSets = new Map();     // name -> layer set from the server (--gis)
const gisEnts = { cells: [], bld: [], corr: [], rings: [] };
let losPrims = [], losPoints = null, lastT = 0;
const sleep = (ms) => new Promise((r) => setTimeout(r, ms));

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
// Keep far more decoded tiles around (the default 512 MB evicts tiles that the preload just fetched).
function bigCache(ts) {
  try {
    if ("cacheBytes" in ts) ts.cacheBytes = 1.5 * 1024 ** 3;
    if ("maximumCacheOverflowBytes" in ts) ts.maximumCacheOverflowBytes = 1024 ** 3;
  } catch (e) { /* older Cesium: keep the defaults */ }
}
async function setLayers(mode) {
  try {
    if (!google && (mode === "photo" || mode === "both")) {
      if (cfg.googleMapsApiKey) C.GoogleMaps.defaultApiKey = cfg.googleMapsApiKey;
      google = await C.createGooglePhotorealistic3DTileset();
      scene.primitives.add(google);
      bigCache(google);
      applyQuality();
    }
    if (!osm && (mode === "osm" || mode === "both")) {
      osm = await C.createOsmBuildingsAsync();
      scene.primitives.add(osm);
      bigCache(osm);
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
      const pos = toWorld([px, py, h.z - 0.12]);                 // a thin plate whose top is level with where a vehicle rests
      staticEnts.push(viewer.entities.add({
        position: pos, orientation: C.Transforms.headingPitchRollQuaternion(pos, new C.HeadingPitchRoll(0, 0, 0)),
        box: { dimensions: new C.Cartesian3(4, 4, 0.3), material: C.Color.fromCssColorString("#ffbf00") } }));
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


// ------------------------------------------------------------------ quadrotor model
// A small procedural glTF (no asset to download): body, crossed arms, four motors with translucent rotors, skids and an
// orange nose marker. Units: 1 = rotor tip to rotor tip, so the entity scale is the drone's span in metres. glTF is
// Y-up with +Z forward, which Cesium maps to up and +X (the direction of heading 0 in the entity frame).
// QUAD-BEGIN
function quadrotorGltf(bodyRgb) {
  const mats = [
    { baseColorFactor: [...bodyRgb, 1], metallicFactor: 0.1, roughnessFactor: 0.5 },                 // 0 body
    { baseColorFactor: [0.16, 0.16, 0.18, 1], metallicFactor: 0.2, roughnessFactor: 0.6 },           // 1 arms, motors, skids
    { baseColorFactor: [0.1, 0.1, 0.1, 0.38], metallicFactor: 0, roughnessFactor: 1 },               // 2 rotor discs
    { baseColorFactor: [1.0, 0.55, 0.0, 1], metallicFactor: 0, roughnessFactor: 0.5 },               // 3 nose
    { baseColorFactor: [0.05, 0.05, 0.05, 1], metallicFactor: 0, roughnessFactor: 0.8 },             // 4 blades
  ];
  // two meshes: the airframe (mesh 0) and one rotor (mesh 1, drawn about its own origin, so a node can spin it)
  const prim = [0, 1].map(() => mats.map(() => ({ pos: [], nor: [], idx: [] })));
  let cur = 0;
  // box centred at (cx, cy, cz), half sizes (hx, hy, hz), turned by yaw about +Y
  const box = (m, cx, cy, cz, hx, hy, hz, yaw = 0) => {
    const P = prim[cur][m], c = Math.cos(yaw), s = Math.sin(yaw);
    const rot = (x, y, z) => [x * c + z * s, y, -x * s + z * c];
    const faces = [[[1, 0, 0], [0, 1, 0], [0, 0, 1]], [[-1, 0, 0], [0, 1, 0], [0, 0, -1]],
                   [[0, 1, 0], [0, 0, 1], [1, 0, 0]], [[0, -1, 0], [0, 0, 1], [-1, 0, 0]],
                   [[0, 0, 1], [0, 1, 0], [-1, 0, 0]], [[0, 0, -1], [0, 1, 0], [1, 0, 0]]];
    for (const [n, u, v] of faces) {
      const base = P.pos.length / 3;
      for (const [a, b] of [[-1, -1], [1, -1], [1, 1], [-1, 1]]) {
        const x = (n[0] + u[0] * a + v[0] * b) * hx, y = (n[1] + u[1] * a + v[1] * b) * hy, z = (n[2] + u[2] * a + v[2] * b) * hz;
        const r = rot(x, y, z); P.pos.push(cx + r[0], cy + r[1], cz + r[2]);
        P.nor.push(...rot(n[0], n[1], n[2]));
      }
      P.idx.push(base, base + 1, base + 2, base, base + 2, base + 3);
    }
  };
  const cyl = (m, cx, cy, cz, r, h, seg = 20) => {
    const P = prim[cur][m];
    for (const [yy, ny] of [[cy + h / 2, 1], [cy - h / 2, -1]]) {                                   // caps
      const base = P.pos.length / 3;
      P.pos.push(cx, yy, cz); P.nor.push(0, ny, 0);
      for (let i = 0; i < seg; i++) { const a = 2 * Math.PI * i / seg; P.pos.push(cx + r * Math.cos(a), yy, cz + r * Math.sin(a)); P.nor.push(0, ny, 0); }
      for (let i = 0; i < seg; i++) { const a = base + 1 + i, b = base + 1 + (i + 1) % seg; if (ny > 0) P.idx.push(base, b, a); else P.idx.push(base, a, b); }
    }
    const base = P.pos.length / 3;                                                                    // side
    for (let i = 0; i <= seg; i++) {
      const a = 2 * Math.PI * i / seg, x = Math.cos(a), z = Math.sin(a);
      P.pos.push(cx + r * x, cy + h / 2, cz + r * z, cx + r * x, cy - h / 2, cz + r * z); P.nor.push(x, 0, z, x, 0, z);
    }
    for (let i = 0; i < seg; i++) { const a = base + 2 * i; P.idx.push(a, a + 1, a + 3, a, a + 3, a + 2); }
  };
  const D = 0.23, R = 0.17, ARM = Math.hypot(D, D), ROTOR_Y = 0.082;
  box(0, 0, 0.02, 0, 0.11, 0.04, 0.11);                                                              // body
  box(1, 0, 0.0, 0, 0.09, 0.012, 0.07);                                                              // battery pack under the body
  box(1, 0, 0.03, 0, ARM, 0.012, 0.014, Math.PI / 4);                                                // arms
  box(1, 0, 0.03, 0, ARM, 0.012, 0.014, -Math.PI / 4);
  box(3, 0, 0.05, 0.13, 0.03, 0.02, 0.04);                                                           // nose marker
  for (const sx of [-1, 1]) {
    box(1, sx * 0.1, -0.07, 0, 0.008, 0.008, 0.16);                                                  // skids
    for (const sz of [-1, 1]) box(1, sx * 0.1, -0.04, sz * 0.08, 0.008, 0.03, 0.008);
  }
  for (const sx of [-1, 1]) for (const sz of [-1, 1]) cyl(1, sx * D, 0.05, sz * D, 0.03, 0.05);      // motors
  cur = 1;
  cyl(2, 0, 0, 0, R, 0.004);                                                                          // rotor disc
  box(4, 0, 0.002, 0, R, 0.003, 0.012, Math.PI / 5);                                                  // blades
  box(4, 0, 0.002, 0, R, 0.003, 0.012, Math.PI / 5 + Math.PI / 2);
  // pack all primitives in one buffer
  let nBytes = 0; const parts = [];
  prim.forEach((set, mi) => set.forEach((p, i) => {
    if (!p.idx.length) return;
    parts.push({ mi, i, pos: new Float32Array(p.pos), nor: new Float32Array(p.nor), idx: new Uint32Array(p.idx) });
    nBytes += p.pos.length * 4 * 2 + p.idx.length * 4;
  }));
  const buf = new ArrayBuffer(nBytes), bufferViews = [], accessors = [], meshes = [{ primitives: [] }, { primitives: [] }]; let off = 0;
  const put = (arr, target) => {
    new (arr.constructor)(buf, off, arr.length).set(arr);
    bufferViews.push({ buffer: 0, byteOffset: off, byteLength: arr.byteLength, target }); off += arr.byteLength;
    return bufferViews.length - 1;
  };
  for (const q of parts) {
    const mn = [Infinity, Infinity, Infinity], mx = [-Infinity, -Infinity, -Infinity];
    for (let k = 0; k < q.pos.length; k += 3) for (let a = 0; a < 3; a++) { mn[a] = Math.min(mn[a], q.pos[k + a]); mx[a] = Math.max(mx[a], q.pos[k + a]); }
    const bp = put(q.pos, 34962), bn = put(q.nor, 34962), bi = put(q.idx, 34963);
    accessors.push({ bufferView: bp, componentType: 5126, count: q.pos.length / 3, type: "VEC3", min: mn, max: mx });
    accessors.push({ bufferView: bn, componentType: 5126, count: q.nor.length / 3, type: "VEC3" });
    accessors.push({ bufferView: bi, componentType: 5125, count: q.idx.length, type: "SCALAR" });
    const a = accessors.length - 3;
    meshes[q.mi].primitives.push({ attributes: { POSITION: a, NORMAL: a + 1 }, indices: a + 2, material: q.i, mode: 4 });
  }
  let bin = ""; const u8 = new Uint8Array(buf);
  for (let k = 0; k < u8.length; k += 0x8000) bin += String.fromCharCode.apply(null, u8.subarray(k, k + 0x8000));
  const rotors = [[1, 1], [1, -1], [-1, 1], [-1, -1]].map(([sx, sz], i) => ({ name: `rotor${i}`, mesh: 1, translation: [sx * D, ROTOR_Y, sz * D] }));
  return {
    asset: { version: "2.0", generator: "swarm-utm" },
    scene: 0, scenes: [{ nodes: [0] }],
    // the root is lifted so that the skid bottoms sit on the entity's position (where a vehicle rests on its pad)
    nodes: [{ name: "quadrotor", children: [1, 2, 3, 4, 5], translation: [0, 0.078, 0] }, { name: "airframe", mesh: 0 }, ...rotors],
    meshes,
    materials: mats.map((m, i) => ({ pbrMetallicRoughness: m, doubleSided: true, alphaMode: i === 2 ? "BLEND" : "OPAQUE" })),
    buffers: [{ byteLength: nBytes, uri: "data:application/octet-stream;base64," + btoa(bin) }], bufferViews, accessors,
  };
}
// QUAD-END
const quadUrl = (rgb) => URL.createObjectURL(new Blob([JSON.stringify(quadrotorGltf(rgb))], { type: "model/gltf+json" }));

// ------------------------------------------------------------------ vehicles
const OK = C.Color.fromCssColorString("#2ee59d"), NC = C.Color.fromCssColorString("#ff5a4f");
const MODEL_OK = quadUrl([0.18, 0.9, 0.62]), MODEL_NC = quadUrl([1.0, 0.35, 0.31]);
function vehicle(id) {
  let s = veh.get(id);
  if (s) return s;
  s = { id, cart: null, target: null, yaw: null, heading: 0, pitch: 0, roll: 0, spin: 0, lean: null, v: null, tf: null, acc: [0, 0, 0], ok: true, trail: [], lastTrail: null, pred: [] };
  const pos = new C.CallbackProperty(() => s.cart, false);
  // s.heading is a compass bearing (0 = north); the entity's forward axis is +x = east at heading 0, so turn by -90 degrees
  const orient = new C.CallbackProperty(() => s.cart
    ? C.Transforms.headingPitchRollQuaternion(s.cart, new C.HeadingPitchRoll(s.heading - Math.PI / 2 + noseYaw, tiltOn ? s.pitch : 0, tiltOn ? s.roll : 0))
    : undefined, false);
  // spinning rotors: neighbouring rotors turn in opposite directions, as on a real quadrotor
  const spinAxis = SPIN_AXIS;
  const nodeTr = {};
  for (let i = 0; i < 4; i++) {
    nodeTr[`rotor${i}`] = new C.NodeTransformationProperty({
      rotation: new C.CallbackProperty(() => C.Quaternion.fromAxisAngle(spinAxis, (i === 0 || i === 3 ? 1 : -1) * s.spin), false) });
  }
  const scale = new C.CallbackProperty(() => droneSize / 0.8, false);       // the model is 0.8 units across its rotors
  s.models = [[MODEL_OK, true], [MODEL_NC, false]].map(([uri, ok]) => viewer.entities.add({
    position: pos, orientation: orient,
    model: { uri, scale, show: new C.CallbackProperty(() => droneModel && s.ok === ok, false), shadows: C.ShadowMode.DISABLED,
             nodeTransformations: nodeTr },
  }));
  s.ent = viewer.entities.add({
    position: pos,
    orientation: new C.CallbackProperty(() => s.cart
      ? C.Transforms.headingPitchRollQuaternion(s.cart, new C.HeadingPitchRoll(s.heading, 0, 0)) : undefined, false),
    box: { show: new C.CallbackProperty(() => !droneModel, false),
           dimensions: new C.CallbackProperty(() => new C.Cartesian3(droneSize, droneSize, droneSize * 0.3), false),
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
// In drone view (FPV) the camera sits inside the followed drone, so its own box, label and trail would fill the screen: hide them.
let present = new Set();
function syncVisibility() {
  for (const [id, s] of veh) {
    const hideSelf = camMode === "fpv" && id === camFollow;
    s.ent.show = present.has(id) && !hideSelf;
    for (const m of s.models) m.show = s.ent.show;
    s.predEnt.show = present.has(id);
  }
}
function onFrame(m) {
  for (const v of m.veh) {
    const s = vehicle(v.id);
    s.target = toWorld(v.p);
    if (!s.cart) s.cart = C.Cartesian3.clone(s.target);
    if (v.yaw !== null) s.yaw = v.yaw;
    s.ok = v.ok;
    s.spin += SPIN_PER_FRAME;
    // lean: the autopilot's own thrust direction when the run has it (PX4), else what the acceleration implies
    let L = v.lean || null;
    if (!L) {
      if (s.v && m.t > s.tf) {
        const dt = m.t - s.tf, k = Math.min(1, dt / 0.8);
        for (let a = 0; a < 3; a++) s.acc[a] += k * ((v.v[a] - s.v[a]) / dt - s.acc[a]);
      }
      L = [s.acc[0], s.acc[1], s.acc[2] + G];
    }
    s.v = v.v; s.tf = m.t;
    const n = Math.hypot(L[0], L[1], L[2]) || 1, e = L[0] / n, nn = L[1] / n, u = Math.max(0.2, L[2] / n);
    const sh = Math.sin(s.heading), ch = Math.cos(s.heading);        // forward (east, north) = (sin, cos) of the compass bearing
    const wantPitch = -Math.atan2(e * sh + nn * ch, u), wantRoll = Math.atan2(e * ch - nn * sh, u);
    const lim = C.Math.toRadians(60);
    s.pitch += (Math.max(-lim, Math.min(lim, wantPitch)) - s.pitch) * 0.5;
    s.roll += (Math.max(-lim, Math.min(lim, wantRoll)) - s.roll) * 0.5;
    s.speed = Math.hypot(v.v[0], v.v[1]);
    s.alt = v.p[2];
    if (!s.lastTrail || C.Cartesian3.distance(s.lastTrail, s.target) > 3) {
      s.trail.push(C.Cartesian3.clone(s.target)); s.lastTrail = s.target;
      if (s.trail.length > 400) s.trail.shift();
    }
  }
  const ids = new Set(m.veh.map((v) => v.id));
  present = ids; syncVisibility();
  if (m.pred) {
    const hs = Object.keys(m.pred).sort((a, b) => a - b);
    for (const v of m.veh) {
      const pts = [toWorld(v.p)];
      for (const h of hs) { const p = m.pred[h][String(v.id)]; if (p) pts.push(toWorld(p)); }
      vehicle(v.id).pred = pts;
    }
  }
  lastT = m.t; updateLos();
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
  const k = recording ? 1 : 1 - Math.exp(-dt * 14), kh = recording ? 1 : 1 - Math.exp(-dt * 4);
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
  camMode = mode; syncVisibility(); scene.requestRender();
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
      ready = true; populateGis();
      $("recbox").style.display = m.mode === "replay" && cfg.recording ? "" : "none";
      $("rt0").value = m.span[0].toFixed(0); $("rt1").value = m.span[1].toFixed(0);
    } else if (m.type === "layers") { gisSets.set(m.name, m); if (ready) populateGis(); }
    else if (m.type === "frame" && enu0) {
      onFrame(m);
      frameWaiters = frameWaiters.filter((w) => { if (Math.abs(m.t - w.t) < 0.02) { w.res(m); return false; } return true; });
    }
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
$("veh").onchange = () => { camFollow = Number($("veh").value); syncVisibility(); scene.requestRender(); };
$("layers").onchange = () => setLayers($("layers").value);
$("quality").onchange = applyQuality;
$("dsize").onchange = () => { droneSize = Number($("dsize").value) || 6; scene.requestRender(); };
$("dtilt").onchange = () => { tiltOn = $("dtilt").checked; scene.requestRender(); };
$("dmodel").onchange = () => { droneModel = $("dmodel").checked; scene.requestRender(); };
$("goff").onchange = () => { offset = Number($("goff").value) || 0; if (hello) { buildStatic(); rebuildGis(); } };
$("boxes").onchange = () => { if (!$("boxes").checked) boxEnts.forEach((e) => { e.show = false; }); };
$("align").onclick = async () => {
  if (!hello || !scene.sampleHeightSupported) { say("Aligning needs the photorealistic tiles to be loaded."); return; }
  const h = hello.hubs[0]; if (!h) return;
  const c = localToCarto(h.x, h.y);
  try {
    const [r] = await scene.sampleHeightMostDetailed([new C.Cartographic(c.longitude, c.latitude)]);
    if (r.height === undefined) { say("No tile height at the first hub yet; move the camera closer and retry."); return; }
    offset += r.height - groundAt(h.x, h.y) + h.z; $("goff").value = offset.toFixed(1); buildStatic(); rebuildGis();
    say(`Ground aligned to the tiles at ${h.name} (offset ${offset.toFixed(1)} m). Check it visually: a roof or tree can skew it.`);
  } catch (e) { say(`Align failed: ${e.message || e}`); }
};

// ------------------------------------------------------------------ GIS layers (--gis)
const ringPos = (ring) => ring.map(([x, y]) => { const c = localToCarto(x, y); return C.Cartesian3.fromRadians(c.longitude, c.latitude, 0); });
const seq = (hue, v, vmax, alpha) => C.Color.fromHsl(hue, 0.9, 0.86 - 0.5 * Math.min(1, Math.max(0, v / (vmax || 1))), alpha);
const HOT = { hot99: ["#b2182b", "hot spot 99 %"], hot95: ["#ef6548", "hot spot 95 %"], hot90: ["#fdb863", "hot spot 90 %"] };
const METRICS = { los_all: "loss of separation, all", los_enroute: "loss of separation, en-route",
  los_terminal: "loss of separation, terminal", traffic_s: "traffic (flight-seconds)", delay_idw_s: "ground delay (s, IDW)",
  hot: "hot spots (Gi*, all LoS)" };
const TERM = "#ffb000", ENR = "#ff2d95", CORR = "#19c3d6";
function clearGis() {
  for (const k of Object.keys(gisEnts)) { gisEnts[k].forEach((e) => viewer.entities.remove(e)); gisEnts[k] = []; }
  if (losPoints) { scene.primitives.remove(losPoints); losPoints = null; losPrims = []; }
}
function populateGis() {
  if (!gisSets.size) return;
  $("gisbox").style.display = "";
  const sel = $("gisset"); sel.innerHTML = "";
  for (const n of gisSets.keys()) { const o = document.createElement("option"); o.value = n; o.textContent = n; sel.appendChild(o); }
  if (!$("g_metric").options.length) for (const [k, v] of Object.entries(METRICS)) { const o = document.createElement("option"); o.value = k; o.textContent = v; $("g_metric").appendChild(o); }
  rebuildGis();
}
function rebuildGis() {
  clearGis();
  const L = gisSets.get($("gisset").value);
  if (!L || !enu0) return;
  const lines = [`<b>${L.name}</b>`];
  const sw = (c) => `<span style="display:inline-block;width:10px;height:10px;background:${c};margin-right:5px;border:1px solid #fff4"></span>`;
  if ($("g_cells").checked) {
    const m = $("g_metric").value;
    if (m === "hot") {
      const counts = {};
      for (const c of L.cells) { const k = c.los_all_class; if (!HOT[k]) continue; counts[k] = (counts[k] || 0) + 1;
        gisEnts.cells.push(viewer.entities.add({ polygon: { hierarchy: new C.PolygonHierarchy(ringPos(c.ring)),
          material: C.Color.fromCssColorString(HOT[k][0]).withAlpha(0.6), classificationType: C.ClassificationType.BOTH } })); }
      lines.push("50 m cells, Gi* hot spots (5 % false-discovery control): " + (Object.entries(counts).map(([k, n]) => `${sw(HOT[k][0])}${HOT[k][1]}: ${n}`).join(" ") || "none"));
    } else {
      const vmax = Math.max(...L.cells.map((c) => c[m] || 0));
      for (const c of L.cells) { const v = c[m] || 0; if (v <= 0) continue;
        gisEnts.cells.push(viewer.entities.add({ polygon: { hierarchy: new C.PolygonHierarchy(ringPos(c.ring)),
          material: seq(0.74, v, vmax, 0.6), classificationType: C.ClassificationType.BOTH } })); }
      lines.push(`50 m cells, ${METRICS[m]}: ${sw(seq(0.74, 0, 1, 1).toCssColorString())}0 ... ${sw(seq(0.74, 1, 1, 1).toCssColorString())}${vmax.toFixed(0)}`);
    }
  }
  if ($("g_bld").checked) {
    const nmax = Math.max(...L.buildings.map((b) => b.n));
    for (const b of L.buildings) {
      const g = groundAt(...b.ring[0]);
      gisEnts.bld.push(viewer.entities.add({ polygon: { hierarchy: new C.PolygonHierarchy(ringPos(b.ring)), height: g,
        extrudedHeight: g + b.h, material: seq(0.07, b.n, nmax, 0.62) } }));
    }
    lines.push(`building exposure, flights within 50 m: ${sw(seq(0.07, 0, 1, 1).toCssColorString())}1 ... ${sw(seq(0.07, 1, 1, 1).toCssColorString())}${nmax} (${L.buildings.length} buildings; heights are the sim's)`);
  }
  if ($("g_corr").checked) {
    for (const p of L.corridor) {
      gisEnts.corr.push(viewer.entities.add({ polygon: { hierarchy: new C.PolygonHierarchy(ringPos(p.ring), p.holes.map((h) => new C.PolygonHierarchy(ringPos(h)))),
        material: C.Color.fromCssColorString(CORR).withAlpha(0.22), classificationType: C.ClassificationType.BOTH } }));
    }
    lines.push(`${sw(CORR)}flown-corridor footprint (20 m)`);
  }
  if ($("g_rings").checked) {
    for (const r of L.rings) {
      gisEnts.rings.push(viewer.entities.add({ polyline: { positions: ringPos(r.ring.concat([r.ring[0]])), width: 2, clampToGround: true,
        classificationType: C.ClassificationType.BOTH, material: C.Color.WHITE.withAlpha(0.9) } }));
    }
    lines.push("white rings: hub buffers 40 / 100 / 250 m");
  }
  if ($("g_los").checked) {
    losPoints = scene.primitives.add(new C.PointPrimitiveCollection());
    losPrims = L.los.map((e) => ({ e, pt: losPoints.add({ position: toWorld(e.p), pixelSize: 6 + 8 * Math.max(0, 30 - e.d) / 30,
      color: C.Color.fromCssColorString(e.terminal ? TERM : ENR), outlineColor: C.Color.WHITE, outlineWidth: 1,
      disableDepthTestDistance: Number.POSITIVE_INFINITY }) }));
    const nt = L.los.filter((e) => e.terminal).length;
    lines.push(`loss-of-separation events (bigger = closer): ${sw(TERM)}terminal ${nt}  ${sw(ENR)}en-route ${L.los.length - nt}`);
    updateLos();
  }
  $("legend").innerHTML = lines.length > 1 ? lines.join("<br>") : "";
  $("legendbox").style.display = lines.length > 1 ? "" : "none";
}
function updateLos() {
  const byTime = $("g_lostime").checked;
  for (const { e, pt } of losPrims) pt.show = !byTime || e.t0 <= lastT;
}
["gisset", "g_cells", "g_metric", "g_bld", "g_los", "g_corr", "g_rings"].forEach((id) => { $(id).onchange = rebuildGis; });
$("g_lostime").onchange = updateLos;

// ------------------------------------------------------------------ recording (frame by frame on the replay clock)
function applySize(sz) {
  const el = $("cesiumContainer");
  if (sz === "window") { el.style.width = "100%"; el.style.height = "100%"; }
  else { const [w, h] = sz.split("x"); el.style.width = `${w}px`; el.style.height = `${h}px`; }
  viewer.resize();
}
function waitFrame(t, ms = 10000) {
  return new Promise((res, rej) => {
    const w = { t, res };
    frameWaiters.push(w);
    setTimeout(() => { const i = frameWaiters.indexOf(w); if (i >= 0) { frameWaiters.splice(i, 1); rej(new Error(`no frame at t=${t}`)); } }, ms);
  });
}
const idle = (t) => !t || !t.show || t.tilesLoaded || (t.statistics.numberOfPendingRequests === 0 && t.statistics.numberOfTilesProcessing === 0);
const lastSettle = { capped: false, pend: 0, proc: 0 };
async function settle(maxMs) {
  const t0 = performance.now(); await sleep(60);
  lastSettle.capped = false;
  while (true) {
    if (idle(google) && idle(osm) && (!scene.globe.show || scene.globe.tilesLoaded)) break;
    if (performance.now() - t0 >= maxMs) { lastSettle.capped = true; break; }
    scene.requestRender();                           // in request-render mode tiles only progress on a render
    await sleep(60);
  }
  const st = (t) => (t && t.show ? t.statistics : null), g = st(google), o = st(osm);
  lastSettle.pend = (g ? g.numberOfPendingRequests : 0) + (o ? o.numberOfPendingRequests : 0);
  lastSettle.proc = (g ? g.numberOfTilesProcessing : 0) + (o ? o.numberOfTilesProcessing : 0);
  await sleep(40);
  return performance.now() - t0;
}
function creditsLine() {
  const txt = (viewer.cesiumWidget.creditContainer.innerText || "").replace(/\s+/g, " ").trim();
  return `${google && google.show ? "Google | " : ""}${txt} | Cesium | Map data (c) OpenStreetMap contributors`;
}
const gt = { render: 0, copy: 0, burn: 0, enc: 0, bytes: 0, blankRetries: 0, blankGaveUp: 0 };
function gpuName() {
  try {
    const gl = scene.context._gl, ext = gl.getExtension("WEBGL_debug_renderer_info");
    return ext ? gl.getParameter(ext.UNMASKED_RENDERER_WEBGL) : "unknown";
  } catch (e) { return "unknown"; }
}
const SOFTWARE_GPU = /basic render|swiftshader|llvmpipe|softpipe|software/i;
// Why the GPU can't be used right now, or "" if it looks fine. Brave may hide the name ("Brave"/"unknown"); that is not treated as a problem.
function gpuProblem() {
  try { if (scene.context._gl.isContextLost()) return "the WebGL context was lost (the GPU was reset, often from running out of GPU memory)"; } catch (e) { /* ignore */ }
  const name = gpuName();
  return SOFTWARE_GPU.test(name) ? `the browser is drawing on the CPU (${name}), not the NVIDIA GPU` : "";
}
// true when the canvas copy is (nearly) all black: a frame the browser did not draw
function isBlank(img) {
  const probe = document.createElement("canvas"); probe.width = 32; probe.height = 18;
  const c = probe.getContext("2d", { willReadFrequently: true }); c.drawImage(img, 0, 0, 32, 18);
  const d = c.getImageData(0, 0, 32, 18).data; let mx = 0;
  for (let i = 0; i < d.length; i += 4) mx = Math.max(mx, d[i], d[i + 1], d[i + 2]);
  return mx < 6;
}
async function grab(burn, t, jpg) {
  let a = performance.now();
  const cv = scene.canvas, out = document.createElement("canvas");
  out.width = cv.width; out.height = cv.height;
  const ctx = out.getContext("2d");
  for (let tries = 0; ; tries++) {
    // In request-render mode viewer.render() draws nothing unless a render was requested since the last one, and the browser
    // clears an undrawn WebGL canvas: that gave an all-black frame whenever the page's own loop had just used up the request.
    scene.requestRender();
    viewer.render();
    scene.context._gl.finish();                      // wait for the GPU so the render time is real
    ctx.clearRect(0, 0, out.width, out.height); ctx.drawImage(cv, 0, 0);
    if (!isBlank(out) || tries >= 4) { if (tries >= 4) gt.blankGaveUp++; break; }
    gt.blankRetries++;
    await sleep(120);
  }
  gt.render += performance.now() - a; a = performance.now();
  gt.copy += performance.now() - a; a = performance.now();
  if (burn) {
    const fs = Math.max(11, Math.round(out.height / 60));
    ctx.font = `${fs}px sans-serif`;
    ctx.fillStyle = "rgba(0,0,0,.55)"; ctx.fillRect(0, out.height - fs * 1.7, out.width, fs * 1.7);
    ctx.fillStyle = "#fff"; ctx.textBaseline = "middle";
    ctx.fillText(creditsLine().slice(0, 400), fs * 0.6, out.height - fs * 0.85);
    ctx.fillStyle = "rgba(0,0,0,.55)"; ctx.fillRect(0, 0, fs * 9, fs * 1.8);
    ctx.fillStyle = "#fff"; ctx.fillText(`t = ${t.toFixed(1)} s`, fs * 0.6, fs * 0.9);
  }
  gt.burn += performance.now() - a; a = performance.now();
  const blob = await new Promise((r) => (jpg ? out.toBlob(r, "image/jpeg", 0.93) : out.toBlob(r, "image/png")));
  gt.enc += performance.now() - a; gt.bytes += blob.size;
  return blob;
}
const post = (path, body) => fetch(path, { method: "POST", headers: { "X-Rec-Key": cfg.recKey, "Content-Type": body ? body.type : "application/json" }, body: body || "{}" }).then((r) => r.json());
async function record() {
  if (recording) return;
  const fps = Number($("rfps").value) || 15, rate = Number($("rrate").value) || 1, burn = $("rburn").checked;
  const jpg = $("rfmt").value === "jpg", wait = (Number($("rwait").value) || 6) * 1000;
  const [a, b] = hello.span, t0 = Math.max(a, Number($("rt0").value)), t1 = Math.min(b, Number($("rt1").value));
  if (!(t1 > t0)) { say("Record: the end time must be after the start time."); return; }
  const n = Math.floor((t1 - t0) * fps / rate) + 1;
  const bad = gpuProblem();
  if (bad) {
    say(`Recording not started: ${bad}.\nA recording on the CPU would take hours. Quit the browser completely (check the system tray), reopen it, and check brave://gpu or chrome://gpu: WebGL must say "Hardware accelerated".`);
    return;
  }
  recording = true; stopRec = false; $("rec").textContent = "Stop";
  const saved = [viewer.useBrowserRecommendedResolution, viewer.resolutionScale, scene.requestRenderMode, scene.maximumRenderTimeChange];
  viewer.useBrowserRecommendedResolution = false; viewer.resolutionScale = 1;
  scene.requestRenderMode = true; scene.maximumRenderTimeChange = Infinity;   // render only when asked: the page stays responsive
  applySize($("rsize").value);
  // Windows display scaling (e.g. 125%) multiplies the canvas: a 1280x720 box became 1600x900. Cancel it so the frames are exactly the chosen size.
  if ($("rsize").value !== "window") { viewer.resolutionScale = 1 / (window.devicePixelRatio || 1); viewer.resize(); }
  send({ cmd: "pause" });
  try {
    const s = await post("/rec/start");
    if (s.error) throw new Error(s.error);
    if ($("rwarm").checked) {                       // pass 1: fly the camera through the clip once, no capture, to fill the tile cache
      const step = 0.75;                            // sim seconds between preload stops (the camera must pass near every spot)
      const nw = Math.max(1, Math.ceil((t1 - t0) / step)) + 1;
      for (let i = 0; i < nw && !stopRec; i++) {
        const t = Math.min(t1, t0 + i * step);
        const w = waitFrame(t); send({ cmd: "seek", t }); await w; scene.requestRender();
        await settle(wait * 2);
        say(`Loading tiles along the path ${i + 1}/${nw} (once; the recording itself is faster after this)`);
      }
    }
    let k = 0;
    const acc = { seek: 0, tiles: 0, grab: 0, up: 0 };
    let capped = 0;
    for (const key in gt) gt[key] = 0;
    const info = `GPU: ${gpuName()}; canvas ${scene.canvas.width}x${scene.canvas.height}; ${jpg ? "jpg" : "png"}`;
    const start = performance.now();
    let abortMsg = "";
    for (; k < n && !stopRec; k++) {
      if (k % 10 === 0 && k > 0) {                  // re-check now and then: the browser can fall back to the CPU mid-run
        const p = gpuProblem();
        if (p) { abortMsg = `Stopped early at frame ${k} of ${n}: ${p}. The frames so far are saved.`; break; }
      }
      const t = t0 + k * rate / fps;
      let a = performance.now();
      const w = waitFrame(t); send({ cmd: "seek", t }); await w; scene.requestRender(); acc.seek += performance.now() - a;
      acc.tiles += await settle(wait); if (lastSettle.capped) capped++;
      a = performance.now(); const blob = await grab(burn, t, jpg); acc.grab += performance.now() - a;
      a = performance.now(); const r = await post(`/rec/frame?s=${s.session}&n=${k + 1}`, blob); acc.up += performance.now() - a;
      if (r.error) throw new Error(r.error);
      const per = (performance.now() - start) / (k + 1) / 1000, m = (x) => (x / (k + 1) / 1000).toFixed(1);
      say(`Recording ${k + 1}/${n} (t = ${t.toFixed(1)} s): ${per.toFixed(1)} s per frame `
        + `(seek ${m(acc.seek)}, tiles ${m(acc.tiles)}, render+encode ${m(acc.grab)}, upload ${m(acc.up)}); about ${Math.ceil(per * (n - k - 1) / 60)} min to go\n`
        + `Render ${m(gt.render)}, copy ${m(gt.copy)}, burn-in ${m(gt.burn)}, encode ${m(gt.enc)} s; frame ${(gt.bytes / (k + 1) / 1024).toFixed(0)} KB\n${info}\n`
        + `Blank frames re-rendered: ${gt.blankRetries}${gt.blankGaveUp ? `, still blank after 4 tries: ${gt.blankGaveUp}` : ""}\n`
        + `Tile wait ran out on ${capped} of ${k + 1} frames (last: ${lastSettle.pend} requests pending, ${lastSettle.proc} tiles processing)`);
    }
    const f = await post(`/rec/finish?s=${s.session}&fps=${fps}`);
    say(`${abortMsg ? abortMsg + "\n" : ""}Saved ${f.frames} frames to ${f.dir}\n${f.mp4 ? "Video: " + f.mp4 : f.note}`);
  } catch (e) {
    say(`Recording stopped: ${e.message || e}`);
  } finally {
    recording = false; $("rec").textContent = "Record";
    viewer.useBrowserRecommendedResolution = saved[0]; viewer.resolutionScale = saved[1];
    scene.requestRenderMode = saved[2]; scene.maximumRenderTimeChange = saved[3]; applySize("window");
    applyQuality(); viewer.resize(); scene.requestRender();   // repaint at once so no stale or blank strip is left
  }
}
$("rec").onclick = () => { if (recording) stopRec = true; else record(); };

connect();
