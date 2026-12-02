// The Orbit tab: THEOS-2 over a 3D Earth in real time.
//
// Earth-fixed frame: the globe stays put and the sun goes round it (the
// subsolar point from the UTC clock), so day, night and the city lights are
// where they are now. THEOS-2 comes from SGP4 every second
// (src-tauri/src/aocs.rs, the TLE of the Fly tab's THEOS-2 pass), drawn
// between its two seconds so it moves smoothly; its path from half an orbit
// back to one ahead, the TT&C station with the ground circles THEOS-2 has to
// be inside to be seen (0°) and for a pass (50°), and the line of sight
// while it is above the station's horizon.
//
// Textures: NASA Blue Marble / Black Marble (public domain), from three.js's
// examples, bundled: the page's CSP loads nothing from outside.
import * as THREE from "three";
import { OrbitControls } from "three/examples/jsm/controls/OrbitControls.js";
import { invoke } from "@tauri-apps/api/core";
import { $, fmt } from "../core/dom";
import { tle, type Pass } from "../nodes/pass";
import { setupAttitudePreview, showAttitudePreview } from "./attitude-preview";
import dayUrl from "../assets/earth/day.jpg";
import nightUrl from "../assets/earth/night.jpg";
import oceanUrl from "../assets/earth/ocean.jpg";
import cloudsUrl from "../assets/earth/clouds.jpg";

const RE_KM = 6371; // the globe is a sphere of radius 1
const GS = { lat: 13.101491536209627, lon: 100.9302021144367 }; // aocs.rs GS_*
const MIN_EL_DEG = 50; // aocs.rs MIN_ELEVATION_DEG
const ALT_KM = 630; // for the ground circles only
const PERIOD_S = 5831;
const TRACK_STEP_S = 20;
const PAST_STEPS = Math.round(PERIOD_S / 2 / TRACK_STEP_S);
const REFRESH_MS = 60_000;
const D = Math.PI / 180;

type Where = { elevation: number; range_km: number; lat: number; lon: number; alt_km: number };
type Position = { t: number; points: Where[] };
const endOfPass = (pass: Pass) => pass.samples[pass.samples.length - 1]?.t ?? pass.los;

/** lat, lon in degrees, r in Earth radii; three.js's sphere puts lon 0 at +x, north at +y */
const at = (lat: number, lon: number, r = 1) =>
  new THREE.Vector3(r * Math.cos(lat * D) * Math.cos(lon * D), r * Math.sin(lat * D), -r * Math.cos(lat * D) * Math.sin(lon * D));
const place = (w: Where) => at(w.lat, w.lon, 1 + w.alt_km / RE_KM);

/** The direction of the sun, Earth-fixed (Astronomical Almanac low-precision, ~0.01°) */
function sunDir(ms: number): THREE.Vector3 {
  const n = ms / 86400e3 - 10957.5; // days since J2000
  const g = (357.528 + 0.9856003 * n) * D;
  const lambda = (280.46 + 0.9856474 * n + 1.915 * Math.sin(g) + 0.02 * Math.sin(2 * g)) * D;
  const eps = (23.439 - 4e-7 * n) * D;
  const ra = Math.atan2(Math.cos(eps) * Math.sin(lambda), Math.cos(lambda));
  const dec = Math.asin(Math.sin(eps) * Math.sin(lambda));
  const gmst = (280.46061837 + 360.98564736629 * n) * D;
  return at(dec / D, (ra - gmst) / D);
}

/** The small circle `angle` degrees round lat, lon, just above the ground */
function groundCircle(lat: number, lon: number, angle: number, color: number, opacity: number) {
  const c = at(lat, lon), east = new THREE.Vector3(0, 1, 0).cross(c).normalize(), north = c.clone().cross(east);
  const points = Array.from({ length: 129 }, (_, k) => {
    const a = (k / 128) * 2 * Math.PI;
    return c.clone().multiplyScalar(Math.cos(angle * D))
      .addScaledVector(east, Math.sin(angle * D) * Math.cos(a))
      .addScaledVector(north, Math.sin(angle * D) * Math.sin(a))
      .multiplyScalar(1.002);
  });
  return new THREE.Line(new THREE.BufferGeometry().setFromPoints(points),
    new THREE.LineBasicMaterial({ color, transparent: true, opacity }));
}

/** Earth-centre angle from the station out to where THEOS-2 is seen at `el` degrees */
const reach = (el: number) => 90 - el - Math.asin((RE_KM * Math.cos(el * D)) / (RE_KM + ALT_KM)) / D;

/** A soft round dot, for the satellite and the station */
function dot(color: string, px: number) {
  const canvas = document.createElement("canvas");
  canvas.width = canvas.height = 64;
  const g = canvas.getContext("2d")!;
  const grad = g.createRadialGradient(32, 32, 0, 32, 32, 32);
  grad.addColorStop(0, "#fff");
  grad.addColorStop(0.25, color);
  grad.addColorStop(1, "rgba(0,0,0,0)");
  g.fillStyle = grad;
  g.fillRect(0, 0, 64, 64);
  const sprite = new THREE.Sprite(new THREE.SpriteMaterial({ map: new THREE.CanvasTexture(canvas), depthWrite: false, sizeAttenuation: false }));
  sprite.scale.setScalar(px / 900);
  return sprite;
}

const EARTH_VERTEX = /* glsl */ `
  varying vec2 vUv; varying vec3 vNormal; varying vec3 vPos;
  void main() {
    vUv = uv;
    vNormal = normalize(mat3(modelMatrix) * normal);
    vPos = (modelMatrix * vec4(position, 1.0)).xyz;
    gl_Position = projectionMatrix * viewMatrix * vec4(vPos, 1.0);
  }`;

const EARTH_FRAGMENT = /* glsl */ `
  uniform sampler2D day, night, ocean, clouds;
  uniform vec3 sun;
  varying vec2 vUv; varying vec3 vNormal; varying vec3 vPos;
  void main() {
    vec3 n = normalize(vNormal);
    vec3 v = normalize(cameraPosition - vPos);
    float l = dot(n, sun);
    float daylight = smoothstep(-0.1, 0.15, l);
    float cloud = texture2D(clouds, vUv).r;
    vec3 ground = texture2D(day, vUv).rgb * (0.08 + 1.05 * max(l, 0.0));
    vec3 sunlit = mix(ground, vec3(max(l, 0.0) * 1.05 + 0.03), cloud * 0.85);
    float glint = pow(max(dot(n, normalize(sun + v)), 0.0), 60.0) * texture2D(ocean, vUv).r * (1.0 - cloud);
    sunlit += vec3(1.0, 0.95, 0.85) * glint * 0.7;
    vec3 lights = pow(texture2D(night, vUv).rgb, vec3(1.4)) * vec3(1.6, 1.25, 0.8) * (1.0 - cloud * 0.9);
    vec3 dusk = vec3(1.0, 0.45, 0.15) * 0.05 * (1.0 - abs(l) * 6.0) * step(abs(l), 0.17) * (1.0 - cloud);
    vec3 color = mix(lights + vec3(0.004, 0.008, 0.02), sunlit, daylight) + dusk;
    float rim = pow(1.0 - max(dot(n, v), 0.0), 3.0);
    color += vec3(0.3, 0.6, 1.0) * rim * 0.7 * smoothstep(-0.25, 0.4, l);
    gl_FragColor = vec4(color, 1.0);
  }`;

const HALO_VERTEX = /* glsl */ `
  varying vec3 vNormal; varying vec3 vWorld;
  void main() {
    vNormal = normalize(normalMatrix * normal);
    vWorld = normalize(mat3(modelMatrix) * normal);
    gl_Position = projectionMatrix * modelViewMatrix * vec4(position, 1.0);
  }`;

const HALO_FRAGMENT = /* glsl */ `
  uniform vec3 sun;
  varying vec3 vNormal; varying vec3 vWorld;
  void main() {
    float edge = pow(clamp(0.62 - dot(vNormal, vec3(0.0, 0.0, 1.0)), 0.0, 1.0), 4.0);
    float lit = 0.2 + 0.8 * smoothstep(-0.35, 0.35, dot(vWorld, sun));
    gl_FragColor = vec4(vec3(0.35, 0.62, 1.0) * edge * lit * 2.2, 1.0);
  }`;

type Scene = {
  renderer: THREE.WebGLRenderer;
  camera: THREE.PerspectiveCamera;
  controls: OrbitControls;
  scene: THREE.Scene;
  sun: THREE.Vector3;
  sat: THREE.Sprite;
  liveTracks: THREE.Group;
  past: THREE.Line;
  ahead: THREE.Line;
  ground: THREE.Line;
  sight: THREE.Line;
};

let s: Scene | null = null;
let shown = false;
let frame = 0;
type OrbitData = {
  input: string;
  tle: ReturnType<typeof tle>;
  position?: Position;
  positionError?: string;
  positionRequested?: number;
  trackRetryAt: number;
  passRetryAt: number;
  pass?: Pass;
  recovery?: Pass;
  passError?: string;
};
let orbit: OrbitData | undefined;
let referenceOrbit: { epoch: number; points: Where[] } | undefined;
let referenceReady: Promise<void> | undefined;
let showingReplay = false;
let lastSat: THREE.Vector3 | null = null;
let snap = true; // Follow turned on: put the camera over THEOS-2 first

function build(): Scene {
  THREE.ColorManagement.enabled = false; // the shaders work in the textures' own sRGB
  const host = $("globe");
  const renderer = new THREE.WebGLRenderer({ antialias: true });
  renderer.outputColorSpace = THREE.LinearSRGBColorSpace;
  renderer.setPixelRatio(Math.min(devicePixelRatio, 2));
  host.prepend(renderer.domElement);

  const scene = new THREE.Scene();
  scene.background = new THREE.Color(0x02040a);
  const camera = new THREE.PerspectiveCamera(40, 1, 0.01, 200);
  camera.position.copy(at(GS.lat, GS.lon, 3.6));
  const controls = new OrbitControls(camera, renderer.domElement);
  controls.enableDamping = true;
  controls.enablePan = false;
  controls.minDistance = 1.25;
  controls.maxDistance = 12;
  controls.rotateSpeed = 0.5;

  const sun = new THREE.Vector3(1, 0, 0);
  const load = (url: string) => {
    const t = new THREE.TextureLoader().load(url);
    t.anisotropy = renderer.capabilities.getMaxAnisotropy();
    return t;
  };
  const uniforms = { day: { value: load(dayUrl) }, night: { value: load(nightUrl) }, ocean: { value: load(oceanUrl) },
    clouds: { value: load(cloudsUrl) }, sun: { value: sun } };
  scene.add(new THREE.Mesh(new THREE.SphereGeometry(1, 128, 64),
    new THREE.ShaderMaterial({ uniforms, vertexShader: EARTH_VERTEX, fragmentShader: EARTH_FRAGMENT })));
  scene.add(new THREE.Mesh(new THREE.SphereGeometry(1.06, 96, 48), new THREE.ShaderMaterial({
    uniforms: { sun: uniforms.sun }, vertexShader: HALO_VERTEX, fragmentShader: HALO_FRAGMENT,
    side: THREE.BackSide, blending: THREE.AdditiveBlending, transparent: true, depthWrite: false,
  })));

  // stars, fixed, on a far sphere
  const stars = new Float32Array(3 * 3000), shade = new Float32Array(3 * 3000);
  for (let k = 0; k < 3000; k++) {
    const v = new THREE.Vector3().randomDirection().multiplyScalar(90);
    stars.set([v.x, v.y, v.z], 3 * k);
    const b = 0.25 + 0.75 * Math.random() ** 3;
    shade.set([b, b, b * (0.9 + 0.2 * Math.random())], 3 * k);
  }
  const starGeometry = new THREE.BufferGeometry();
  starGeometry.setAttribute("position", new THREE.BufferAttribute(stars, 3));
  starGeometry.setAttribute("color", new THREE.BufferAttribute(shade, 3));
  scene.add(new THREE.Points(starGeometry, new THREE.PointsMaterial({ size: 1.4, sizeAttenuation: false, vertexColors: true })));

  // the station, its 0° and 50° ground circles
  const station = dot("#facc15", 26);
  station.position.copy(at(GS.lat, GS.lon, 1.003));
  scene.add(station, groundCircle(GS.lat, GS.lon, reach(0), 0xfacc15, 0.25), groundCircle(GS.lat, GS.lon, reach(MIN_EL_DEG), 0xfacc15, 0.9));

  const line = (color: number, opacity: number) => {
    const l = new THREE.Line(new THREE.BufferGeometry(), new THREE.LineBasicMaterial({ color, transparent: true, opacity }));
    l.frustumCulled = false;
    return l;
  };
  const past = line(0x7dd3fc, 0.25), ahead = line(0x38bdf8, 0.9), ground = line(0x38bdf8, 0.3), sight = line(0x22c55e, 0.9);
  const liveTracks = new THREE.Group().add(past, ahead, ground);
  const sat = dot("#38bdf8", 34);
  scene.add(liveTracks, sight, sat);

  new ResizeObserver(() => {
    const { clientWidth: w, clientHeight: h } = host;
    if (!w || !h) return;
    renderer.setSize(w, h);
    camera.aspect = w / h;
    // at least 40° across, so a phone held upright sees the whole globe too
    camera.fov = w >= h ? 40 : (2 * Math.atan(Math.tan(20 * D) / camera.aspect)) / D;
    camera.updateProjectionMatrix();
  }).observe(host);
  return { renderer, camera, controls, scene, sun, sat, liveTracks, past, ahead, ground, sight };
}

async function loadReference(scene: THREE.Scene) {
  const toggle = $<HTMLInputElement>("globe-reference");
  const date = $("globe-reference-date");
  try {
    const { default: csv } = await import("../../../AOCS_package/HIL_export/theos2_orbit.csv?raw");
    const [header, ...rows] = csv.trim().split(/\r?\n/);
    const columns = header.split(",");
    const [time, lat, lon, alt, el, range] = ["time_utc", "lat_deg", "lon_deg", "alt_m", "gs_el_deg", "gs_range_km"]
      .map((name) => columns.indexOf(name));
    const epoch = Date.parse(rows[0]?.split(",")[time] ?? "") / 1000;
    if (rows.length < 2 || !Number.isFinite(epoch)) throw new Error("Invalid orbit CSV header");

    const points = rows.map((row, i): Where => {
      const fields = row.split(",");
      const values = [lat, lon, alt, el, range].map((k) => Number(fields[k]?.trim() || NaN));
      if (Date.parse(fields[time]) / 1000 !== epoch + i || !values.every(Number.isFinite)) throw new Error("Invalid orbit CSV point");
      const [latitude, longitude, altitudeM, elevation, rangeKm] = values;
      return { lat: latitude, lon: longitude, alt_km: altitudeM / 1000, elevation, range_km: rangeKm };
    });

    const day = new Date(epoch * 1000).toISOString().slice(0, 10);
    const color = 0xe9a8ff;
    const reference = new THREE.Group();
    reference.add(
      new THREE.Line(new THREE.BufferGeometry().setFromPoints(points.map(place)), new THREE.LineBasicMaterial({ color })),
      new THREE.Line(new THREE.BufferGeometry().setFromPoints(points.map((p) => at(p.lat, p.lon, 1.003))), new THREE.LineDashedMaterial({
        color, dashSize: 0.018, gapSize: 0.009,
      })).computeLineDistances(),
    );
    reference.visible = toggle.checked;
    scene.add(reference);
    referenceOrbit = { epoch, points };
    toggle.onchange = () => { reference.visible = toggle.checked; };
    toggle.disabled = false;
    date.textContent = `· ${day} UTC`;
  } catch (e) {
    toggle.checked = false;
    date.textContent = "unavailable";
    date.title = String(e);
  }
}

function replayPosition(t: number): Position | undefined {
  if (!referenceOrbit) return;
  const { epoch, points } = referenceOrbit;
  const i = t - epoch;
  if (points[i]) return { t, points: [points[i], points[i + 1] ?? points[i]] };
}

function refresh(scene: Scene, t: number): OrbitData {
  const input = $<HTMLTextAreaElement>("pass-tle").value.trim();
  const lines = [scene.past, scene.ahead, scene.ground];
  if (!orbit || input !== orbit.input) {
    orbit = { input, tle: tle(), trackRetryAt: 0, passRetryAt: 0 };
    for (const line of lines) line.visible = false;
    snap = true;
  }
  const data = orbit;
  if (data.tle === undefined) return data;
  const elapsed = performance.now();
  if (data.positionRequested !== t) {
    data.positionRequested = t;
    void invoke<Where[]>("theos2_track", { start: t, end: t + 1, step: 1, tle: data.tle }).then((points) => {
      if (data.positionRequested !== t) return;
      data.position = { t, points };
      data.positionError = undefined;
    }).catch((e) => {
      if (data.positionRequested !== t) return;
      data.position = undefined;
      data.positionError = String(e);
    });
  }
  if (elapsed >= data.trackRetryAt) {
    data.trackRetryAt = elapsed + REFRESH_MS;
    void invoke<Where[]>("theos2_track", {
      start: t - PAST_STEPS * TRACK_STEP_S, end: t + PERIOD_S, step: TRACK_STEP_S, tle: data.tle,
    }).then((track) => {
      if (orbit !== data) return;
      const ahead = track.slice(PAST_STEPS);
      scene.past.geometry.setFromPoints(track.slice(0, PAST_STEPS + 1).map(place));
      scene.ahead.geometry.setFromPoints(ahead.map(place));
      scene.ground.geometry.setFromPoints(ahead.map((w) => at(w.lat, w.lon, 1.002)));
      for (const line of lines) line.visible = true;
    }).catch(() => {
      if (orbit === data) for (const line of lines) line.visible = false;
    });
  }
  if ((!data.pass || t > data.pass.los) && elapsed >= data.passRetryAt) {
    if (data.pass && t <= endOfPass(data.pass)) data.recovery = data.pass;
    const start = data.pass ? Math.max(t, endOfPass(data.pass) + 1) : t;
    data.passRetryAt = Infinity;
    void invoke<Pass>("theos2_pass", { start, tle: data.tle, requireLeadIn: false }).then((pass) => {
      data.pass = pass;
      data.passError = undefined;
      data.passRetryAt = 0;
    }).catch((e) => {
      data.passError = String(e);
      data.passRetryAt = performance.now() + REFRESH_MS;
    });
  }
  return data;
}

/** A point is hidden when the Earth is between it and the camera */
function behindEarth(p: THREE.Vector3, camera: THREE.Camera) {
  const c = camera.position, d = p.clone().sub(c);
  const b = c.dot(d), a = d.lengthSq(), disc = b * b - a * (c.lengthSq() - 1);
  return disc > 0 && (-b - Math.sqrt(disc)) / a < 1;
}

function label(id: string, p: THREE.Vector3, camera: THREE.Camera, host: HTMLElement) {
  const el = $(id), v = p.clone().project(camera);
  el.hidden = v.z > 1 || behindEarth(p, camera);
  el.style.transform = `translate(${((v.x + 1) / 2) * host.clientWidth}px, ${((1 - v.y) / 2) * host.clientHeight}px)`;
}

const hms = (sec: number) =>
  `${Math.floor(sec / 3600)}:${String(Math.floor(sec / 60) % 60).padStart(2, "0")}:${String(sec % 60).padStart(2, "0")}`;
const utc = (t: number) => `${new Date(t * 1000).toISOString().slice(0, 19).replace("T", " ")}Z`;

function draw() {
  if (!shown || !s) return;
  frame = requestAnimationFrame(draw);
  const liveTime = Date.now() / 1000;
  const liveSecond = Math.floor(liveTime);
  const data = refresh(s, liveSecond);
  const pass = data.pass && liveSecond <= data.pass.los ? data.pass : undefined;
  const attitudePass = data.recovery && liveSecond <= endOfPass(data.recovery) ? data.recovery : pass;
  const replay = showAttitudePreview(liveTime, attitudePass, data.tle === undefined ? "Invalid TLE" : attitudePass ? undefined : data.passError);
  const replaying = replay !== undefined;
  const time = replay ?? liveTime;
  const t = Math.floor(time);
  const live = data.position;
  const position = replaying ? replayPosition(t) : live && t >= live.t && t <= live.t + 1 ? live : undefined;
  if (showingReplay !== replaying) {
    snap = true;
    showingReplay = replaying;
  }
  s.liveTracks.visible = !replaying;
  s.sun.copy(sunDir(time * 1000));
  s.sat.visible = !!position;
  s.sight.visible = false;
  $("globe-sat").hidden = !position;
  const clock = utc(t);
  $("globe-time").textContent = replaying ? `MATLAB replay · ${clock}` : clock;
  const host = $("globe");
  let location = "—";
  if (position) {
    const [a, b] = position.points;
    const f = Math.min(time - position.t, 1);
    const p = place(a).lerp(place(b), f);
    if ($<HTMLInputElement>("globe-follow").checked) {
      if (snap) s.camera.position.copy(p.clone().normalize().multiplyScalar(s.camera.position.length()));
      // after the snap the camera turns with THEOS-2, the operator can still look round
      else if (lastSat) s.camera.position.applyQuaternion(new THREE.Quaternion().setFromUnitVectors(lastSat.clone().normalize(), p.clone().normalize()));
      snap = false;
    }
    lastSat = p;
    s.sat.position.copy(p);
    const w = t === position.t ? a : b;
    const visible = w.elevation > 0;
    s.sight.visible = visible;
    if (visible) {
      s.sight.geometry.setFromPoints([at(GS.lat, GS.lon, 1.003), p]);
      (s.sight.material as THREE.LineBasicMaterial).color.set(w.elevation >= MIN_EL_DEG ? 0x22c55e : 0xe5e7eb);
    }
    label("globe-sat", p, s.camera, host);
    location = `${fmt(Math.abs(w.lat), 2)}°${w.lat >= 0 ? "N" : "S"} ${fmt(Math.abs(w.lon), 2)}°${w.lon >= 0 ? "E" : "W"} · ${fmt(w.alt_km, 0)} km`;
    $("globe-look").textContent = `TT&C: el ${fmt(w.elevation, 1, true)}° · ${fmt(w.range_km, 0)} km${w.elevation >= MIN_EL_DEG ? " · in pass" : visible ? " · in view" : ""}`;
  } else {
    $("globe-look").textContent = "TT&C: —";
  }
  $("globe-where").textContent = location;
  if (!$("orbit-attitude").hidden) $("orbit-attitude-position").textContent = position ? `${clock} · ${location}` : "Position unavailable";
  label("globe-gs", at(GS.lat, GS.lon, 1.003), s.camera, host);
  $("globe-pass").hidden = replaying;
  $("globe-tle").hidden = replaying;
  $("globe-pass").textContent = !pass ? `Next pass: ${data.passError ?? "—"}`
    : liveSecond < pass.aos ? `Next pass ≥${MIN_EL_DEG}°: AOS ${utc(pass.aos)}, in ${hms(pass.aos - liveSecond)}`
    : `Pass now, LOS in ${hms(pass.los - liveSecond)}`;
  $("globe-tle").textContent = data.tle === undefined ? "Invalid TLE: paste lines 1 and 2"
    : data.positionError ?? (pass ? `TLE ${fmt((liveTime - pass.tle_epoch) / 86400, 1)} days old` : "");
  s.controls.update();
  s.renderer.render(s.scene, s.camera);
}

/** The tab is shown or hidden: the scene is built once, drawn only while shown */
export function showGlobe(on: boolean) {
  if (on === shown) return;
  shown = on;
  if (!on) return cancelAnimationFrame(frame);
  if (!s) {
    try {
      s = build();
      referenceReady = loadReference(s.scene);
    } catch (e) {
      $("globe-time").textContent = `No 3D on this device: ${e}`;
      return;
    }
  }
  draw();
}

export function setupGlobe() {
  setupAttitudePreview(() => referenceReady);
  $<HTMLInputElement>("globe-follow").onchange = (e) => (snap = (e.target as HTMLInputElement).checked);
  $("globe-gs-view").onclick = () => {
    if (!s) return;
    $<HTMLInputElement>("globe-follow").checked = false;
    s.camera.position.copy(at(GS.lat, GS.lon, s.camera.position.length()));
  };
}
