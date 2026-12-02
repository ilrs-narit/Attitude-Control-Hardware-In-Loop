import * as THREE from "three";
import { $, fmt, num, rad, remember } from "../core/dom";
import { attitudeAt, matlabPass, pauseReplay, PREVIEW_SPEEDS, replayNow, setReplaySpeed, startReplay, stopReplay } from "../core/replay";
import type { Pass } from "../nodes/pass";

function box(w: number, d: number, h: number, color: number) {
  return new THREE.Mesh(new THREE.BoxGeometry(w, d, h), new THREE.MeshStandardMaterial({ color }));
}

function build(canvas: HTMLCanvasElement) {
  const renderer = new THREE.WebGLRenderer({ canvas, antialias: true, alpha: true });
  renderer.setPixelRatio(Math.min(devicePixelRatio, 2));
  const scene = new THREE.Scene();
  const light = new THREE.DirectionalLight(0xffffff, 2.4);
  light.position.set(2, -3, 4);
  scene.add(light, new THREE.HemisphereLight(0xdbeafe, 0x475569, 2));

  const camera = new THREE.OrthographicCamera(-2, 2, 1, -1, 0.1, 20);
  camera.position.set(3, -5, 3);
  camera.up.set(0, 0, 1);
  camera.lookAt(0, 0, 0);
  camera.updateMatrixWorld();
  const right = new THREE.Vector3().setFromMatrixColumn(camera.matrixWorld, 0);

  const satellite = new THREE.Group();
  satellite.add(box(0.57, 0.48, 0.49, 0x94a3b8));
  for (const side of [-1, 1]) {
    const panel = box(0.65, 0.43, 0.055, 0x2563eb);
    panel.position.x = side * 0.61;
    satellite.add(panel);
  }
  satellite.add(new THREE.ArrowHelper(new THREE.Vector3(0, 0, 1), new THREE.Vector3(0, 0, 0.25), 0.5, 0x0284c7, 0.15, 0.13));

  const rig = new THREE.Group();
  const platform = new THREE.Group();
  const base = box(0.95, 0.83, 0.12, 0x64748b);
  base.position.z = -0.49;
  const bearing = new THREE.Mesh(new THREE.SphereGeometry(0.23, 20, 12), new THREE.MeshStandardMaterial({ color: 0x94a3b8 }));
  bearing.position.z = -0.26;
  platform.add(box(0.9, 0.82, 0.10, 0xb794e6));
  const wheel = new THREE.CylinderGeometry(0.12, 0.12, 0.09, 16).rotateX(Math.PI / 2);
  const metal = new THREE.MeshStandardMaterial({ color: 0x475569 });
  for (const [x, y] of [[-0.28, -0.25], [-0.28, 0.25], [0.28, -0.25], [0.28, 0.25]]) {
    const motor = new THREE.Mesh(wheel, metal);
    motor.position.set(x, y, 0.095);
    platform.add(motor);
  }
  platform.add(new THREE.ArrowHelper(new THREE.Vector3(0, 0, 1), new THREE.Vector3(0, 0, 0.06), 0.65, 0x9333ea, 0.17, 0.13));
  rig.add(base, bearing, platform);
  scene.add(satellite, rig);

  let width = 0;
  let height = 0;
  return {
    draw(roll: number, pitch: number, scale: number) {
      const w = canvas.clientWidth, h = canvas.clientHeight;
      if (!w || !h) return;
      if (width !== w || height !== h) {
        width = w;
        height = h;
        renderer.setSize(w, h, false);
        const aspect = w / h;
        const halfWidth = Math.max(2.05, 1.05 * aspect);
        camera.left = -halfWidth;
        camera.right = halfWidth;
        camera.top = halfWidth / aspect;
        camera.bottom = -camera.top;
        camera.updateProjectionMatrix();
        satellite.position.copy(right).multiplyScalar(-halfWidth / 2);
        rig.position.copy(right).multiplyScalar(halfWidth / 2);
      }
      satellite.visible = Number.isFinite(roll);
      platform.visible = satellite.visible && Number.isFinite(scale);
      if (satellite.visible) satellite.rotation.set(rad(roll), rad(pitch), 0, "ZYX");
      if (platform.visible) platform.rotation.set(rad(roll * scale), rad(pitch * scale), 0, "ZYX");
      renderer.render(scene, camera);
    },
  };
}

let preview: ReturnType<typeof build> | undefined;
const phase = { nadir: "Nadir", slew: "Slew", track: "Tracking" };
const angles = (roll: number, pitch: number) => `Roll ${fmt(roll, 1, true)}° · Pitch ${fmt(pitch, 1, true)}° · Yaw 0°`;
/** the MATLAB file is loading or did not load; a playing replay is the shared clock */
let replayLoad: "loading" | "failed" | undefined;
let showPanel: ((on: boolean) => void) | undefined;

function previewSpeed() {
  const speed = Number($<HTMLSelectElement>("globe-replay-speed").value);
  return PREVIEW_SPEEDS.includes(speed) ? speed : 12;
}

/** The rig flies the MATLAB pass: the attitude preview opens to show it */
export function showFlight() {
  replayLoad = undefined;
  showPanel?.(true);
}

export function setupAttitudePreview(orbitReady: () => Promise<void> | undefined) {
  const panel = $("orbit-attitude");
  const button = $("globe-simulate");
  const speed = $<HTMLSelectElement>("globe-replay-speed");
  speed.innerHTML = PREVIEW_SPEEDS.map((v) => `<option value="${v}">×${v}</option>`).join("");
  const saved = Number(remember("globe-replay-speed"));
  speed.value = String(PREVIEW_SPEEDS.includes(saved) ? saved : 12);
  const show = (on: boolean) => {
    panel.hidden = !on;
    button.setAttribute("aria-expanded", String(on));
    if (!on) return;
    const canvas = $<HTMLCanvasElement>("orbit-attitude-view");
    try {
      preview ??= build(canvas);
      canvas.hidden = false;
    } catch {
      canvas.hidden = true;
      $("orbit-attitude-status").textContent = "3D preview unavailable";
    }
    panel.scrollIntoView({ block: "nearest" });
  };
  showPanel = show;
  button.onclick = () => {
    const now = replayNow();
    // a flight goes on: this only shows or hides the panel
    if (now?.flight) return show(Boolean(panel.hidden));
    const on = Boolean(panel.hidden) || now !== undefined || replayLoad !== undefined;
    replayLoad = undefined;
    stopReplay();
    show(on);
  };
  $("globe-replay").onclick = async () => {
    if (replayNow()?.flight) return;
    replayLoad = "loading";
    stopReplay();
    show(true);
    try {
      const [samples] = await Promise.all([matlabPass(), orbitReady()]);
      if (replayLoad !== "loading" || replayNow()?.flight) return;
      replayLoad = undefined;
      startReplay(samples, previewSpeed(), false);
    } catch {
      if (replayLoad === "loading") replayLoad = "failed";
    }
  };
  speed.onchange = () => {
    remember("globe-replay-speed", speed.value);
    if (!replayNow()?.flight) setReplaySpeed(previewSpeed());
  };
  $("globe-replay-pause").onclick = () => {
    const now = replayNow();
    if (!now || now.flight) return;
    if (now.finished) startReplay(now.samples, previewSpeed(), false);
    else pauseReplay(!now.paused);
  };
}

/** Draws the attitude panel; returns the replay's pass second while one plays, for the globe */
export function showAttitudePreview(now: number, pass: Pass | undefined, error: string | undefined) {
  const replay = replayNow();
  const pause = $<HTMLButtonElement>("globe-replay-pause");
  const speed = $<HTMLSelectElement>("globe-replay-speed");
  pause.hidden = !replay || replay.flight;
  if (replay && !replay.flight) {
    const label = replay.finished ? "↻ Again" : replay.paused ? "▶ Play" : "❚❚ Pause";
    if (pause.textContent !== label) pause.textContent = label;
  }
  speed.disabled = !!replay?.flight;
  $<HTMLButtonElement>("globe-replay").disabled = !!replay?.flight;
  if (replay?.flight && speed.value !== String(replay.speed)) {
    speed.value = String(replay.speed); // FLY_SPEEDS are all preview speeds
  } else if (!replay?.flight && speed.value !== String(previewSpeed())) {
    speed.value = String(previewSpeed());
  }
  const replaying = replay !== undefined || replayLoad !== undefined;
  const button = $("globe-simulate");
  const panel = $("orbit-attitude");
  const text = panel.hidden ? "Simulate attitude" : replay?.flight ? "Hide attitude" : replaying ? "Show UTC attitude" : "Hide attitude";
  if (button.textContent !== text) button.textContent = text;
  if (panel.hidden) return replay?.t;

  const samples = replay ? replay.samples : replayLoad ? undefined : pass?.samples;
  const t = replay ? replay.t : now;
  const inside = samples && t >= samples[0].t && t <= samples[samples.length - 1].t;
  const a = samples && inside ? attitudeAt(samples, t) : undefined;
  const roll = samples ? (a?.roll ?? 0) : NaN;
  const pitch = samples ? (a?.pitch ?? 0) : NaN;
  const scale = num("pass-scale");
  const rigScale = scale > 0 && scale <= 1 ? scale : NaN;
  const status = $("orbit-attitude-status");
  const source = replay?.flight ? "rig flying MATLAB pass" : "MATLAB replay";
  const current = replay
    ? replay.finished ? `${source} complete`
      : `${phase[a?.mode ?? "nadir"]} · ${source} ×${replay.speed}${replay.paused ? " · paused" : ""}`
    : replayLoad === "failed" ? "MATLAB replay unavailable"
    : replayLoad === "loading" ? "Loading MATLAB replay…"
    : error ?? (pass ? `${a ? phase[a.mode] : "Nadir · waiting for pass"} · UTC prediction` : "Calculating pass…");
  const shown = preview ? current : `3D preview unavailable · ${current}`;
  if (status.textContent !== shown) status.textContent = shown;
  $("orbit-satellite-angles").textContent = samples ? angles(roll, pitch) : "—";
  $("orbit-rig-angles").textContent = !samples ? "—" : Number.isFinite(rigScale)
    ? `${angles(roll * rigScale, pitch * rigScale)} · ×${scale}` : "Set a valid Scale in Fly";
  preview?.draw(roll, pitch, rigScale);
  return replay?.t;
}
