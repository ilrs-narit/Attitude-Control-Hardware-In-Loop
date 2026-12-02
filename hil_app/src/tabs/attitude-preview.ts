import * as THREE from "three";
import { $, fmt, num, rad } from "../core/dom";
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
const REPLAY_SPEED = 12;
type AttitudeSample = Pick<Pass["samples"][number], "t" | "mode" | "roll" | "pitch">;
type Replay = { kind: "loading" | "failed" } | { kind: "playing"; samples: AttitudeSample[]; startedAt: number };
let replay: Replay | undefined;

async function referenceSlew(): Promise<AttitudeSample[]> {
  const { default: csv } = await import("../../../AOCS_package/HIL_export/theos2_attitude_cmd.csv?raw");
  const [header, ...rows] = csv.trim().split(/\r?\n/);
  const columns = header.split(",");
  const [time, mode, roll, pitch] = ["time_utc", "mode", "roll_deg", "pitch_deg"].map((name) => columns.indexOf(name));
  const epoch = Date.parse(rows[0]?.split(",")[time] ?? "") / 1000;
  const modes = ["nadir", "slew", "track"] as const;
  const samples = rows.map((row, i) => {
    const fields = row.split(",");
    const t = Date.parse(fields[time]) / 1000;
    const [phase, r, p] = [mode, roll, pitch].map((k) => Number(fields[k]?.trim() || NaN));
    if (t !== epoch + i || !modes[phase] || !Number.isFinite(r) || !Number.isFinite(p)) throw new Error("Invalid MATLAB attitude sample");
    return { t, mode: modes[phase], roll: r, pitch: p };
  });
  const first = samples.findIndex((sample) => sample.mode === "slew");
  if (first === -1) throw new Error("No slew in MATLAB pass");
  let last = samples.length - 1;
  while (last > first && samples[last].mode === "nadir") last--;
  return samples.slice(first, last + 2);
}

export function setupAttitudePreview(orbitReady: () => Promise<void> | undefined) {
  const panel = $("orbit-attitude");
  const button = $("globe-simulate");
  const show = (on: boolean) => {
    panel.hidden = !on;
    button.setAttribute("aria-expanded", String(on));
    button.textContent = !on ? "Simulate attitude" : replay ? "Show UTC attitude" : "Hide attitude";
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
  button.onclick = () => {
    const on = Boolean(panel.hidden) || replay !== undefined;
    replay = undefined;
    show(on);
  };
  $("globe-replay").onclick = async () => {
    const loading = { kind: "loading" } as const;
    replay = loading;
    show(true);
    try {
      const [samples] = await Promise.all([referenceSlew(), orbitReady()]);
      if (replay === loading) replay = { kind: "playing", samples, startedAt: performance.now() };
    } catch {
      if (replay === loading) replay = { kind: "failed" };
    }
  };
}

export function showAttitudePreview(now: number, pass: Pass | undefined, error: string | undefined) {
  if ($("orbit-attitude").hidden) return;
  let samples: AttitudeSample[] | undefined = pass?.samples;
  let finished = false;
  if (replay) {
    samples = undefined;
    if (replay.kind === "playing") {
      samples = replay.samples;
      const first = samples[0].t;
      const last = samples[samples.length - 1].t;
      now = Math.min(first + (performance.now() - replay.startedAt) * REPLAY_SPEED / 1000, last);
      finished = now === last;
    }
  }
  const t = Math.floor(now);
  const i = t - (samples?.[0]?.t ?? t);
  const a = samples?.[i];
  const b = samples?.[i + 1];
  const f = now - t;
  const roll = samples ? (a?.roll ?? 0) + (a && b ? (b.roll - a.roll) * f : 0) : NaN;
  const pitch = samples ? (a?.pitch ?? 0) + (a && b ? (b.pitch - a.pitch) * f : 0) : NaN;
  const scale = num("pass-scale");
  const rigScale = scale > 0 && scale <= 1 ? scale : NaN;
  const status = $("orbit-attitude-status");
  const current = replay ? (
    replay.kind === "failed" ? "MATLAB replay unavailable"
    : replay.kind === "loading" ? "Loading MATLAB replay…"
    : finished ? "MATLAB replay complete" : `${phase[a?.mode ?? "nadir"]} · MATLAB replay ×${REPLAY_SPEED}`
  ) : error ?? (pass ? `${a ? phase[a.mode] : "Nadir · waiting for pass"} · UTC prediction` : "Calculating pass…");
  const text = preview ? current : `3D preview unavailable · ${current}`;
  if (status.textContent !== text) status.textContent = text;
  $("orbit-satellite-angles").textContent = samples ? angles(roll, pitch) : "—";
  $("orbit-rig-angles").textContent = !samples ? "—" : Number.isFinite(rigScale)
    ? `${angles(roll * rigScale, pitch * rigScale)} · ×${scale}` : "Set a valid Scale in Fly";
  preview?.draw(roll, pitch, rigScale);
  return replay?.kind === "playing" ? now : undefined;
}
