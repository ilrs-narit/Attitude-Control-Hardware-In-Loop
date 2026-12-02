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

export function setupAttitudePreview() {
  const panel = $("orbit-attitude");
  const button = $("globe-simulate");
  button.onclick = () => {
    panel.hidden = !panel.hidden;
    button.setAttribute("aria-expanded", String(!panel.hidden));
    button.textContent = panel.hidden ? "Simulate attitude" : "Hide attitude";
    if (panel.hidden) return;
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
}

export function showAttitudePreview(now: number, pass: Pass | undefined, error: string | undefined) {
  if ($("orbit-attitude").hidden) return;
  const t = Math.floor(now);
  const i = t - (pass?.samples[0]?.t ?? t);
  const a = pass?.samples[i];
  const b = pass?.samples[i + 1];
  const f = now - t;
  const roll = pass ? (a?.roll ?? 0) + (a && b ? (b.roll - a.roll) * f : 0) : NaN;
  const pitch = pass ? (a?.pitch ?? 0) + (a && b ? (b.pitch - a.pitch) * f : 0) : NaN;
  const scale = num("pass-scale");
  const rigScale = scale > 0 && scale <= 1 ? scale : NaN;
  const status = $("orbit-attitude-status");
  const current = error ?? (pass ? `${a ? phase[a.mode] : "Nadir · waiting for pass"} · UTC prediction` : "Calculating pass…");
  const text = preview ? current : `3D preview unavailable · ${current}`;
  if (status.textContent !== text) status.textContent = text;
  $("orbit-satellite-angles").textContent = pass ? angles(roll, pitch) : "—";
  $("orbit-rig-angles").textContent = !pass ? "—" : Number.isFinite(rigScale)
    ? `${angles(roll * rigScale, pitch * rigScale)} · ×${scale}` : "Set a valid Scale in Fly";
  preview?.draw(roll, pitch, rigScale);
}
