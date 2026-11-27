import { invoke } from "@tauri-apps/api/core";
import { $, fmt, num, say } from "../core/dom";
import { live } from "../core/live";
import { homeAll } from "./amb";

const targets = new Map<number, number>();
let pending = false;
let epoch = 0;
let inFlight: Promise<void> | null = null;
export const massesMoving = () => pending || targets.size > 0;

export async function stopMasses(motor = 0) {
  epoch++;
  if (motor) targets.delete(motor); else targets.clear();
  try { await invoke("mass_stop", { motor }); say(motor ? `M${motor} stopped` : "All masses stopped"); }
  catch (e) { say(`Mass stop: ${e}`); }
}

async function move(motor: number, relative: boolean) {
  if (pending) return;
  const kind = relative ? "rel" : "abs";
  const position = num(`mass-${motor}-${kind}-pos`) / 1000;
  const speed = num(`mass-${motor}-${kind}-speed`);
  const acc = num(`mass-${motor}-${kind}-acc`);
  const current = live.masses?.position[motor - 1];
  if (current == null || !Number.isFinite(current) || performance.now() - live.massAt > 500) return say("Mass move: waiting for fresh position feedback");
  const endpoint = relative ? current + position : position;
  if (!Number.isFinite(endpoint) || endpoint < 0 || endpoint > 0.495) return say("Mass move blocked: target must stay within the calibrated 0–495 mm rail");
  if (!Number.isInteger(speed) || speed < 0 || speed > 3000 || !Number.isInteger(acc) || acc < 0 || acc > 255) return say("Mass move: speed 0–3000, acceleration 0–255, integers only");
  pending = true;
  const generation = epoch;
  // Keep the lease alive while the command is in flight too.
  targets.set(motor, endpoint);
  try {
    await invoke("mass_move", { goal: { motor, relative, position, speed, acc } });
    if (generation !== epoch) { await invoke("mass_stop", { motor: 0 }); return; }
    say(`M${motor} target ${fmt(endpoint * 1000, 2)} mm accepted; waiting for position feedback`);
  } catch (e) { targets.clear(); say(`Mass move refused: ${e}`); }
  finally { pending = false; }
}

export function showMasses() {
  for (const motor of [1, 2, 3, 4]) {
    const position = live.masses?.position[motor - 1];
    $(`mass-${motor}-actual`).textContent = `${fmt(position == null ? null : position * 1000, 2)} mm`;
    const target = targets.get(motor);
    if (!pending && target !== undefined && position != null && Math.abs(position - target) <= 0.0005) targets.delete(motor);
    $(`mass-${motor}-target`).textContent = target === undefined ? "idle" : `target ${fmt(target * 1000, 2)} mm`;
    for (const kind of ["abs", "rel"]) $<HTMLButtonElement>(`mass-${motor}-${kind}-move`).disabled = pending;
  }
  if (massesMoving()) {
    if (document.hidden || performance.now() - live.massAt > 500) { stopMasses(); return; }
    invoke("mass_alive").catch(() => stopMasses());
  }
}

export function forgetMasses() { epoch++; targets.clear(); pending = false; }

export async function prepareAutomatic() {
  if (!massesMoving() && !inFlight) return;
  await stopMasses();
  await inFlight;
}

export function setupMasses() {
  $("manual-masses").innerHTML = [1, 2, 3, 4].map((motor) =>
    `<fieldset><legend>Mass ${motor} · <output id="mass-${motor}-actual">—</output></legend>` +
    ["rel", "abs"].map((kind) => `<div class="small">Move to ${kind === "rel" ? "relative" : "absolute"}</div><div class="grid3">` +
      `<label>Speed<input id="mass-${motor}-${kind}-speed" type="number" min="0" max="3000" step="1" value="3000" /></label>` +
      `<label>Acceleration<input id="mass-${motor}-${kind}-acc" type="number" min="0" max="255" step="1" value="255" /></label>` +
      `<label>${kind === "rel" ? "Offset" : "Target"} mm<input id="mass-${motor}-${kind}-pos" type="number" min="${kind === "rel" ? -495 : 0}" max="495" step="0.1" value="0" /></label></div>` +
      `<button id="mass-${motor}-${kind}-move">Move ${kind === "rel" ? "relative" : "absolute"}</button>`,
    ).join("") + `<div id="mass-${motor}-target" class="muted small">idle</div><button id="mass-${motor}-stop" class="danger">Stop M${motor}</button></fieldset>`,
  ).join("");
  for (const motor of [1, 2, 3, 4]) {
    for (const relative of [true, false]) {
      $(`mass-${motor}-${relative ? "rel" : "abs"}-move`).onclick = () => {
        if (pending) return;
        const job = move(motor, relative);
        inFlight = job;
        job.finally(() => { if (inFlight === job) inFlight = null; });
      };
    }
    $(`mass-${motor}-stop`).onclick = () => stopMasses(motor);
  }
  $("mass-home").onclick = async () => { await stopMasses(); await homeAll(); };
  $("mass-stop-all").onclick = () => stopMasses();
}
