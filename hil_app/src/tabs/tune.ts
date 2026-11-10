// The Tune tab: PD gains, LQR weights and Manual torque (src-tauri/src/rw.rs).
//
// Manual is hold-to-run: the torques run only while the button is held.
// Every way the hold can end sends RW Stop (release, cancel, lost capture,
// window blur, page hidden), and while held the page calls manual_alive so
// the Rust deadman stops the wheels if the page freezes.
import { invoke } from "@tauri-apps/api/core";
import { $, fmt, num, say } from "../core/dom";
import { rwExecute, rwStop } from "../nodes/rw";

const MAX_TORQUE_NM = 0.05;
const ALIVE_MS = 100;

let held = false;
let pending: Promise<void> | null = null;
let settled = true; // the Manual Execute came back
let alive: number | undefined;

export const manualHeld = () => held;

async function press() {
  if (held) return;
  const torques = [1, 2, 3, 4].map((k) => num(`man-${k}`));
  if (!torques.every((t) => Number.isFinite(t) && Math.abs(t) <= MAX_TORQUE_NM)) {
    return say(`Manual: each torque within ±${MAX_TORQUE_NM} Nm`);
  }
  held = true;
  $("manual").classList.add("held");
  alive = window.setInterval(() => invoke("manual_alive"), ALIVE_MS);
  settled = false;
  pending = rwExecute("manual", torques)
    .catch(() => {})
    .finally(() => (settled = true));
}

/** Drops a held Manual at once: no more manual_alive (the Rust deadman stops
 *  a Manual that starts late). Returns its Execute while still on its way. */
export function dropManual(): Promise<void> | null {
  if (!held) return null;
  held = false;
  $("manual").classList.remove("held");
  window.clearInterval(alive);
  return settled ? null : pending;
}

/** Ends a held Manual: waits for its Execute (a quick tap), then RW Stop */
export async function releaseManual() {
  if (!held) return;
  await dropManual();
  await rwStop();
}

async function setGains() {
  const gains = { wn: ["x", "y", "z"].map((a) => num(`wn-${a}`)), zeta: ["x", "y", "z"].map((a) => num(`zeta-${a}`)) };
  if (![...gains.wn, ...gains.zeta].every((v) => Number.isFinite(v) && v > 0 && v <= 15)) return say("PD: wn and zeta must be above 0 and at most 15");
  try {
    const g = await invoke<{ wn: number[]; zeta: number[] }>("set_pd_gains", { gains });
    $("gains-in-use").textContent = `in use: wn ${g.wn.map((v) => fmt(v, 2)).join(" ")}, zeta ${g.zeta.map((v) => fmt(v, 2)).join(" ")}`;
    say("PD gains set");
  } catch (e) {
    say(`PD gains refused: ${e}`);
  }
}

async function setWeights(controller: string) {
  const weights = { controller, q: Array.from({ length: 6 }, (_, k) => num(`${controller}-q-${k}`)), r: [0, 1, 2, 3].map((k) => num(`${controller}-r-${k}`)) };
  if (![...weights.q, ...weights.r].every((v) => Number.isFinite(v) && v > 0)) return say(`${controller}: Q and R must be above zero`);
  const button = $<HTMLButtonElement>(`set-${controller}`);
  button.disabled = true;
  try {
    await invoke("set_controller_weights", { weights });
    await readSettings(false);
    say(`${controller.toUpperCase()} weights confirmed`);
  } catch (e) {
    say(`${controller.toUpperCase()} weights refused: ${e}`);
  } finally { button.disabled = false; }
}

type Settings = { gains: { wn: number[]; zeta: number[] }; weights: { controller: string; q: number[]; r: number[] }[]; failed: boolean[] };

export async function readSettings(fill = true) {
  try {
    const settings = await invoke<Settings>("rw_settings");
    if (fill) {
      for (const group of ["wn", "zeta"] as const) settings.gains[group].forEach((v, k) => {
        const id = `${group}-${["x", "y", "z"][k]}`;
        $<HTMLInputElement>(id).value = String(v);
        $(id + "-value").textContent = String(v);
      });
      settings.failed.forEach((v, k) => ($<HTMLInputElement>(`fail-${k + 1}`).checked = v));
    }
    $("gains-in-use").textContent = `Confirmed: wn ${settings.gains.wn.join(" ")}, zeta ${settings.gains.zeta.join(" ")}`;
    for (const weights of settings.weights) {
      if (fill) {
        weights.q.forEach((v, k) => ($<HTMLInputElement>(`${weights.controller}-q-${k}`).value = String(v)));
        weights.r.forEach((v, k) => ($<HTMLInputElement>(`${weights.controller}-r-${k}`).value = String(v)));
      }
      $(`${weights.controller}-in-use`).textContent = `Confirmed: Q ${weights.q.join(" ")} · R ${weights.r.join(" ")}`;
    }
  } catch (e) { say(`Read controller settings: ${e}`); throw e; }
}

export function setupTune() {
  $("pd-sliders").innerHTML = ["wn", "zeta"].flatMap((group) => ["x", "y", "z"].map((axis) => {
    const id = `${group}-${axis}`, value = group === "wn" ? 0.5 : 1;
    return `<label>${group} ${axis} <output id="${id}-value">${value}</output><input id="${id}" type="range" min="-15" max="15" step="0.05" value="${value}" /></label>`;
  })).join("");
  document.querySelectorAll<HTMLInputElement>('#pd-sliders input').forEach((input) => {
    input.oninput = () => { $(input.id + "-value").textContent = input.value; };
  });
  const names = ["q_x", "q_y", "q_z", "w_x", "w_y", "w_z"];
  $("rw-weight-cards").innerHTML = ["lqr", "mpc", "exmpc"].map((kind) =>
    `<div class="card"><h2>${kind === "exmpc" ? "exMPC" : kind.toUpperCase()} weights</h2><div class="grid3">` +
    names.map((name, k) => `<label>Q ${name}<input id="${kind}-q-${k}" type="number" min="0" step="any" value="${k < 3 ? 100 : 10}" required /></label>`).join("") +
    `</div><div class="grid4">` + [0, 1, 2, 3].map((k) => `<label>R m${k + 1}<input id="${kind}-r-${k}" type="number" min="0" step="any" value="100" required /></label>`).join("") +
    `</div><button id="set-${kind}" class="primary wide">Apply ${kind === "exmpc" ? "exMPC" : kind.toUpperCase()} weights</button><div id="${kind}-in-use" class="muted small">Confirmed: waiting for settings</div></div>`,
  ).join("");
  $("set-gains").onclick = setGains;
  for (const kind of ["lqr", "mpc", "exmpc"]) $(`set-${kind}`).onclick = () => setWeights(kind);

  const button = $("manual");
  button.addEventListener("pointerdown", (e) => {
    e.preventDefault();
    button.setPointerCapture(e.pointerId);
    press();
  });
  for (const ev of ["pointerup", "pointercancel", "lostpointercapture"]) button.addEventListener(ev, releaseManual);
  button.addEventListener("contextmenu", (e) => e.preventDefault());
  // keyboard: held while Space or Enter is down
  button.addEventListener("keydown", (e) => {
    if ((e.key === " " || e.key === "Enter") && !e.repeat) {
      e.preventDefault();
      press();
    }
  });
  button.addEventListener("keyup", (e) => {
    if (e.key === " " || e.key === "Enter") releaseManual();
  });
  button.addEventListener("blur", releaseManual);
  window.addEventListener("blur", releaseManual);
}
