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

/** PD slider ends: the normal tuning range. Typing in the box overrides it (any value above 0). */
const PD_SLIDER = { wn: [0.05, 3], zeta: [0.05, 3] } as const;

async function setGains() {
  const gains = { wn: ["x", "y", "z"].map((a) => num(`wn-${a}`)), zeta: ["x", "y", "z"].map((a) => num(`zeta-${a}`)) };
  if (![...gains.wn, ...gains.zeta].every((v) => Number.isFinite(v) && v > 0)) return say("PD: wn and zeta must be above 0");
  try {
    const g = await invoke<{ wn: number[]; zeta: number[] }>("set_pd_gains", { gains });
    $("gains-in-use").textContent = `in use: wn ${g.wn.map((v) => fmt(v, 2)).join(" ")}, zeta ${g.zeta.map((v) => fmt(v, 2)).join(" ")}`;
    say("PD gains set");
  } catch (e) {
    say(`PD gains refused: ${e}`);
  }
}

async function setWeights(controller: string) {
  const weights = {
    controller, q: Array.from({ length: 6 }, (_, k) => num(`${controller}-q-${k}`)), r: [0, 1, 2, 3].map((k) => num(`${controller}-r-${k}`)),
    ...(controller === "exmpc" ? { horizon: $<HTMLSelectElement>("exmpc-choice").value } : {}),
  };
  if (![...weights.q, ...weights.r].every((v) => Number.isFinite(v) && v > 0)) return say(`${controller}: Q and R must be above zero`);
  const isMpc = controller === "mpc";
  const limits = isMpc ? readMpcLimits() : null;
  if (isMpc && !limits) return say(`MPC: each wheel needs −${MAX_TORQUE_NM} ≤ min ≤ 0 ≤ max ≤ ${MAX_TORQUE_NM} Nm (min = max = 0 holds that wheel)`);
  const button = $<HTMLButtonElement>(`set-${controller}`);
  button.disabled = true;
  try {
    // limits first: applying the weights rebuilds MPC with the limits the node holds
    if (limits) await invoke("set_mpc_limits", { limits });
    await invoke("set_controller_weights", { weights });
    await readSettings(false);
    say(isMpc ? "MPC weights and constraints confirmed" : `${controller.toUpperCase()} weights confirmed`);
  } catch (e) {
    // the limits may have gone through before the weights were refused: show what the node holds
    if (isMpc) await readSettings(false).catch(() => {});
    say(`${controller.toUpperCase()} ${isMpc ? "settings" : "weights"} refused: ${e}`);
  } finally { button.disabled = false; }
}

type Sdre = { q: number[]; r: number[]; tau_max: number };
type Nmpc = { w_q: number; q_w: number[]; r: number[]; w_h: number; tau_max: number; rpm_max: number; rate_max: number[]; du_max: number[] };
type MpcLimits = { u_min: number[]; u_max: number[] };
type ExmpcInUse = { horizon: number; solution: string };
type Settings = { gains: { wn: number[]; zeta: number[] }; weights: { controller: string; q: number[]; r: number[]; horizon?: string }[]; failed: boolean[]; sdre?: Sdre; nmpc?: Nmpc; mpc_limits?: MpcLimits; exmpc?: ExmpcInUse };

/** Which exMPC the node set up at Apply: N=3 from the saved pdaqp solution, or the N=1 fallback */
function showExmpc(exmpc: ExmpcInUse | undefined) {
  const line = $("exmpc-horizon");
  if (!exmpc || exmpc.horizon === 0) {
    line.className = "muted small";
    line.textContent = "Horizon: not set up yet, Apply exMPC weights";
  } else if (exmpc.solution) {
    line.className = "good small";
    line.textContent = `Horizon: N=${exmpc.horizon}, saved pdaqp solution (${exmpc.solution})`;
  } else {
    line.className = "warn small";
    line.textContent = `Horizon: N=${exmpc.horizon}, no saved pdaqp solution for these weights (solve one with tools/build_exmpc.py)`;
  }
}

const MAX_WHEEL_RPM = 7000;
const nums = (prefix: string, n: number) => Array.from({ length: n }, (_, k) => num(`${prefix}-${k}`));
const field = (label: string, id: string, value: number) =>
  `<label>${label}<input id="${id}" type="number" min="0" step="any" value="${value}" required /></label>`;
const put = (id: string, value: number) => ($<HTMLInputElement>(id).value = String(value));
const putAll = (prefix: string, values: number[]) => values.forEach((v, k) => put(`${prefix}-${k}`, v));
const positive = (v: number) => Number.isFinite(v) && v > 0;
const zeroOrMore = (v: number) => Number.isFinite(v) && v >= 0;
const torqueOk = (v: number) => positive(v) && v <= MAX_TORQUE_NM;

/** The exMPC horizon selector, sent with Apply */
function exmpcChoice() {
  return `<label>Horizon<select id="exmpc-choice">` +
    `<option value="auto">Auto: saved N=3 if it fits the weights, else N=1</option>` +
    `<option value="saved">N=3, saved pdaqp solution only</option>` +
    `<option value="exact">N=1, solved exactly at Apply</option></select></label>`;
}

/** The constraint fields inside the MPC card */
function mpcConstraints() {
  const wheels = [0, 1, 2, 3];
  const limit = (label: string, id: string, value: number) =>
    `<label>${label}<input id="${id}" type="number" min="${-MAX_TORQUE_NM}" max="${MAX_TORQUE_NM}" step="0.001" value="${value}" required /></label>`;
  return `<h2>MPC constraints <span class="muted">Nm per wheel</span></h2><div class="grid4">` +
    wheels.map((k) => limit(`Min m${k + 1}`, `mpc-umin-${k}`, -MAX_TORQUE_NM)).join("") +
    wheels.map((k) => limit(`Max m${k + 1}`, `mpc-umax-${k}`, MAX_TORQUE_NM)).join("") +
    `</div><div class="muted small">Within ±${MAX_TORQUE_NM} Nm. Min at most 0, max at least 0. Used from the next control step, also while MPC runs.</div>`;
}

function nonlinearCards() {
  const axes = ["x", "y", "z"], wheels = [0, 1, 2, 3];
  const q = ["q_x", "q_y", "q_z", "w_x", "w_y", "w_z"];
  return `<div class="card"><h2>SDRE gains and constraint</h2><div class="grid3">` +
    q.map((name, k) => field(`Q ${name}`, `sdre-q-${k}`, k < 3 ? 10 : 5)).join("") +
    `</div><div class="grid4">` + wheels.map((k) => field(`R m${k + 1}`, `sdre-r-${k}`, 1)).join("") + `</div>` +
    field("Torque limit (Nm per wheel)", "sdre-tau", MAX_TORQUE_NM) +
    `<button id="set-sdre" class="primary wide">Apply SDRE</button><div id="sdre-in-use" class="muted small">Confirmed: waiting for settings</div></div>` +
    `<div class="card"><h2>NMPC gains</h2><div class="grid3">` +
    field("Attitude weight", "nmpc-wq", 200) + field("Momentum weight", "nmpc-wh", 0.001) + `<span></span>` +
    axes.map((a, k) => field(`Q rate ${a}`, `nmpc-qw-${k}`, 50)).join("") +
    `</div><div class="grid4">` + wheels.map((k) => field(`R m${k + 1}`, `nmpc-r-${k}`, 1)).join("") + `</div>` +
    `<h2>NMPC constraints</h2><div class="grid3">` +
    field("Torque (Nm)", "nmpc-tau", MAX_TORQUE_NM) + field("Wheel speed (rpm)", "nmpc-rpm", 6000) + `<span></span>` +
    axes.map((a, k) => field(`Rate ${a} (rad/s)`, `nmpc-rate-${k}`, 0)).join("") +
    `</div><div class="grid4">` + wheels.map((k) => field(`Δτ m${k + 1} (Nm)`, `nmpc-du-${k}`, 0)).join("") + `</div>` +
    `<div class="muted small">Rate and Δτ: 0 turns the limit off. Δτ is per 0.1 s prediction step.</div>` +
    `<button id="set-nmpc" class="primary wide">Apply NMPC</button><div id="nmpc-in-use" class="muted small">Confirmed: waiting for settings</div></div>`;
}

async function applyNonlinear(kind: "sdre" | "nmpc", settings: Sdre | Nmpc) {
  const name = kind.toUpperCase();
  const button = $<HTMLButtonElement>(`set-${kind}`);
  button.disabled = true;
  say(`${name}: preparing solver`);
  try {
    await invoke(`set_${kind}_settings`, { settings });
    await readSettings(false);
    say(`${name} settings confirmed`);
  } catch (e) {
    say(`${name} settings refused: ${e}`);
  } finally { button.disabled = false; }
}

/** The MPC limits of the card, null when a wheel's range is not allowed */
function readMpcLimits(): MpcLimits | null {
  const limits: MpcLimits = { u_min: nums("mpc-umin", 4), u_max: nums("mpc-umax", 4) };
  const valid = limits.u_min.every((low, k) => {
    const high = limits.u_max[k];
    return Number.isFinite(low) && Number.isFinite(high) && low >= -MAX_TORQUE_NM && low <= 0 && high >= 0 && high <= MAX_TORQUE_NM;
  });
  return valid ? limits : null;
}

function setSdre() {
  const settings: Sdre = { q: nums("sdre-q", 6), r: nums("sdre-r", 4), tau_max: num("sdre-tau") };
  if (![...settings.q, ...settings.r].every(positive)) return say("SDRE: Q and R must be above zero");
  if (!torqueOk(settings.tau_max)) return say(`SDRE: torque limit must be above 0 and at most ${MAX_TORQUE_NM} Nm`);
  return applyNonlinear("sdre", settings);
}

function setNmpc() {
  const settings: Nmpc = {
    w_q: num("nmpc-wq"), q_w: nums("nmpc-qw", 3), r: nums("nmpc-r", 4), w_h: num("nmpc-wh"),
    tau_max: num("nmpc-tau"), rpm_max: num("nmpc-rpm"), rate_max: nums("nmpc-rate", 3), du_max: nums("nmpc-du", 4),
  };
  if (![settings.w_q, ...settings.q_w, ...settings.r].every(positive) || !zeroOrMore(settings.w_h)) return say("NMPC: weights must be above zero (momentum may be 0)");
  if (!torqueOk(settings.tau_max)) return say(`NMPC: torque limit must be above 0 and at most ${MAX_TORQUE_NM} Nm`);
  if (!positive(settings.rpm_max) || settings.rpm_max >= MAX_WHEEL_RPM) return say(`NMPC: wheel speed limit must be above 0 and below ${MAX_WHEEL_RPM} rpm`);
  if (![...settings.rate_max, ...settings.du_max].every(zeroOrMore)) return say("NMPC: rate and Δτ limits must be 0 (off) or above");
  return applyNonlinear("nmpc", settings);
}

function showNonlinear(settings: Settings, fill: boolean) {
  const { sdre, nmpc, mpc_limits: limits } = settings;
  if (limits) {
    if (fill) { putAll("mpc-umin", limits.u_min); putAll("mpc-umax", limits.u_max); }
    $("mpc-limits-in-use").textContent = `Confirmed: min ${limits.u_min.join(" ")} · max ${limits.u_max.join(" ")} Nm`;
  }
  if (sdre) {
    if (fill) { putAll("sdre-q", sdre.q); putAll("sdre-r", sdre.r); put("sdre-tau", sdre.tau_max); }
    $("sdre-in-use").textContent = `Confirmed: Q ${sdre.q.join(" ")} · R ${sdre.r.join(" ")} · τ ${sdre.tau_max} Nm`;
  }
  if (nmpc) {
    if (fill) {
      put("nmpc-wq", nmpc.w_q); put("nmpc-wh", nmpc.w_h); put("nmpc-tau", nmpc.tau_max); put("nmpc-rpm", nmpc.rpm_max);
      putAll("nmpc-qw", nmpc.q_w); putAll("nmpc-r", nmpc.r); putAll("nmpc-rate", nmpc.rate_max); putAll("nmpc-du", nmpc.du_max);
    }
    $("nmpc-in-use").textContent = `Confirmed: att ${nmpc.w_q} · rate ${nmpc.q_w.join(" ")} · R ${nmpc.r.join(" ")} · τ ${nmpc.tau_max} Nm · ${nmpc.rpm_max} rpm`;
  }
}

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
        if (weights.controller === "exmpc" && weights.horizon) $<HTMLSelectElement>("exmpc-choice").value = weights.horizon;
      }
      $(`${weights.controller}-in-use`).textContent = `Confirmed: Q ${weights.q.join(" ")} · R ${weights.r.join(" ")}`;
    }
    showExmpc(settings.exmpc);
    showNonlinear(settings, fill);
  } catch (e) { say(`Read controller settings: ${e}`); throw e; }
}

export function setupTune() {
  $("pd-sliders").innerHTML = ["wn", "zeta"].flatMap((group) => ["x", "y", "z"].map((axis) => {
    const id = `${group}-${axis}`, value = group === "wn" ? 0.5 : 1;
    const [min, max] = PD_SLIDER[group as keyof typeof PD_SLIDER];
    return `<label class="pd-gain">${group} ${axis}<input id="${id}" type="number" min="0" step="any" value="${value}" aria-describedby="pd-range-note" />` +
      `<input id="${id}-slider" type="range" min="${min}" max="${max}" step="0.05" value="${value}" aria-label="${group} ${axis} slider" /></label>`;
  })).join("");
  for (const group of ["wn", "zeta"]) for (const axis of ["x", "y", "z"]) {
    const box = $<HTMLInputElement>(`${group}-${axis}`), slider = $<HTMLInputElement>(`${group}-${axis}-slider`);
    const [min, max] = PD_SLIDER[group as keyof typeof PD_SLIDER];
    slider.oninput = () => { box.value = slider.value; box.classList.remove("override"); };
    box.oninput = () => {
      const v = Number(box.value);
      if (Number.isFinite(v)) slider.value = String(v);  // the browser clamps it to the slider ends
      box.classList.toggle("override", Number.isFinite(v) && (v < min || v > max));
    };
  }
  const names = ["q_x", "q_y", "q_z", "w_x", "w_y", "w_z"];
  $("rw-weight-cards").innerHTML = ["lqr", "mpc", "exmpc"].map((kind) =>
    `<div class="card"><h2>${kind === "exmpc" ? "exMPC" : kind.toUpperCase()} weights</h2><div class="grid3">` +
    names.map((name, k) => `<label>Q ${name}<input id="${kind}-q-${k}" type="number" min="0" step="any" value="${k < 3 ? 100 : 10}" required /></label>`).join("") +
    `</div><div class="grid4">` + [0, 1, 2, 3].map((k) => `<label>R m${k + 1}<input id="${kind}-r-${k}" type="number" min="0" step="any" value="100" required /></label>`).join("") +
    `</div>${kind === "mpc" ? mpcConstraints() : ""}${kind === "exmpc" ? exmpcChoice() : ""}<button id="set-${kind}" class="primary wide">${kind === "mpc" ? "Apply MPC" : `Apply ${kind === "exmpc" ? "exMPC" : kind.toUpperCase()} weights`}</button><div id="${kind}-in-use" class="muted small">Confirmed: waiting for settings</div>` +
    `${kind === "mpc" ? `<div id="mpc-limits-in-use" class="muted small">Confirmed: waiting for settings</div>` : ""}` +
    `${kind === "exmpc" ? `<div id="exmpc-horizon" class="muted small">Horizon: waiting for settings</div>` : ""}</div>`,
  ).join("");
  $("set-gains").onclick = setGains;
  for (const kind of ["lqr", "mpc", "exmpc"]) $(`set-${kind}`).onclick = () => setWeights(kind);
  $("nonlinear-cards").innerHTML = nonlinearCards();
  $("set-sdre").onclick = setSdre;
  $("set-nmpc").onclick = setNmpc;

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
