// The mass balancing card of the Fly tab: setpoint, MPC / LQI, Balance,
// AMB Stop and the status (src-tauri/src/amb.rs).
import { invoke } from "@tauri-apps/api/core";
import { $, deg, fmt, num, rad, remember, say } from "../core/dom";
import { Goal } from "../core/goal";
import { live, type AmbStatus } from "../core/live";
import { prepareAutomatic } from "./masses";

const FAULT_FREE = ["", "Stop command", "goal stream closed", "masses at zero", "Home all complete"];

export const ambGoal = new Goal<AmbStatus>("amb_execute", (s) => {
  live.amb = s;
  live.ambAt = performance.now();
  if (s.state === "STOP") live.ambGoal = null;
});

function controller(): string {
  return document.querySelector<HTMLInputElement>('input[name="amb-ctrl"]:checked')!.value;
}

function mpcWeights() {
  const q = Array.from({ length: 10 }, (_, k) => num(`amb-q-${k + 1}`));
  const r = Array.from({ length: 4 }, (_, k) => num(`amb-r-${k + 1}`));
  const du_max = num("amb-du-max") / 1000;
  const d_track_tol = num("amb-track-tol") / 1000;
  if (!q.every((v) => Number.isFinite(v) && v >= 0) ||
      ![...r, du_max, d_track_tol].every((v) => Number.isFinite(v) && v > 0)) {
    throw new Error("MPC weights: Q must be finite and 0 or more; R and limits must be finite and above 0");
  }
  return { q, r, du_max, d_track_tol };
}

function lqiWeights() {
  const qx = Array.from({ length: 5 }, (_, k) => num(`amb-lqi-qx-${k + 1}`));
  const qi = [num("amb-lqi-qi-1"), num("amb-lqi-qi-2")];
  const r = num("amb-lqi-r");
  if (![...qx, ...qi].every((v) => Number.isFinite(v) && v >= 0) || !Number.isFinite(r) || r <= 0) {
    throw new Error("LQI weights: Qx and Qi must be finite and 0 or more; R must be finite and above 0");
  }
  return { qx, qi, r };
}

function savedWeights(kind: "mpc" | "lqi", read: () => unknown) {
  const fieldset = $(kind === "mpc" ? "amb-weights" : "amb-lqi-weights");
  const fields = Array.from(fieldset.querySelectorAll<HTMLInputElement>("input"));
  const status = $(`amb-${kind}-saved`);
  const key = `amb-${kind}-weights`;
  const defaults = fields.map((f) => f.value);
  const stored = remember(key);
  if (stored !== null) {
    try {
      const values = JSON.parse(stored);
      if (!values || typeof values !== "object" || Array.isArray(values) ||
          fields.some((f) => typeof values[f.id] !== "string")) throw new Error("Incomplete saved weights");
      fields.forEach((f) => (f.value = values[f.id]));
      read();
      status.textContent = "Saved on this device";
    } catch {
      fields.forEach((f, k) => (f.value = defaults[k]));
      status.textContent = "Saved weights invalid; defaults restored";
    }
  }
  fieldset.addEventListener("input", () => (status.textContent = "Unsaved changes"));
  $(`save-amb-${kind}`).onclick = () => {
    try {
      read();
      const value = JSON.stringify(Object.fromEntries(fields.map((f) => [f.id, f.value])));
      remember(key, value);
      if (remember(key) !== value) throw new Error("Device storage unavailable; weights were not saved");
      status.textContent = "Saved on this device";
      say(`${kind.toUpperCase()} weights saved on this device; Apply & Start to use them`);
    } catch (e) {
      status.textContent = "Not saved; check values or device storage";
      say(String(e));
    }
  };
}

async function balance() {
  const mode = document.querySelector<HTMLInputElement>('input[name="amb-mode"]:checked')!.value;
  const sp = mode === "z" ? [0, 0] : [num("amb-roll"), num("amb-pitch")];
  if (!sp.every((v) => Number.isFinite(v) && Math.abs(v) <= 5)) return say("Balance: roll and pitch within ±5°");
  const acc = num("amb-acc");
  if (!Number.isInteger(acc) || acc < 1 || acc > 255) return say("Balance: Acc must be an integer 1–255");
  const ctrl = controller();
  const postBalance = ctrl === "mpc" && $<HTMLInputElement>("amb-post").checked;
  try {
    const weights = mode === "xy" && ctrl === "mpc" && !postBalance ? mpcWeights() : undefined;
    const lqi_weights = mode === "xy" && ctrl === "lqi" ? lqiWeights() : undefined;
    await prepareAutomatic();
    live.ambRequested = "BALANCE";
    document.querySelectorAll<HTMLInputElement>('input[name="amb-run"]').forEach((r) => (r.checked = r.value === "BALANCE"));
    await ambGoal.start({ goal: { roll: rad(sp[0]), pitch: rad(sp[1]), controller: ctrl, post_balance: postBalance, weights, lqi_weights, mode, acc } });
    live.ambGoal = mode === "z" ? null : sp as [number, number];
    say(`AMB Balance sent, ${ctrl.toUpperCase()}`);
  } catch (e) {
    say(`AMB Balance refused: ${e}`);
  }
}

export async function ambStop() {
  live.ambRequested = "STOP";
  document.querySelectorAll<HTMLInputElement>('input[name="amb-run"]').forEach((r) => (r.checked = r.value === "STOP"));
  try {
    say(await invoke<string>("amb_stop"));
  } catch (e) {
    say(String(e));
  }
}

export async function homeAll() {
  try {
    await prepareAutomatic();
    live.ambRequested = "BALANCE";
    await ambGoal.start({ goal: { roll: 0, pitch: 0, controller: "mpc", post_balance: false, home_all: true } });
    live.ambGoal = null;
    say("Home all sent; AMB Stop or STOP ALL cancels the move");
  } catch (e) {
    say(`Home all refused: ${e}`);
  }
}

export function showAmb() {
  const s = live.amb;
  const pending = !!live.ambRequested && live.ambRequested !== s?.state;
  $("amb-confirmation").textContent = !s || performance.now() - live.ambAt > 1000
    ? "Confirmed state: feedback unavailable" : `Requested: ${live.ambRequested === "BALANCE" ? "Start" : live.ambRequested ?? "—"} · confirmed: ${s.state === "STOP" ? "Stop" : "Start"}${pending ? " · mismatch" : ""}`;
  $("amb-confirmation").classList.toggle("pending", pending);
  $("amb-stream").textContent = ambGoal.streamText(s?.seq);
  if (!s) return;
  $("amb-mode-confirmed").textContent = s.mode ?? "—";
  $("amb-acc-confirmed").textContent = s.acc ? String(s.acc) : "—";
  $("amb-com").textContent = s.com_est?.map((v) => fmt(v, 6, true)).join("  ") || "—";
  $("amb-com-source").textContent = s.com_identified ? "Least Square estimate" : "Nominal geometry; Z waits for an observable 60 s batch";
  $("amb-state").textContent = s.homing ? "HOMING" : s.zeroing ? "ZEROING" : s.state;
  $("amb-state").dataset.state = s.state;
  $("amb-step").textContent = s.homing ? "homing all four motors" : s.zeroing ? "moving masses to 0 0 0 0" : s.centering ? "centering at 0.20 m" : `${s.controller} ${s.cycle}`;
  $("amb-tracking").textContent = s.tracking ? "yes" : "no, holding targets";
  $("amb-tracking").classList.toggle("warn", !s.tracking);
  const est = [s.roll_est, s.pitch_est].map((v) => fmt(v === null ? null : deg(v), 2, true));
  $("amb-estimate").textContent = est.join("  ");
  $("amb-targets").textContent = s.targets.map((t) => fmt(t, 3)).join("  ") || "—";
  $("amb-busy").textContent = s.busy.map((k) => `M${k}`).join(" ") || "—";
  $("amb-reason").textContent = s.reason || "—";
  $("amb-reason").classList.toggle("fault", s.state === "STOP" && !FAULT_FREE.includes(s.reason));
}

export function setupAmb() {
  savedWeights("mpc", mpcWeights);
  savedWeights("lqi", lqiWeights);
  $("balance").onclick = balance;
  $("amb-stop").onclick = ambStop;
  $("amb-home").onclick = homeAll;
  document.querySelectorAll<HTMLInputElement>('input[name="amb-run"]').forEach((radio) => {
    radio.onchange = () => radio.value === "STOP" ? ambStop() : balance();
  });
  $("amb-use").onclick = () => {
    const a = live.attitude;
    if (!a || a.roll === null || a.pitch === null) return say("Use current: no attitude yet");
    $<HTMLInputElement>("amb-roll").value = deg(a.roll).toFixed(2);
    $<HTMLInputElement>("amb-pitch").value = deg(a.pitch).toFixed(2);
    say("AMB setpoint = the roll, pitch of now");
  };
  const post = $<HTMLInputElement>("amb-post");
  const updateWeights = () => {
    const z = document.querySelector<HTMLInputElement>('input[name="amb-mode"]:checked')!.value === "z";
    post.disabled = z || controller() === "lqi";
    $<HTMLFieldSetElement>("amb-weights").disabled = z || post.disabled || post.checked;
    $<HTMLFieldSetElement>("amb-lqi-weights").disabled = z || controller() !== "lqi";
    for (const id of ["amb-roll", "amb-pitch", "amb-use"]) $<HTMLInputElement>(id).disabled = z;
    document.querySelectorAll<HTMLInputElement>('input[name="amb-ctrl"]').forEach((r) => (r.disabled = z));
  };
  document.querySelectorAll<HTMLInputElement>('input[name="amb-ctrl"]').forEach((r) =>
    r.addEventListener("change", updateWeights),
  );
  post.addEventListener("change", updateWeights);
  document.querySelectorAll<HTMLInputElement>('input[name="amb-mode"]').forEach((r) => r.addEventListener("change", updateWeights));
  updateWeights();
}
