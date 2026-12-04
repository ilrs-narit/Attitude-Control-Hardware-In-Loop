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

// Q10, R, du_max and d_track_tol of one panel: "amb-" MPC, "amb-lqi-" LQI (MainLQI4)
function weightsOf(prefix: string, name: string) {
  const q = Array.from({ length: 10 }, (_, k) => num(`${prefix}q-${k + 1}`));
  const r = Array.from({ length: 4 }, (_, k) => num(`${prefix}r-${k + 1}`));
  const du_max = num(`${prefix}du-max`) / 1000;
  const d_track_tol = num(`${prefix}track-tol`) / 1000;
  if (!q.every((v) => Number.isFinite(v) && v >= 0) ||
      ![...r, du_max, d_track_tol].every((v) => Number.isFinite(v) && v > 0)) {
    throw new Error(`${name} weights: Q must be finite and 0 or more; R and limits must be finite and above 0`);
  }
  return { q, r, du_max, d_track_tol };
}
const mpcWeights = () => weightsOf("amb-", "MPC");
const lqiWeights = () => weightsOf("amb-lqi-", "LQI");

// Z least squares (LeastSquare.m): Kr x y z, batch and sample period s, limits mm on the page
function zSettings() {
  const kr = [1, 2, 3].map((k) => num(`amb-z-kr-${k}`));
  const batch_s = num("amb-z-batch-s");
  const period_s = num("amb-z-period-s");
  const du_max = num("amb-z-du-max") / 1000;
  const d_track_tol = num("amb-z-track-tol") / 1000;
  if (!kr.every((v) => Number.isFinite(v) && v > 0 && v <= 1) || !(batch_s >= 5 && batch_s <= 600) ||
      !(period_s >= 0.1 && period_s <= 1) || ![du_max, d_track_tol].every((v) => Number.isFinite(v) && v > 0)) {
    throw new Error("Z settings: Kr in (0, 1], batch 5–600 s, sample period 0.1–1 s, limits above 0");
  }
  return { kr, batch_s, period_s, du_max, d_track_tol };
}

function rlsSettings() {
  const vector = (id: string) => {
    const value = $<HTMLInputElement>(id).value.trim();
    return value ? value.split(/[\s,]+/).map(Number) : [];
  };
  const rails = [1, 2, 3, 4].map((k) => vector(`amb-rls-rail-${k}`));
  if (rails.some((axis) => axis.length !== 3 || !(Math.abs(Math.hypot(...axis) - 1) <= 1e-6))) {
    throw new Error("RLS requires a body-frame XYZ unit vector for each rail");
  }
  const wheel_inertia = vector("amb-rls-inertia");
  if (wheel_inertia.length && (wheel_inertia.length !== 4 ||
      !wheel_inertia.every((v) => Number.isFinite(v) && v > 0))) {
    throw new Error("Wheel inertia requires four positive values in motor order");
  }
  const com = vector("amb-rls-com");
  if (com.length !== 3 || !com.every(Number.isFinite)) {
    throw new Error("Target CoM requires three finite values in millimetres");
  }
  const tuning: Record<string, number> = {};
  $<HTMLFieldSetElement>("amb-rls-settings").querySelectorAll<HTMLInputElement>("[data-rls-setting]").forEach((field) => {
    if (field.validity.badInput) throw new Error("Enter a number for each RLS override");
    if (!field.value.trim()) return;
    const value = field.valueAsNumber * Number(field.dataset.scale);
    if (!Number.isFinite(value) || value <= 0) throw new Error("RLS overrides must be positive and finite");
    tuning[field.dataset.rlsSetting!] = value;
  });
  if ((tuning.max_s ?? 60) <= (tuning.min_s ?? 10)) throw new Error("RLS timeout must exceed minimum identification time");
  if ((tuning.gain ?? 0.1) > 1 || (tuning.max_step ?? 0.002) > 0.002) {
    throw new Error("RLS correction gain is limited to 1 and maximum movement to 2 mm per rail");
  }
  return { rail_axes: [0, 1, 2].flatMap((axis) => rails.map((rail) => rail[axis])),
    wheel_inertia, desired_com: com.map((v) => v / 1000), ...tuning };
}

const FIELDSETS = { mpc: "amb-weights", lqi: "amb-lqi-weights", z: "amb-z-settings", rls: "amb-rls-settings" };

function savedWeights(kind: keyof typeof FIELDSETS, read: () => unknown) {
  const fieldset = $(FIELDSETS[kind]);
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
  const sp = mode === "xy" ? [num("amb-roll"), num("amb-pitch")] : [0, 0];
  if (!sp.every((v) => Number.isFinite(v) && Math.abs(v) <= 5)) return say("Balance: roll and pitch within ±5°");
  const acc = num("amb-acc");
  if (!Number.isInteger(acc) || acc < 1 || acc > 255) return say("Balance: Acc must be an integer 1–255");
  const ctrl = controller();
  const postBalance = mode === "xy" && ctrl === "mpc" && $<HTMLInputElement>("amb-post").checked;
  try {
    const weights = mode !== "xy" || postBalance ? undefined : ctrl === "lqi" ? lqiWeights() : mpcWeights();
    const z = mode === "z" ? zSettings() : undefined;
    const rls = mode === "rls" ? rlsSettings() : undefined;
    await prepareAutomatic();
    live.ambRequested = "BALANCE";
    document.querySelectorAll<HTMLInputElement>('input[name="amb-run"]').forEach((r) => (r.checked = r.value === "BALANCE"));
    await ambGoal.start({ goal: { roll: rad(sp[0]), pitch: rad(sp[1]), controller: ctrl, post_balance: postBalance, weights, z, rls, mode, acc } });
    live.ambGoal = mode === "xy" ? sp as [number, number] : null;
    say(`AMB Balance sent, ${(mode === "xy" ? ctrl : mode).toUpperCase()}`);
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
  const rls = s.rls;
  for (const id of ["amb-rls-status", "amb-rls-status-label", "amb-rls-estimate", "amb-rls-estimate-label"]) {
    $(id).hidden = !rls;
  }
  if (rls) {
    $("amb-com-source").textContent = s.com_identified ? "RLS convergence checks passed"
      : rls.windows ? "RLS estimate, collecting evidence" : "Waiting for observations";
    $("amb-rls-status").textContent = `${rls.phase} · rank ${rls.rank}/9 · ${rls.windows} windows · ${rls.adjustments} moves · ${rls.detail}`;
    const sigma = rls.com_std.map((v) => fmt(v === null ? null : v * 1000, 3)).join(" / ");
    $("amb-rls-estimate").textContent = rls.inertia.length
      ? `CoM σ XYZ (mm): ${sigma} · Jxx/Jyy/Jzz/Jxy/Jxz/Jyz (kg·m²): ${rls.inertia.map((v) => fmt(v, 4)).join(" / ")}`
      : "Waiting for observations";
  }
  const z = s.mode === "z" && s.state !== "STOP";
  const span = s.z_tilt_span?.length === 2 ? ` · tilt span ${fmt(s.z_tilt_span[0], 2)}° / ${fmt(s.z_tilt_span[1], 2)}°` : "";
  $("amb-z-batch").textContent = z
    ? `${fmt(s.z_batch_s ?? 0, 1)} of ${fmt(s.z_batch_target_s || 60, 0)} s · ${s.z_samples ?? 0} samples, one per ${fmt(s.z_period_s || 0.25, 2)} s`
    : "—";
  $("amb-z-confirmed").textContent = z && s.z_kr?.length === 3 ? `Kr ${s.z_kr.map((v) => fmt(v, 3)).join(" / ")}` : "—";
  $("amb-z-observability").textContent = !z ? "—" : s.z_rank === 3
    ? `rank 3 · condition ${(s.z_condition ?? 0).toExponential(1)} (needs < 1e6)${span}`
    : `rank ${s.z_rank ?? 0} of 3: swing in roll and pitch${span}`;
  $("amb-z-note").textContent = z ? s.z_note || "collecting" : "—";
  $("amb-z-result").textContent = s.z_result || "—";
  $("amb-state").textContent = s.homing ? "HOMING" : s.zeroing ? "ZEROING" : s.state;
  $("amb-state").dataset.state = s.state;
  $("amb-step").textContent = s.homing ? "homing all four motors" : s.zeroing ? "moving masses to 0 0 0 0" : s.centering ? "centering at 0.20 m" : `${s.controller} ${s.cycle}`;
  $("amb-tracking").textContent = s.tracking ? "yes" : "no, holding targets";
  if (rls) {
    $("amb-step").textContent = `RLS · ${rls.adjustments} moves`;
    $("amb-tracking").textContent = rls.phase;
  }
  $("amb-tracking").classList.toggle("warn", !s.tracking);
  const est = [s.roll_est, s.pitch_est].map((v) => fmt(v === null ? null : deg(v), 2, true));
  $("amb-estimate").textContent = est.join("  ");
  $("amb-targets").textContent = s.targets.map((t) => fmt(t, 3)).join("  ") || "—";
  $("amb-busy").textContent = s.busy.map((k) => `M${k}`).join(" ") || "—";
  $("amb-reason").textContent = s.reason || "—";
  $("amb-reason").classList.toggle("fault", s.state === "STOP" &&
    !(rls?.phase === "complete" && s.reason === rls.detail) && !FAULT_FREE.includes(s.reason));
}

export function setupAmb() {
  savedWeights("mpc", mpcWeights);
  savedWeights("lqi", lqiWeights);
  savedWeights("z", zSettings);
  savedWeights("rls", rlsSettings);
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
    const mode = document.querySelector<HTMLInputElement>('input[name="amb-mode"]:checked')!.value;
    const xy = mode === "xy";
    post.disabled = !xy || controller() === "lqi";
    $<HTMLFieldSetElement>("amb-weights").disabled = post.disabled || post.checked;
    $<HTMLFieldSetElement>("amb-lqi-weights").disabled = !xy || controller() !== "lqi";
    $<HTMLFieldSetElement>("amb-z-settings").disabled = mode !== "z";
    const rls = $<HTMLFieldSetElement>("amb-rls-settings");
    rls.hidden = rls.disabled = mode !== "rls";
    for (const id of ["amb-roll", "amb-pitch", "amb-use"]) $<HTMLInputElement>(id).disabled = !xy;
    document.querySelectorAll<HTMLInputElement>('input[name="amb-ctrl"]').forEach((r) => (r.disabled = !xy));
  };
  document.querySelectorAll<HTMLInputElement>('input[name="amb-ctrl"]').forEach((r) =>
    r.addEventListener("change", updateWeights),
  );
  post.addEventListener("change", updateWeights);
  document.querySelectorAll<HTMLInputElement>('input[name="amb-mode"]').forEach((r) => r.addEventListener("change", updateWeights));
  updateWeights();
}
