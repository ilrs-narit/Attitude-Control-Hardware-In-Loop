// The mass balancing card of the Fly tab: setpoint, MPC / LQI, Balance,
// AMB Stop and the status (src-tauri/src/amb.rs).
import { invoke } from "@tauri-apps/api/core";
import { $, deg, fmt, num, rad, say } from "../core/dom";
import { Goal } from "../core/goal";
import { live, type AmbStatus } from "../core/live";

const FAULT_FREE = ["", "Stop command", "goal stream closed", "masses at zero", "Home all complete"];

export const ambGoal = new Goal<AmbStatus>("amb_execute", (s) => {
  live.amb = s;
  if (s.state === "STOP") live.ambGoal = null;
});

function controller(): string {
  return document.querySelector<HTMLInputElement>('input[name="amb-ctrl"]:checked')!.value;
}

async function balance() {
  const sp = [num("amb-roll"), num("amb-pitch")];
  if (!sp.every((v) => Number.isFinite(v) && Math.abs(v) <= 5)) return say("Balance: roll and pitch within ±5°");
  const ctrl = controller();
  const postBalance = ctrl === "mpc" && $<HTMLInputElement>("amb-post").checked;
  try {
    await ambGoal.start({ goal: { roll: rad(sp[0]), pitch: rad(sp[1]), controller: ctrl, post_balance: postBalance } });
    live.ambGoal = sp as [number, number];
    say(`AMB Balance sent, ${ctrl.toUpperCase()}`);
  } catch (e) {
    say(`AMB Balance refused: ${e}`);
  }
}

export async function ambStop() {
  try {
    say(await invoke<string>("amb_stop"));
  } catch (e) {
    say(String(e));
  }
}

async function homeAll() {
  try {
    await ambGoal.start({ goal: { roll: 0, pitch: 0, controller: "mpc", post_balance: false, home_all: true } });
    live.ambGoal = null;
    say("Home all sent; AMB Stop or STOP ALL cancels the move");
  } catch (e) {
    say(`Home all refused: ${e}`);
  }
}

export function showAmb() {
  const s = live.amb;
  $("amb-stream").textContent = ambGoal.streamText(s?.seq);
  if (!s) return;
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
  $("balance").onclick = balance;
  $("amb-stop").onclick = ambStop;
  $("amb-home").onclick = homeAll;
  $("amb-use").onclick = () => {
    const a = live.attitude;
    if (!a || a.roll === null || a.pitch === null) return say("Use current: no attitude yet");
    $<HTMLInputElement>("amb-roll").value = deg(a.roll).toFixed(2);
    $<HTMLInputElement>("amb-pitch").value = deg(a.pitch).toFixed(2);
    say("AMB setpoint = the roll, pitch of now");
  };
  const post = $<HTMLInputElement>("amb-post");
  document.querySelectorAll<HTMLInputElement>('input[name="amb-ctrl"]').forEach((r) =>
    r.addEventListener("change", () => (post.disabled = controller() === "lqi")),
  );
}
