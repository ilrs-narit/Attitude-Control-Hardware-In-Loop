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
  try {
    const g = await invoke<{ wn: number[]; zeta: number[] }>("set_pd_gains", { gains });
    $("gains-in-use").textContent = `in use: wn ${g.wn.map((v) => fmt(v, 2)).join(" ")}, zeta ${g.zeta.map((v) => fmt(v, 2)).join(" ")}`;
    say("PD gains set");
  } catch (e) {
    say(`PD gains refused: ${e}`);
  }
}

async function setWeights() {
  const axes = ["x", "y", "z"];
  const weights = { q_att: axes.map((a) => num(`q-att-${a}`)), q_rate: axes.map((a) => num(`q-rate-${a}`)), r: num("lqr-r") };
  try {
    const w = await invoke<{ q_att: number[]; q_rate: number[]; r: number }>("set_lqr_weights", { weights });
    $("lqr-in-use").textContent = `in use: Q att ${w.q_att.join(" ")}, Q rate ${w.q_rate.join(" ")}, R ${w.r}`;
    say("LQR weights set");
  } catch (e) {
    say(`LQR weights refused: ${e}`);
  }
}

export function setupTune() {
  $("set-gains").onclick = setGains;
  $("set-lqr").onclick = setWeights;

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
