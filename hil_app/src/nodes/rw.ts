// The reaction wheel card of the Fly tab: controller, Hover, MoveTo, RW Stop
// and the status (src-tauri/src/rw.rs). Manual is in tune.ts.
import { invoke } from "@tauri-apps/api/core";
import { $, deg, fmt, num, rad, say } from "../core/dom";
import { Goal } from "../core/goal";
import { live, type RwStatus } from "../core/live";
import { isConnected } from "../link";
import { setupPass, stopPass } from "./pass";

const FAULT_FREE = ["", "Stop command", "goal stream closed"];

export const rwGoal = new Goal<RwStatus>("rw_execute", (s) => {
  live.rw = s;
  live.rwAt = performance.now();
  if (s.state === "STOP" || s.state === "MANUAL") live.rwGoal = null;
});

export function controller(): string {
  return document.querySelector<HTMLInputElement>('input[name="rw-ctrl"]:checked')!.value;
}

/** Starts an RW goal; Manual comes from tune.ts with its torques */
export async function rwExecute(mode: "hover" | "moveto" | "manual", torques = [0, 0, 0, 0]) {
  await stopPass(); // the pass's last goal lands before this one
  if ($<HTMLButtonElement>("set-failures").disabled) throw new Error("Wheel Fail is still applying");
  const sp = [num("sp-roll"), num("sp-pitch"), num("sp-yaw")];
  if (mode === "moveto" && !sp.every(Number.isFinite)) return say("MoveTo: fill in roll, pitch, yaw");
  const [roll, pitch, yaw] = mode === "moveto" ? sp.map(rad) : [0, 0, 0];
  const ctrl = controller();
  live.rwRequested = mode.toUpperCase();
  document.querySelectorAll<HTMLInputElement>('input[name="rw-state"]').forEach((r) => (r.checked = r.value === live.rwRequested));
  try {
    await rwGoal.start({ goal: { mode, controller: ctrl, roll, pitch, yaw, torques } });
    live.rwGoal = mode === "manual" ? null : ([roll, pitch, yaw].map(deg) as [number, number, number]);
    say(mode === "manual" ? "RW Manual running" : `RW ${mode} sent, ${ctrl.toUpperCase()}`);
  } catch (e) {
    say(`RW ${mode} refused: ${e}`);
    throw e;
  }
}

export async function rwStop() {
  stopPass(undefined, true);
  live.rwRequested = "STOP";
  document.querySelectorAll<HTMLInputElement>('input[name="rw-state"]').forEach((r) => (r.checked = r.value === "STOP"));
  try {
    say(await invoke<string>("rw_stop"));
  } catch (e) {
    say(String(e));
  }
}

export function showRw() {
  const s = live.rw;
  const pending = !!live.rwRequested && live.rwRequested !== s?.state;
  $("rw-confirmation").textContent = !s || performance.now() - live.rwAt > 1000
    ? "Confirmed state: feedback unavailable" : `Requested: ${live.rwRequested ?? "—"} · confirmed: ${s.state}${pending ? " · mismatch" : ""}`;
  $("rw-confirmation").classList.toggle("pending", pending);
  $("rw-stream").textContent = rwGoal.streamText(s?.seq);
  if (!s) { $("failure-confirmation").textContent = "Confirmed failures: feedback unavailable"; return; }
  ["x", "y", "z"].forEach((axis, k) => {
    $(`rw-torque-${axis}`).textContent = fmt(s.torque[k] == null ? null : s.torque[k]! * 1000, 2, true);
  });
  const failedDraft = [1, 2, 3, 4].map((k) => $<HTMLInputElement>(`fail-${k}`).checked);
  const mismatch = failedDraft.some((v, k) => v !== s.failed?.[k]);
  $("failure-confirmation").textContent = (s.failed?.length === 4
    ? `Confirmed failures: ${s.failed.map((failed, k) => failed ? `M${k + 1}` : "").filter(Boolean).join(", ") || "none"}`
    : "Confirmed failures: backend has no feedback") + (mismatch ? " · selection mismatch" : "");
  $("failure-confirmation").classList.toggle("pending", mismatch);
  $("rw-state").textContent = s.state;
  $("rw-state").dataset.state = s.state;
  $("rw-holding").textContent = s.holding ? "yes" : "no";
  $("rw-holding").classList.toggle("good", s.holding);
  $("rw-ctrl").textContent = s.state === "STOP" || s.state === "MANUAL" ? "—" : s.controller;
  $("rw-goal").textContent = String(s.goal);
  $("rw-torque").textContent = s.torque.map((t) => fmt(t === null ? null : t * 1000, 2, true)).join("  ");
  $("rw-reason").textContent = s.reason || "—";
  $("rw-reason").classList.toggle("fault", s.state === "STOP" && !FAULT_FREE.includes(s.reason));
}

export function setupRw() {
  document.querySelectorAll<HTMLInputElement>('input[name="rw-state"]').forEach((radio) => {
    radio.onchange = () => {
      if (radio.value === "STOP") rwStop();
      else rwExecute(radio.value === "HOVER" ? "hover" : "moveto").catch(() => {});
    };
  });
  $("moveto").onclick = () => rwExecute("moveto").catch(() => {});
  $("rw-stop").onclick = rwStop;
  setupPass();
  $("set-failures").onclick = async () => {
    const button = $<HTMLButtonElement>("set-failures");
    button.disabled = true;
    const late = stopPass();
    try {
      const failed = [1, 2, 3, 4].map((k) => $<HTMLInputElement>(`fail-${k}`).checked);
      if (late) await late;
      if (!isConnected()) return say("Wheel Fail: connect to the rig first");
      await invoke<boolean[]>("set_wheel_failures", { failed });
      live.rwRequested = "STOP";
      document.querySelectorAll<HTMLInputElement>('input[name="rw-state"]').forEach((r) => (r.checked = r.value === "STOP"));
      say(failed.some(Boolean)
        ? "Wheel Fail confirmed. Reapply MPC/exMPC weights before restarting. SDRE and NMPC need all four wheels."
        : "Wheel Fail confirmed. Reapply MPC/exMPC/SDRE/NMPC settings before restarting.");
    } catch (e) {
      if (late && isConnected()) await rwStop();
      say(`Wheel Fail refused: ${e}`);
    }
    finally { button.disabled = false; }
  };
}
