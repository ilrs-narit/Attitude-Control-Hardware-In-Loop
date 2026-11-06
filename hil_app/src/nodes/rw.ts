// The reaction wheel card of the Fly tab: controller, Hover, MoveTo, RW Stop
// and the status (src-tauri/src/rw.rs). Manual is in tune.ts.
import { invoke } from "@tauri-apps/api/core";
import { $, deg, fmt, num, rad, say } from "../core/dom";
import { Goal } from "../core/goal";
import { live, type RwStatus } from "../core/live";

const FAULT_FREE = ["", "Stop command", "goal stream closed"];

export const rwGoal = new Goal<RwStatus>("rw_execute", (s) => {
  live.rw = s;
  if (s.state === "STOP" || s.state === "MANUAL") live.rwGoal = null;
});

function controller(): string {
  return document.querySelector<HTMLInputElement>('input[name="rw-ctrl"]:checked')!.value;
}

/** Starts an RW goal; Manual comes from tune.ts with its torques */
export async function rwExecute(mode: "hover" | "moveto" | "manual", torques = [0, 0, 0, 0]) {
  const sp = [num("sp-roll"), num("sp-pitch"), num("sp-yaw")];
  if (mode === "moveto" && !sp.every(Number.isFinite)) return say("MoveTo: fill in roll, pitch, yaw");
  const [roll, pitch, yaw] = mode === "moveto" ? sp.map(rad) : [0, 0, 0];
  const ctrl = controller();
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
  try {
    say(await invoke<string>("rw_stop"));
  } catch (e) {
    say(String(e));
  }
}

export function showRw() {
  const s = live.rw;
  $("rw-stream").textContent = rwGoal.streamText(s?.seq);
  if (!s) return;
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
  $("hover").onclick = () => rwExecute("hover").catch(() => {});
  $("moveto").onclick = () => rwExecute("moveto").catch(() => {});
  $("rw-stop").onclick = rwStop;
}
