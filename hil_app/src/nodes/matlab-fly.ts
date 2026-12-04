// The Plot tab's "Fly MATLAB pass": the rig flies the MATLAB pass
// (core/replay.ts) from the moment it is pressed, not at its UTC, so the
// controller's tracking can be plotted against the dashed setpoint. Each
// SEND_MS a MoveTo goes to the angle between the samples, roll and pitch
// scaled by the Fly tab's Scale. The Orbit tab follows the same clock. RW
// Stop, STOP ALL, any other RW goal, a fault, a lost goal stream, the link
// closing or the app going to the background ends it; it never sends again
// after one.
import { invoke } from "@tauri-apps/api/core";
import { $, fmt, num, rad, remember, say } from "../core/dom";
import { live } from "../core/live";
import { attitudeAt, endFlight, FLY_SPEEDS, matlabPass, replayNow, setReplaySpeed, startReplay } from "../core/replay";
import { isConnected } from "../link";
import { showFlight } from "../tabs/attitude-preview";
import { stopPass } from "./pass";
import { controller, rwGoal, rwStop } from "./rw";

/** deg, as for the live pass: the node faults at 30 (rw_control.MAX_TILT) */
const TILT_MAX_DEG = 25;
/** ms between MoveTo goals: smooth at ×5 without a goal per frame */
const SEND_MS = 200;

const phase = { nadir: "Nadir", slew: "Slew", track: "Tracking" };

let timer = 0;
let gen = 0; // +1 per start and stop: a goal that lands after its flight ended is late
let inflight: Promise<void> | null = null;
let stopAfterSend = false;
let starting = false;

const clock = (s: number) => `${Math.floor(s / 60)}:${String(Math.floor(s % 60)).padStart(2, "0")}`;

function speed() {
  const v = Number($<HTMLSelectElement>("plot-fly-speed").value);
  return FLY_SPEEDS.includes(v) ? v : 1;
}

/** Ends the flight; resolves once the goal it was sending, if any, is in */
export function stopMatlabFly(why?: string, stopLateGoal = false): Promise<void> | undefined {
  gen++;
  if (inflight && stopLateGoal) stopAfterSend = true;
  if (timer) {
    clearInterval(timer);
    timer = 0;
    endFlight();
    $("plot-fly").textContent = "Fly MATLAB pass";
    $("plot-fly").classList.replace("danger", "primary");
    if (why) {
      say(why);
      $("plot-fly-now").textContent = why;
    }
  }
  return inflight?.catch(() => {});
}

async function fly() {
  if (timer) return void stopMatlabFly("MATLAB flight cancelled; a running goal keeps its last angle");
  if (starting || inflight || $<HTMLButtonElement>("set-failures").disabled) return;
  if (!isConnected()) return say("MATLAB flight: connect to the rig first");
  const scale = num("pass-scale");
  if (!(scale > 0 && scale <= 1)) return say("MATLAB flight: Scale in the Fly tab must be above 0 and at most 1");
  const my = ++gen;
  starting = true;
  let samples;
  try {
    samples = await matlabPass();
    await stopPass(); // a live pass's last goal lands before this flight starts
  } catch (e) {
    if (my === gen) say(`MATLAB flight: ${e}`);
    return;
  } finally {
    starting = false;
  }
  if (my !== gen || document.hidden || !isConnected()) return say("MATLAB flight cancelled");
  const peak = scale * Math.max(...samples.map((s) => Math.max(Math.abs(s.roll), Math.abs(s.pitch))));
  if (peak > TILT_MAX_DEG) return say(`MATLAB flight: peak ${fmt(peak, 1)}° is past ${TILT_MAX_DEG}°, lower the Scale`);

  const ctrl = controller();
  const total = samples[samples.length - 1].t - samples[0].t;
  let sent = false;
  const step = async () => {
    if (my !== gen || inflight) return; // ended, or the last send is still on its way
    const now = replayNow();
    if (!now?.flight) return void stopMatlabFly("MATLAB flight ended");
    if (sent && (!rwGoal.running || live.rw?.state === "STOP")) {
      return void stopMatlabFly(`MATLAB flight stopped: ${rwGoal.error || live.rw?.reason || "the RW goal ended"}`);
    }
    const a = attitudeAt(samples, now.t);
    const [roll, pitch] = [a.roll * scale, a.pitch * scale];
    stopAfterSend = false;
    inflight = rwGoal.start({ goal: { mode: "moveto", controller: ctrl, roll: rad(roll), pitch: rad(pitch), yaw: 0 } })
      .finally(async () => {
        // a Stop may arrive before the Execute that was already on its way
        if (stopAfterSend && isConnected()) await invoke("rw_stop").catch((e) => say(String(e)));
      }).catch(async (e) => {
        if (my !== gen) return;
        stopMatlabFly(`MATLAB flight refused: ${e}`);
        await rwStop();
      });
    try {
      await inflight;
    } finally {
      inflight = null;
    }
    if (my !== gen) return;
    if (!sent) {
      sent = true;
      live.rwRequested = "MOVETO";
      document.querySelectorAll<HTMLInputElement>('input[name="rw-state"]').forEach((r) => (r.checked = r.value === "MOVETO"));
    }
    live.rwGoal = [roll, pitch, 0];
    const elapsed = now.t - samples[0].t;
    $("plot-fly-now").textContent = `${phase[a.mode]} · ${clock(elapsed)} / ${clock(total)} of the pass · ×${now.speed} · ` +
      `roll ${fmt(roll, 1, true)}° pitch ${fmt(pitch, 1, true)}°`;
    if (now.finished) stopMatlabFly(`MATLAB flight done; the rig holds roll ${fmt(roll, 1, true)}° pitch ${fmt(pitch, 1, true)}°`);
  };
  startReplay(samples, speed(), true);
  showFlight();
  timer = window.setInterval(step, SEND_MS);
  $("plot-fly").textContent = "Cancel flight";
  $("plot-fly").classList.replace("primary", "danger");
  say(`MATLAB flight running, ${ctrl.toUpperCase()} ×${speed()}, ${clock(total / speed())} long, peak ${fmt(peak, 1)}° at Scale ×${scale}`);
  step();
}


export function setupMatlabFly() {
  const select = $<HTMLSelectElement>("plot-fly-speed");
  select.innerHTML = FLY_SPEEDS.map((v) => `<option value="${v}">×${v}</option>`).join("");
  const saved = Number(remember("plot-fly-speed"));
  select.value = String(FLY_SPEEDS.includes(saved) ? saved : 1);
  select.onchange = () => {
    remember("plot-fly-speed", select.value);
    if (timer) {
      setReplaySpeed(speed()); // the flight goes on from its second at the new speed
      say(`MATLAB flight speed ×${speed()}`);
    }
  };
  $("plot-fly").onclick = () => fly();
  // the Scale is the Fly tab's; saved values are set without an event, so read it on open too
  const showScale = () => { $("plot-fly-scale").textContent = `×${$<HTMLInputElement>("pass-scale").value}`; };
  $("pass-scale").addEventListener("input", showScale);
  $("plot-rw").addEventListener("toggle", showScale);
  showScale();
}
