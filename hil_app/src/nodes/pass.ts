// THEOS-2 pass in the RW card: the pass over the TT&C station from
// src-tauri/src/aocs.rs (the port of AOCS_package/Thoes2.m), fed to the rig
// as one MoveTo goal a second, roll and pitch scaled to stay inside the air
// bearing. RW Stop, STOP ALL, any other RW goal, a fault or a lost goal
// stream ends the feed; it never sends again after one.
import { invoke } from "@tauri-apps/api/core";
import { $, fmt, num, rad, say } from "../core/dom";
import { live } from "../core/live";
import { controller, rwGoal } from "./rw";

/** deg, the scaled pass may not tilt the rig more; the node faults at 30 (rw_control.MAX_TILT) */
const TILT_MAX_DEG = 25;

type Sample = {
  t: number; mode: "nadir" | "slew" | "track"; roll: number; pitch: number; off_nadir: number;
  elevation: number; range_km: number; lat: number; lon: number; alt_km: number;
};
type Pass = { aos: number; los: number; samples: Sample[] };

let timer = 0;
let gen = 0; // +1 per start and stop: a goal that lands after its feed ended is late
let inflight: Promise<unknown> | null = null;
let searching = false;

const utc = (t: number) => `${new Date(t * 1000).toISOString().slice(11, 19)}Z`;

/** Ends the feed; resolves once the goal it was sending, if any, is in */
export function stopPass(why?: string): Promise<unknown> {
  gen++;
  if (timer) {
    clearInterval(timer);
    timer = 0;
    $("pass-fly").textContent = "Fly pass";
    if (why) say(why);
  }
  return inflight?.catch(() => {}) ?? Promise.resolve();
}

async function flyPass() {
  if (timer) return void stopPass("THEOS-2 pass stopped, the rig holds the last angle");
  if (searching) return;
  const scale = num("pass-scale");
  if (!(scale > 0 && scale <= 1)) return say("THEOS-2 pass: scale must be above 0 and at most 1");
  const start = Date.parse(`${$<HTMLInputElement>("pass-start").value}Z`);
  if (!Number.isFinite(start)) return say("THEOS-2 pass: fill in the start (UTC)");
  // a Stop, another goal or the app going away during the search cancels it
  const my = ++gen;
  let pass: Pass;
  searching = true;
  say("THEOS-2 pass: looking for the pass…");
  try {
    pass = await invoke<Pass>("theos2_pass", { start: Math.floor(start / 1000) });
  } catch (e) {
    return say(`THEOS-2 pass: ${e}`);
  } finally {
    searching = false;
  }
  if (my !== gen || document.hidden) return say("THEOS-2 pass cancelled");
  const peak = scale * Math.max(...pass.samples.map((s) => Math.max(Math.abs(s.roll), Math.abs(s.pitch))));
  $("pass-summary").textContent =
    `AOS ${utc(pass.aos)} · LOS ${utc(pass.los)} (${pass.los - pass.aos + 1} s) · peak ${fmt(peak, 1)}° at ×${scale}`;
  if (peak > TILT_MAX_DEG) return say(`THEOS-2 pass: peak ${fmt(peak, 1)}° is past ${TILT_MAX_DEG}°, lower the scale`);

  const ctrl = controller();
  const t0 = performance.now();
  let sent = false;
  const step = async () => {
    if (my !== gen || inflight) return; // ended, or the last send is still on its way
    const s = pass.samples[Math.floor((performance.now() - t0) / 1000)];
    if (!s) return void stopPass("THEOS-2 pass done, the rig holds nadir");
    if (sent && (!rwGoal.running || live.rw?.state === "STOP")) {
      return void stopPass(`THEOS-2 pass stopped: ${rwGoal.error || live.rw?.reason || "the RW goal ended"}`);
    }
    const [roll, pitch] = [s.roll * scale, s.pitch * scale];
    inflight = rwGoal.start({ goal: { mode: "moveto", controller: ctrl, roll: rad(roll), pitch: rad(pitch), yaw: 0 } });
    try {
      await inflight;
      sent = true;
    } catch (e) {
      if (my === gen) stopPass(`THEOS-2 pass refused: ${e}`);
      return;
    } finally {
      inflight = null;
    }
    if (my !== gen) {
      // a Stop came while this goal was on its way and may have landed first
      if (live.rwRequested === "STOP") invoke("rw_stop").catch(() => {});
      return;
    }
    live.rwGoal = [roll, pitch, 0];
    $("pass-now").textContent = `${utc(s.t)} ${s.mode} · roll ${fmt(roll, 1, true)}° pitch ${fmt(pitch, 1, true)}° · ` +
      `el ${fmt(s.elevation, 1, true)}° · ${fmt(s.lat, 2, true)}° ${fmt(s.lon, 2, true)}° ${fmt(s.alt_km, 0)} km`;
  };
  live.rwRequested = "MOVETO";
  document.querySelectorAll<HTMLInputElement>('input[name="rw-state"]').forEach((r) => (r.checked = r.value === "MOVETO"));
  timer = window.setInterval(step, 1000);
  $("pass-fly").textContent = "Stop pass feed";
  say(`THEOS-2 pass running, ${ctrl.toUpperCase()}, ${pass.samples.length} s`);
  step();
}

export function setupPass() {
  $("pass-fly").onclick = () => flyPass();
}
