// THEOS-2 pass in the RW card: the TLE from CelesTrak (or pasted, or the
// built-in one), the next pass over the TT&C station from
// src-tauri/src/aocs.rs (the port of AOCS_package/Thoes2.m), in real time.
// Nothing is sent until the pass's first second comes on this device's UTC
// clock; then each second's MoveTo goes at that second, roll and pitch scaled
// to stay inside the air bearing. RW Stop, STOP ALL, any other RW goal, a
// fault, a lost goal stream or the app going to the background ends it; it
// never sends again after one.
import { invoke } from "@tauri-apps/api/core";
import { $, fmt, num, rad, remember, say } from "../core/dom";
import { live } from "../core/live";
import { isConnected } from "../link";
import { controller, rwGoal, rwStop } from "./rw";

/** deg, the scaled pass may not tilt the rig more; the node faults at 30 (rw_control.MAX_TILT) */
const TILT_MAX_DEG = 25;
/** ms, how often the clock is checked: each second's goal goes within this of its second */
const POLL_MS = 200;
/** days, an older TLE is flagged: SGP4 drifts by km a day */
const TLE_OLD_DAYS = 3;
/** ms between CelesTrak fetches: it updates about this often and blocks clients that ask more */
const FETCH_EVERY_MS = 2 * 3600e3;

type Sample = {
  t: number; mode: "nadir" | "slew" | "track"; roll: number; pitch: number; off_nadir: number;
  elevation: number; range_km: number; lat: number; lon: number; alt_km: number;
};
export type Pass = { aos: number; los: number; samples: Sample[]; tle_epoch: number; norad_id: number };
type Where = { elevation: number; range_km: number; lat: number; lon: number; alt_km: number };

let timer = 0;
let gen = 0; // +1 per start and stop: a goal that lands after its feed ended is late
let inflight: Promise<void> | null = null;
let stopAfterSend = false;
let searching = false;
let fetchAttemptAt = Number(remember("pass-tle-at")) || 0;

const utc = (t: number) => `${new Date(t * 1000).toISOString().slice(0, 19).replace("T", " ")}Z`;
const hms = (s: number) =>
  `${Math.floor(s / 3600)}:${String(Math.floor(s / 60) % 60).padStart(2, "0")}:${String(s % 60).padStart(2, "0")}`;
const where = (w: Where) =>
  `THEOS-2 ${fmt(w.lat, 2, true)}° ${fmt(w.lon, 2, true)}° ${fmt(w.alt_km, 0)} km · el ${fmt(w.elevation, 1, true)}° · ${fmt(w.range_km, 0)} km`;

/** The pasted TLE's two lines (a name line is skipped), null for the built-in one */
export function tle(): [string, string] | null | undefined {
  const lines = $<HTMLTextAreaElement>("pass-tle").value.split("\n").map((l) => l.trim()).filter(Boolean);
  if (!lines.length) return null;
  if (lines.length === 3 && !/^[12] /.test(lines[0])) lines.shift();
  return lines.length === 2 && lines[0].startsWith("1 ") && lines[1].startsWith("2 ") ? [lines[0], lines[1]] : undefined;
}

/** Ends the feed; resolves once the goal it was sending, if any, is in */
export function stopPass(why?: string, stopLateGoal = false): Promise<void> | undefined {
  gen++;
  if (inflight && stopLateGoal) stopAfterSend = true;
  if (timer) {
    clearInterval(timer);
    timer = 0;
    $("pass-fly").textContent = "Fly next pass";
    if (why) say(why);
  }
  return inflight?.catch(() => {});
}

async function flyPass() {
  if (timer) return void stopPass("THEOS-2 pass cancelled; a running goal keeps its last angle");
  if (searching || inflight || $<HTMLButtonElement>("set-failures").disabled) return;
  if (!isConnected()) return say("THEOS-2 pass: connect to the rig first");
  const scale = num("pass-scale");
  if (!(scale > 0 && scale <= 1)) return say("THEOS-2 pass: scale must be above 0 and at most 1");
  // a Stop, another goal or the app going away during the fetch or search cancels it
  const my = ++gen;
  let pass: Pass;
  let fetchNote = "";
  let lines: ReturnType<typeof tle>;
  searching = true;
  try {
    if ($<HTMLInputElement>("pass-auto").checked && Date.now() - fetchAttemptAt >= FETCH_EVERY_MS) {
      fetchAttemptAt = Date.now();
      remember("pass-tle-at", String(fetchAttemptAt));
      const input = $<HTMLTextAreaElement>("pass-tle");
      const previous = input.value;
      say("THEOS-2 pass: fetching the TLE from CelesTrak…");
      try {
        const fresh = await invoke<[string, string]>("theos2_fetch_tle");
        if (input.value === previous) {
          input.value = fresh.join("\n");
          remember("pass-tle", input.value);
        }
      } catch (e) {
        fetchNote = `${e}, using the TLE below · `;
      }
      if (my !== gen) return say("THEOS-2 pass cancelled");
    }
    lines = tle();
    if (lines === undefined) return say("THEOS-2 pass: paste TLE line 1 and line 2, or leave it empty");
    remember("pass-tle", $<HTMLTextAreaElement>("pass-tle").value);
    say("THEOS-2 pass: looking for the next pass…");
    pass = await invoke<Pass>("theos2_pass", { start: Math.floor(Date.now() / 1000), tle: lines, requireLeadIn: true });
  } catch (e) {
    if (my === gen) say(`THEOS-2 pass: ${e}`);
    return;
  } finally {
    searching = false;
  }
  if (my !== gen || document.hidden || !isConnected()) return say("THEOS-2 pass cancelled");
  const peak = scale * Math.max(...pass.samples.map((s) => Math.max(Math.abs(s.roll), Math.abs(s.pitch))));
  const age = (Date.now() / 1000 - pass.tle_epoch) / 86400;
  $("pass-summary").textContent = `${fetchNote}NORAD ${pass.norad_id}, TLE ${fmt(age, 1)} days old${age > TLE_OLD_DAYS ? " (paste a fresh one)" : ""} · ` +
    `AOS ${utc(pass.aos)} · LOS ${utc(pass.los)} (${pass.los - pass.aos + 1} s) · peak ${fmt(peak, 1)}° at ×${scale}`;
  if (peak > TILT_MAX_DEG) return say(`THEOS-2 pass: peak ${fmt(peak, 1)}° is past ${TILT_MAX_DEG}°, lower the scale`);

  const ctrl = controller();
  const first = pass.samples[0].t;
  if (first * 1000 <= Date.now()) return say("THEOS-2 pass: the start time passed during the search; fly the next pass");
  let next = first;
  let lastWait = 0;
  let sent = false;
  const step = async () => {
    if (my !== gen || inflight) return; // ended, or the last send is still on its way
    const now = Math.floor(Date.now() / 1000);
    if (next === first && now < first) {
      if (now === lastWait) return;
      lastWait = now;
      // waiting: the rig is left alone, the page shows where THEOS-2 is now
      const w = await invoke<Where>("theos2_where", { t: now, tle: lines }).catch(() => null);
      if (my === gen && next === first && now === lastWait) $("pass-now").textContent = `${utc(now)} · lead-in starts in ${hms(first - now)}${w ? ` · ${where(w)}` : ""}`;
      return;
    }
    if (now === next - 1) return;
    const s = pass.samples[next - first];
    if (!s) return void stopPass("THEOS-2 pass done, the rig holds nadir");
    if (now !== next) {
      if (sent) await rwStop();
      else stopPass();
      return say("THEOS-2 pass cancelled: missed a UTC sample");
    }
    if (sent && (!rwGoal.running || live.rw?.state === "STOP")) {
      return void stopPass(`THEOS-2 pass stopped: ${rwGoal.error || live.rw?.reason || "the RW goal ended"}`);
    }
    const [roll, pitch] = [s.roll * scale, s.pitch * scale];
    next++;
    stopAfterSend = false;
    inflight = rwGoal.start({ goal: { mode: "moveto", controller: ctrl, roll: rad(roll), pitch: rad(pitch), yaw: 0 }, passSecond: s.t })
      .finally(async () => {
        // Stop may arrive before the Execute that was already on its way.
        if (stopAfterSend && isConnected()) await invoke("rw_stop").catch((e) => say(String(e)));
      }).catch(async (e) => {
        if (my !== gen) return;
        await rwStop();
        say(`THEOS-2 pass refused: ${e}`);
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
      say(`THEOS-2 pass running, ${ctrl.toUpperCase()}, until ${utc(pass.samples[pass.samples.length - 1].t)}`);
    }
    live.rwGoal = [roll, pitch, 0];
    $("pass-now").textContent = `${utc(s.t)} ${s.mode} · roll ${fmt(roll, 1, true)}° pitch ${fmt(pitch, 1, true)}° · ${where(s)}`;
  };
  timer = window.setInterval(step, POLL_MS);
  $("pass-fly").textContent = "Cancel pass";
  say(`THEOS-2 pass armed, ${ctrl.toUpperCase()}: the rig moves at ${utc(first)}; RW Stop, another goal or leaving the app cancels it`);
  step();
}

export function setupPass() {
  $<HTMLTextAreaElement>("pass-tle").value = remember("pass-tle") ?? "";
  $("pass-fly").onclick = () => flyPass();
}
