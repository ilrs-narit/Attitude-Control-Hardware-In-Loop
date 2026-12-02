// The MATLAB pass (AOCS_package/HIL_export/theos2_attitude_cmd.csv) and the one
// replay clock the Orbit preview and the Plot tab's MATLAB flight share: while
// the rig flies it, the globe and the attitude preview show the same second.
import type { Pass } from "../nodes/pass";

export type AttitudeSample = Pick<Pass["samples"][number], "t" | "mode" | "roll" | "pitch">;

/** Preview speeds (Orbit) and flight speeds (Plot): flying faster asks the wheels for more torque */
export const PREVIEW_SPEEDS = [0.5, 1, 2, 5, 12, 30, 60];
export const FLY_SPEEDS = [0.5, 1, 2, 5];

let loading: Promise<AttitudeSample[]> | undefined;

/** The slew, the tracking and the slew back of the MATLAB pass, one sample a second */
export function matlabPass(): Promise<AttitudeSample[]> {
  loading ??= load().catch((e) => {
    loading = undefined; // the next call tries again
    throw e;
  });
  return loading;
}

async function load(): Promise<AttitudeSample[]> {
  const { default: csv } = await import("../../../AOCS_package/HIL_export/theos2_attitude_cmd.csv?raw");
  const [header, ...rows] = csv.trim().split(/\r?\n/);
  const columns = header.split(",");
  const [time, mode, roll, pitch] = ["time_utc", "mode", "roll_deg", "pitch_deg"].map((name) => columns.indexOf(name));
  const epoch = Date.parse(rows[0]?.split(",")[time] ?? "") / 1000;
  const modes = ["nadir", "slew", "track"] as const;
  const samples = rows.map((row, i) => {
    const fields = row.split(",");
    const t = Date.parse(fields[time]) / 1000;
    const [phase, r, p] = [mode, roll, pitch].map((k) => Number(fields[k]?.trim() || NaN));
    if (t !== epoch + i || !modes[phase] || !Number.isFinite(r) || !Number.isFinite(p)) throw new Error("Invalid MATLAB attitude sample");
    return { t, mode: modes[phase], roll: r, pitch: p };
  });
  const first = samples.findIndex((sample) => sample.mode === "slew");
  if (first === -1) throw new Error("No slew in MATLAB pass");
  let last = samples.length - 1;
  while (last > first && samples[last].mode === "nadir") last--;
  return samples.slice(first, last + 2);
}

/** `from`: the pass second shown at `at` (performance.now ms); `flight`: the rig flies it */
type Clock = { samples: AttitudeSample[]; from: number; at: number; speed: number; paused: boolean; flight: boolean };
let clock: Clock | undefined;

export function startReplay(samples: AttitudeSample[], speed: number, flight: boolean) {
  clock = { samples, from: samples[0].t, at: performance.now(), speed, paused: false, flight };
}

/** The replay is gone: the Orbit tab goes back to UTC */
export function stopReplay() {
  clock = undefined;
}

export type ReplayNow = { t: number; samples: AttitudeSample[]; speed: number; paused: boolean; flight: boolean; finished: boolean };

/** The pass second shown now (fractional), undefined without a replay */
export function replayNow(): ReplayNow | undefined {
  if (!clock) return;
  const { samples, from, at, speed, paused, flight } = clock;
  const last = samples[samples.length - 1].t;
  const t = paused ? from : Math.min(from + ((performance.now() - at) * speed) / 1000, last);
  return { t, samples, speed, paused, flight, finished: t >= last };
}

/** Keeps the second shown and goes on from it at `speed` */
export function setReplaySpeed(speed: number) {
  const now = replayNow();
  if (!clock || !now) return;
  clock.from = now.t;
  clock.at = performance.now();
  clock.speed = speed;
}

export function pauseReplay(paused: boolean) {
  const now = replayNow();
  if (!clock || !now) return;
  clock.from = now.t;
  clock.at = performance.now();
  clock.paused = paused;
}

/** The flight ended: the preview stays at its second, now the operator's to play */
export function endFlight() {
  if (!clock?.flight) return;
  pauseReplay(true);
  clock.flight = false;
}

/** Roll and pitch at a fractional pass second, linear between the samples */
export function attitudeAt(samples: AttitudeSample[], now: number) {
  const t = Math.floor(now);
  const i = t - samples[0].t;
  const a = samples[Math.max(0, Math.min(i, samples.length - 1))];
  const b = samples[i + 1];
  const f = i >= 0 && b ? now - t : 0;
  return { mode: a.mode, roll: a.roll + (b ? (b.roll - a.roll) * f : 0), pitch: a.pitch + (b ? (b.pitch - a.pitch) * f : 0) };
}
