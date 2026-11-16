// The newest message of every stream and goal, read by the cards and the
// graphs. The streams (watch.ts) and the goals (goal.ts) write it.
import type { Num } from "./dom";

export type Attitude = { seq: number; roll: Num; pitch: Num; yaw: Num; x_rate: Num; y_rate: Num; z_rate: Num };
export type Wheels = { seq: number; rpm: Num[]; power: Num[]; vin: Num[]; torque: Num[] };
export type Masses = { seq: number; position: Num[] };
export type RwStatus = {
  seq: number;
  state: string;
  holding: boolean;
  reason: string;
  goal: number;
  controller: string;
  torque: Num[];
  wheel_torques: Num[];
  failed: boolean[];
  /** Nm on the body x y z from the measured wheel torques (Km x I) */
  measured_torque: Num[];
};
export type AmbStatus = {
  seq: number;
  state: string;
  reason: string;
  goal: number;
  cycle: number;
  tracking: boolean;
  roll_est: Num;
  pitch_est: Num;
  targets: Num[];
  centering: boolean;
  zeroing: boolean;
  homing: boolean;
  busy: number[];
  controller: string;
  mode: "xy" | "z" | "rls";
  rls?: {
    phase: string;
    detail: string;
    rank: number;
    windows: number;
    adjustments: number;
    com_std: Num[];
    inertia: Num[];
  } | null;
  com_est: Num[];
  com_identified: boolean;
  acc: number;
  /** m, xyz from the mass positions and the nominal geometry */
  com_nominal: Num[];
  /** Z least squares: the 60 s batch being collected and the last result */
  z_batch_s: number;
  z_samples: number;
  z_rank: number;
  z_condition: number;
  /** deg, roll and pitch max - min over the batch */
  z_tilt_span: Num[];
  z_note: string;
  z_result: string;
  /** s per batch, s between samples and x y z Kr of the goal */
  z_batch_target_s: number;
  z_period_s: number;
  z_kr: Num[];
};

export const live = {
  attitude: null as Attitude | null,
  wheels: null as Wheels | null,
  masses: null as Masses | null,
  massAt: 0,
  rwAt: 0,
  ambAt: 0,
  rwRequested: null as string | null,
  ambRequested: null as string | null,
  rw: null as RwStatus | null,
  /** deg, the attitude the running Hover / MoveTo drives to */
  rwGoal: null as [number, number, number] | null,
  amb: null as AmbStatus | null,
  /** deg, roll and pitch the running Balance holds */
  ambGoal: null as [number, number] | null,
};

export function supply(wheels: Wheels | null) {
  const complete = (values: Num[] | undefined): values is number[] =>
    values?.length === 4 && values.every((v) => v !== null && Number.isFinite(v));
  const voltage = complete(wheels?.vin) ? wheels.vin.reduce((sum, v) => sum + v, 0) / 4 : null;
  const power = complete(wheels?.power) ? wheels.power.reduce((sum, v) => sum + v, 0) : null;
  const percent = voltage === null ? null : Math.max(0, Math.min(100, (voltage - 12) / 4.8 * 100));
  return { voltage, power, percent };
}
