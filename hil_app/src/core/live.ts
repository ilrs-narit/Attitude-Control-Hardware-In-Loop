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
};

export const live = {
  attitude: null as Attitude | null,
  wheels: null as Wheels | null,
  masses: null as Masses | null,
  rw: null as RwStatus | null,
  /** deg, the attitude the running Hover / MoveTo drives to */
  rwGoal: null as [number, number, number] | null,
  amb: null as AmbStatus | null,
  /** deg, roll and pitch the running Balance holds */
  ambGoal: null as [number, number] | null,
};
