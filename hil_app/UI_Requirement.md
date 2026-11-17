# UI Requirements

Attitude Control Hardware-In-the-Loop: operator UI requirements.

## Conventions

- **Command**: a value the UI sends to the system.
- **Feedback state**: a command whose actual state the system must report back. The UI shows the commanded value and the confirmed value from feedback, and flags any mismatch.
- **Input box**: numeric text entry field.
- **Indicator box**: read-only numeric display.
- **Plot**: time-series graph. The x axis is time unless stated otherwise.

---

## 1. Reaction Wheel (RW) Control (List 1)

### 1.1 State

| Item | Requirement |
| --- | --- |
| Options | `Stop`, `Hover`, `Move` |
| Selection | Single choice (exactly one active) |
| UI element | Selector (radio buttons / segmented control) |
| Feedback | **Required.** The UI must confirm the reaction wheel actually reached the selected state. |

### 1.2 PD Parameters

| Item | Requirement |
| --- | --- |
| Parameters | `wn_x`, `wn_y`, `wn_z`, `zeta_x`, `zeta_y`, `zeta_z` |
| UI element | One slider per parameter (6 sliders) |
| Range | `[-15.0, 15.0]` for each slider |

### 1.3 LQR Parameters

| Item | Requirement |
| --- | --- |
| Q | `q_x`, `q_y`, `q_z`, `w_x`, `w_y`, `w_z` (6 values) |
| R | `m1`, `m2`, `m3`, `m4` (4 values) |
| UI element | Input box per value |

### 1.4 MPC Parameters

Same structure and UI as LQR (1.3): Q = `[q_x, q_y, q_z, w_x, w_y, w_z]`, R = `[m1, m2, m3, m4]`, input box per value.

### 1.5 exMPC Parameters

Same structure and UI as LQR (1.3): Q = `[q_x, q_y, q_z, w_x, w_y, w_z]`, R = `[m1, m2, m3, m4]`, input box per value.

### 1.6 Wheel Fail

| Item | Requirement |
| --- | --- |
| Purpose | Inject a failure into individual reaction wheel motors |
| UI element | 4 checkboxes, one per motor (Motor 1 to Motor 4) |
| Behavior | Checked = that motor is commanded to fail |

### 1.7 Setpoint

| Item | Requirement |
| --- | --- |
| Parameters | `roll`, `pitch`, `yaw` |
| UI element | Input box per value |

---

## 2. RW Status

### 2.1 State

| Item | Requirement |
| --- | --- |
| Display | Current confirmed RW state: `Stop`, `Hover` or `Move` |
| Source | Feedback from the reaction wheel system (see 1.1) |

### 2.2 Torque per Axis

| Item | Requirement |
| --- | --- |
| Plot | Torque x, y and z on a single graph (3 traces) |
| Axes | x = time, y = torque |
| Indicator | Indicator box per axis showing the current torque value |

> Note: the original list said "y axis is time and x axis is torque". This document assumes that was swapped, to match the other time-series plots. Confirm.

---

## 3. AMD Control (List 2)

### 3.1 Mode Selection

| Item | Requirement |
| --- | --- |
| Options | `xy`, `z` |
| Selection | Single choice |

### 3.2 Start/Stop

| Item | Requirement |
| --- | --- |
| Options | `Start`, `Stop` |
| Selection | Single choice |
| Feedback | **Required.** This is a state; the UI must confirm the actual state. |

### 3.3 Weight

| Item | Requirement |
| --- | --- |
| Q | `r`, `p`, `w_x`, `w_y`, `e_r`, `e_p`, `d1`, `d2`, `d3`, `d4` (10 values) |
| R | `deltaD1`, `deltaD2`, `deltaD3`, `deltaD4` (4 values) |
| UI element | Input box per value |

### 3.4 Constraint

| Item | Requirement |
| --- | --- |
| Parameters | `du_max`, `du_to` |
| UI element | Input box per value |

---

## 4. AMD Status

### 4.1 Start/Stop

| Item | Requirement |
| --- | --- |
| Display | Current confirmed AMD state: `Start` or `Stop` |
| Source | Feedback from the AMD system (see 3.2) |

### 4.2 Estimated COM

| Item | Requirement |
| --- | --- |
| Display | Indicator box for the estimated center of mass |
| Unit | m |

---

## 5. Manual Mass Position

### 5.1 Home

| Item | Requirement |
| --- | --- |
| UI element | Button |
| Action | Run the homing sequence for the mass motors |

### 5.2 Stop

| Item | Requirement |
| --- | --- |
| UI element | One stop button per motor, plus one **Stop All** button |
| Action | Per-motor button stops that motor; Stop All stops every motor |

> Note: the Stop All button is not in the current diagram yet. The diagram will be updated later.

### 5.3 Move to Relative

| Item | Requirement |
| --- | --- |
| Purpose | Move a mass motor by an offset from its current position |
| UI element | 3 input boxes per motor, plus a **Move** button |
| Speed | Range `[0, 3000]`, default `3000` |
| Acceleration | Range `[0, 255]`, default `255` |
| Position (offset) | Distance to move, in mm. Target = current position + offset |
| Limit | Target must stay within `[0, 500]` mm. If it would go outside, the UI blocks the command and shows a warning |

### 5.4 Move to Absolute

| Item | Requirement |
| --- | --- |
| Purpose | Move a mass motor to an exact position |
| UI element | Same as Move to Relative (5.3): Speed, Acceleration and Position input boxes, plus a **Move** button |
| Speed | Range `[0, 3000]`, default `3000` |
| Acceleration | Range `[0, 255]`, default `255` |
| Position (target) | Target position, in mm |
| Limit | Position must be within `[0, 500]` mm |

---

## 6. Telemetry

### 6.1 Plant Angle

| Item | Requirement |
| --- | --- |
| Plot | Roll, pitch and yaw on one graph (3 traces) |
| Axes | x = time, y = angle |
| Unit | degrees |

### 6.2 Mass Position

| Item | Requirement |
| --- | --- |
| Display | Indicator box per mass motor position |
| Unit | mm |

### 6.3 Voltage

| Item | Requirement |
| --- | --- |
| Value | Mean voltage of the 4 motors |
| Display | Indicator box plus a battery-style level bar |
| Range | `12.0 V` (empty) to `16.8 V` (full) |

### 6.4 Power

| Item | Requirement |
| --- | --- |
| Plot | Power over time |
| Axes | x = time, y = power |
| Unit | W |

---

## Open Questions

1. Torque plot axes: confirm x = time, y = torque (section 2.2).
2. PD slider range `[-15.0, 15.0]`: should `wn` and `zeta` allow negative values?
3. Number of mass motors for Manual Mass Position and Mass Position: assumed 4 (matches `d1` to `d4`).
4. Do parameter changes apply immediately, or only after an Apply/Send button?
5. Move to Relative/Absolute: units for Speed and Acceleration?
6. Move to Relative: if target goes outside `[0, 500]` mm, block the command (assumed) or clamp it to the limit?
