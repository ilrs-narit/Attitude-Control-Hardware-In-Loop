# Reaction wheel control

Attitude controllers for the reaction wheel rig, in `ReactionWheelControl.py`.
Four wheels sit in a pyramid (beta = 36 deg). Every controller takes the current
and desired attitude and rate, and returns the 4 wheel torques [Nm] to command the motors.

| Controller | Setup | Per step | Torque limit |
|---|---|---|---|
| PD | none (default gains from `__init__`) | `PD_controller` | none, the low-level limits it |
| LQR | `LQR_gain_calculation` | `LQR_controller` | none, the low-level limits it |
| Online MPC | `MPC_formulation` | `MPC_controller`, solves a QP with ProxQP | `u_min <= u <= u_max` |
| Explicit MPC | `exMPC_formulation`, solved offline with pdaqp | `exMPC_controller`, a tree lookup | `u_min <= u <= u_max` |

## Install

Use the project venv (`HIL_venv`). The packages it needs:

| Package | Version tested | Used for |
|---|---|---|
| numpy | 2.5.4 | everything |
| numpy-quaternion | 2024.0.13 | `np.quaternion`, attitude error |
| control | 0.10.2 | `c2d`, `dlqr` |
| proxsuite | 0.8.1 | online MPC |
| pdaqp | 0.7.1 | explicit MPC (runs on Julia through juliacall) |

pdaqp installs Julia the first time it is imported. If `from pdaqp import MPQP`
then crashes with `Segmentation fault` in `addenv` / `create_expr_cache`, Julia is
failing to precompile from inside Python. Precompile once from Julia itself, with
the same `-O3` flag pdaqp uses, and the import loads in a few seconds after that:

```bash
cd /home/lunarteam/HardwareInLoop
JULIA_PROJECT=HIL_venv/julia_env HIL_venv/julia_env/pyjuliapkg/install/bin/julia -O3 --threads=auto \
    -e 'using Pkg; Pkg.precompile(); using ParametricDAQP, PythonCall'
```

Do it again after updating pdaqp or juliacall.

## Conventions

- **Attitude** `q_c`, `q_d`: `np.quaternion`, body to reference.
- **Rate** `w_c`: current body rate [rad/s], 3 values in the body frame.
  `w_d`: desired rate [rad/s], 3 values in the desired frame.
- **Error**: `q_e = conj(q_c) * q_d`, taking the short way (`q_e.w >= 0`), and
  `w_e = w_d - w_c` rotated into the body frame. Both point from the current state
  toward the desired one.
- **State** used by LQR and MPC: `x = [q_e.x, q_e.y, q_e.z, w_e.x, w_e.y, w_e.z]`.
- **Output**: the 4 wheel torques [Nm]. Body torque = `_map_matrix @ wheel torques`,
  and the body gets the opposite of the motor torque. The signs in every
  controller already account for that, so send the output to the motors as it is.
- **Model** (LQR and MPC): linearized for small errors, `q_e_dot = 0.5 * w_e`,
  discretized with zero-order hold at the sampling frequency (100 Hz by default).

## Usage

```python
import numpy as np
import quaternion
from ReactionWheelControl import ReactionWheelControl

rwc = ReactionWheelControl()          # sf = 100 Hz

q_c = quaternion.from_rotation_vector([0.1, 0.0, 0.0])   # current attitude
w_c = np.zeros(3)                                        # current body rate [rad/s]
q_d = quaternion.one                                     # desired attitude
w_d = np.zeros(3)                                        # desired rate [rad/s]
```

Run the controller at the sampling frequency (`sf`, every 10 ms by default).

### PD

```python
rwc.PD_gain_setter(0.5, 0.5, 0.5, 1, 1, 1)    # omega_x, omega_y, omega_z [rad/s], zeta_x, zeta_y, zeta_z
u = rwc.PD_controller(q_c, w_c, q_d, w_d)
```

Each axis gets `kp = omega^2 * I` and `kd = 2 * zeta * omega * I`, so for small
errors it behaves like a second-order system with natural frequency `omega` and
damping `zeta` (`zeta = 1` gives no overshoot, `zeta = 0.5` gives 16 %).
`__init__` already sets `omega = 0.5` and `zeta = 1` on every axis, so
`PD_gain_setter` is only needed to change them.

The output is not limited. With the default gains a 10 deg error asks for about
0.1 Nm, so the low-level clips it at the start.

### LQR

```python
Q = np.diag([10, 10, 10, 1, 1, 1])     # weight on [q_e, w_e]
R = np.eye(4) * 100                    # weight on the 4 wheel torques
K, P, Ad, Bd = rwc.LQR_gain_calculation(Q, R)    # once
u = rwc.LQR_controller(q_c, w_c, q_d, w_d, K)    # every step
```

`LQR_gain_calculation` also returns `P`, the Riccati solution (the MPC uses it as
the terminal cost), and the discrete model `Ad`, `Bd`. The output is not limited.
A larger `Q` corrects faster, a larger `R` uses less torque.

### Online MPC

```python
rwc.MPC_formulation(Q, R, 20, u_max=0.05, u_min=-0.05)   # once, horizon N = 20
u = rwc.MPC_controller(q_c, w_c, q_d, w_d)               # every step
```

`MPC_formulation` builds the condensed QP once
(`min 0.5 U'HU + g'U` with `u_min <= U <= u_max`, where `U` holds the N future
wheel torques). Each `MPC_controller` call only changes `g = F' x`, solves with
ProxQP and returns the first 4 torques. A solve takes about 0.4-1.2 ms at N = 20.

### Explicit MPC

```python
state_max = [0.2, 0.2, 0.2, 0.1, 0.1, 0.1]              # |q_e| <= 0.2 (about 23 deg), |w_e| <= 0.1 rad/s
rwc.exMPC_formulation(Q, R, state_max)                   # once, N = 3 by default, about 70 s
u = rwc.exMPC_controller(q_c, w_c, q_d, w_d)             # every step
```

`exMPC_formulation` solves the same QP as the online MPC ahead of time, for every
state in `-state_max <= x <= state_max`, as a set of regions with an affine law
each, and builds a binary search tree over them. `exMPC_controller` only looks the
state up in the tree, so no solver runs on the rig.

- **Keep N small (about 1-3).** The number of regions grows very fast with N:

  | N | limit | regions | setup |
  |---|---|---|---|
  | 1 | 0.005 Nm | 59 | 36 s (mostly Julia warm-up) |
  | 2 | 0.005 Nm | 1231 | 10 s |
  | 3 | 0.05 Nm | 2631 | 69 s |
  | 3 | 0.005 Nm | 6051 | 330 s |
  | 5 | 0.005 Nm | did not finish in 10 min | |

  The LQR terminal cost covers the rest of the horizon, so a short N already gives
  the same response as the online MPC with N = 20 in the tests below.
- **`state_max` is the range the solution covers.** A state outside it is clipped
  to the edge, so the wheels push at the limit until the error comes back inside.
  A larger range gives more regions and a longer setup.
- A lookup takes about 0.14 ms (slowest 3.3 ms) at N = 3.

## Tests

Simulated at 100 Hz with the rig inertias, body torque = -(`_map_matrix` @ u),
Q = diag(10, 10, 10, 1, 1, 1), R = 100 I, starting at rest from an attitude error
about x, y, z and all three axes. Error after 60 s:

| Controller | Start | x / y / z / all three | Peak torque |
|---|---|---|---|
| PD (omega = 0.5, zeta = 1, clipped at 0.05 Nm) | 10, 40, 90 deg | 0.000 deg on every axis | 0.05 Nm |
| LQR | 10 deg | 0.000 / 0.000 / 0.001 / 0.000 deg | 0.0195 Nm |
| Online MPC, N = 20 | 10 deg | 0.000 / 0.000 / 0.001 / 0.000 deg | 0.0195 Nm |
| Explicit MPC, N = 3 | 10 deg | 0.000 / 0.000 / 0.001 / 0.000 deg | 0.0195 Nm |
| Explicit MPC, N = 3 | 40 deg (outside `state_max`) | 0.002 / 0.002 / 0.010 / 0.002 deg | 0.0500 Nm |
| Explicit MPC, N = 3 | 90 deg (outside `state_max`) | 0.016 / 0.011 / 0.041 / 0.023 deg | 0.0500 Nm |

The explicit MPC at N = 3 matched the online MPC at N = 3 within 1e-5 Nm over
1000 random states. z is always the slowest axis, because `Izz` is the largest inertia.

## API

| Method | Returns |
|---|---|
| `ReactionWheelControl(sf=100)` | controller with the rig constants and default PD gains |
| `PD_gain_setter(omega_x, omega_y, omega_z, zeta_x, zeta_y, zeta_z)` | nothing, sets the PD gains |
| `PD_controller(q_c, w_c, q_d, w_d)` | 4 wheel torques [Nm] |
| `LQR_gain_calculation(Q, R)` | `K` (4x6), `P` (6x6), `Ad` (6x6), `Bd` (6x4) |
| `LQR_controller(q_c, w_c, q_d, w_d, K)` | 4 wheel torques [Nm] |
| `MPC_formulation(Q, R, N, u_max=0.05, u_min=-0.05)` | nothing, sets up the QP |
| `MPC_controller(q_c, w_c, q_d, w_d)` | 4 wheel torques [Nm] |
| `exMPC_formulation(Q, R, state_max, N=3, u_max=0.05, u_min=-0.05)` | nothing, solves the explicit MPC |
| `exMPC_controller(q_c, w_c, q_d, w_d)` | 4 wheel torques [Nm] |

Call `MPC_formulation` before `MPC_controller`, and `exMPC_formulation` before
`exMPC_controller`; otherwise they raise `AttributeError`.

The rig constants are set in `__init__`: `Ixx = 2.9953719874`, `Iyy = 2.8885735238`,
`Izz = 4.6605057746` [kg m^2], `beta = 36` deg.
