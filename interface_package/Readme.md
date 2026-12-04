# interface_package

Python interface for the hardware-in-the-loop rig, installed as `hil_interface`:

| Module (in `src/`) | Class | Hardware | Port |
| --- | --- | --- | --- |
| `hil_interface/drivers/vesc.py` | `VESCInterface` | 4 reaction wheels on VESC motor controllers (USB) | `/dev/vesc_motor1` … `/dev/vesc_motor4` |
| `hil_interface/drivers/vn100.py` | `VNInterface` | VectorNav VN-100 IMU (USB) | `/dev/vn100` |
| `hil_interface/drivers/rs485.py` | `RSInterface` | 4 MKS servo lead-screw axes (MKS serial protocol) + WITMOTION HWT101CT IMU (Modbus RTU) on one RS485 bus | `/dev/rs485` |

On top of the drivers, `hil_interface/nodes/hardware.py` reads the hardware and
publishes it over gRPC at 200 Hz, like a ROS 2 node, see [Hardware node](#hardware-node).

## Documentation

Nodes now listen on localhost by default. For a laptop UI, use the SSH tunnel
in [installation](docs/installation.md#6-start-the-nodes-at-boot-systemd) and
connect the UI to `127.0.0.1`; direct LAN examples below require an explicitly
isolated deployment with `HIL_BIND_ADDRESS` configured. Upgrade hardware and
AMB nodes together for the new `MassKeepalive` RPC.

| Doc | For |
| --- | --- |
| [docs/installation.md](docs/installation.md) | installing the rig computer and the laptop, udev rules, systemd, updating the rig |
| [docs/usage.md](docs/usage.md) | running a session: the UI, AMB balancing, RW Hover, stopping, faults and what to do |
| this Readme | developers: the drivers, the node APIs, tests, the client guide |

## Layout

```
interface_package/
├── pyproject.toml              # pip install -e makes hil_interface importable
├── requirements.txt
├── docs/                       # installation.md, usage.md
├── proto/hardware.proto        # gRPC messages and service of the hardware node
├── proto/rw_control.proto      # gRPC messages and service of the RW control node
├── proto/amb_control.proto     # gRPC messages and service of the AMB control node
├── src/hil_interface/
│   ├── common.py               # Timer, Topic and the gRPC server options, shared by every node
│   ├── drivers/                # one module per device, no app logic
│   │   ├── rs485.py            # RSInterface: the 4 mass servos and the HWT101 on the RS485 bus
│   │   ├── vesc.py             # VESCInterface: the 4 reaction wheels
│   │   └── vn100.py            # VNInterface: the VN-100 IMU
│   ├── control/                # the controllers, pure math, no I/O and no gRPC
│   │   ├── reaction_wheel.py   # ReactionWheelControl: PD, LQR, MPC, wheel allocation
│   │   └── mass_balance.py     # MassBalanceMPC, MassBalanceLQI (MainLQI4.m) and MassBalanceZ
│   ├── nodes/                  # the gRPC servers, run on the rig (python -m hil_interface.nodes.<name>)
│   │   ├── hardware.py         # the hardware node, uses the drivers
│   │   ├── rw_control.py       # the RW control node, a client of the hardware node
│   │   └── amb_control.py      # the AMB control node, a client of the hardware node
│   ├── ui/                     # the UI node window, runs on the laptop (hil-ui)
│   │   ├── app.py              # the window, a client of every node
│   │   ├── clients.py          # RWClient, AMBClient: the goal streams, no Qt
│   │   ├── recorder.py         # Recorder: the Record button's CSV, no Qt
│   │   ├── attitude_indicator.py  # the attitude indicator widget
│   │   ├── theme.py            # colors, fonts, Qt style sheet
│   │   └── fonts/              # Barlow, SIL Open Font License
│   └── grpc_gen/               # generated from proto/, do not edit
├── systemd/                    # services that start the nodes at boot on the rig
├── tools/                      # bench_timing.py, driver timing benchmark
└── tests/                      # one test file per module: test_<module>.py
```

Imports go one way: `nodes` use `drivers` and `control`, `ui` uses only `grpc_gen`, so the
laptop running the UI needs none of the hardware or control libraries.

## Usage

```python
from hil_interface.drivers.rs485 import RSInterface
from hil_interface.drivers.vesc import VESCInterface
from hil_interface.drivers.vn100 import VNInterface

vn = VNInterface()
vn.vn_init()                                 # VN-100 streams at 200 Hz
roll, pitch, yaw = vn.vn_read()              # rad
x_rate, y_rate, z_rate = vn.vn_read_rate()  # rad/s, about body x, y, z

wheels = VESCInterface()
wheels.RW_motor_init()                       # open the 4 VESCs
wheels.current_control(0.1, 0, 0, 0)         # A, one per wheel
wheels.torque_control(0, 0, 0, 0)            # N*m, one per wheel
feedback = wheels.feedback()                 # rpm (motor, not electrical), watt, v_in per wheel

rs = RSInterface()                           # opens /dev/rs485, locks it for this program
rs.servo_move_abs_axis(1, 0.1, speed=300)    # axis 1 to 0.1 m
positions = rs.servo_position_read()         # m per axis, 4 reads, about 21 ms
position = rs.servo_position_read_axis(1)    # m, one axis, about 5 ms
rate, yaw = rs.yaw_imu_read()                # HWT101 deg/s, deg, about 4 ms

wheels.motor_close()                         # 0 A and close the ports
vn.vn_close()
```

A servo that does not answer gives `None` instead of a position.

`RSInterface` takes an exclusive lock on `/dev/rs485`: a second program that
opens it (the node, a test, the benchmark) fails at start with
`Could not exclusively lock port`. Two programs on one bus would mix their
frames and both time out. Close the other one first.

The servos use the MKS serial protocol (`FA addr func data sum8`, reply
`FB ...`), not Modbus, and the HWT101 Modbus RTU, both on one port. Every
request waits 0.5 ms of bus silence (`BUS_SILENT_S`) after the last reply.
One HWT101 read plus one servo position takes about 7.7 ms on the rig.
After a move a servo sends a "move complete" frame by itself, later.
The next request drops it from the input buffer; if it lands during a reply,
that one read fails and the next is fine.

## Hardware node

`nodes/hardware.py` reads the VN-100, the HWT101 and the 4 servos and publishes
them over gRPC at 200 Hz. Run it from `interface_package/`:

```bash
python -m hil_interface.nodes.hardware        # -m is needed, the file uses relative imports
```

Ctrl+C stops it and closes the hardware. Port `50051` (`GRPC_PORT`).

### Topics

| RPC | Message | Fields | Units | From |
| --- | --- | --- | --- | --- |
| `SubscribeAttitude` | `Attitude` | `roll`, `pitch` | rad | VN-100 |
| | | `yaw` | rad | HWT101 |
| | | `x_rate`, `y_rate` | rad/s about body x, y | VN-100 |
| | | `z_rate` | rad/s about body z | HWT101 |
| | | `q_w`, `q_x`, `q_y`, `q_z` | unit quaternion of roll, pitch, yaw (ZYX), `q_w` >= 0 | from the angles above |
| `SubscribeMassDist` | `MassDistance` | `dist_one` … `dist_four` | m per servo, NaN if the servo did not answer | servos |

Every message has a `header`: `stamp` (when the hardware was read) and `seq`
(+1 per tick, the same for both topics, a gap means a lost message).
For attitude, the stamp belongs to the oldest sensor component used in that
message. Republishing cached readings does not make them fresh. The control
nodes check acquisition age as well as transport arrival time.

### How it works

The HWT101 and the 4 servos share one RS485 bus that does one transaction at a
time. One HWT101 read and four servo reads take about 25 ms, so they cannot
all fit in a 200 Hz tick (5 ms). The node splits reading and publishing:

```
bus thread, as fast as the bus allows          200 Hz timer, never waits for the bus
  HWT101 -> newest yaw  ─┐                       read the VN-100 (not on the bus)
  servo 1 -> newest      │                       take the newest yaw and positions
  HWT101 -> newest yaw   ├── newest values ──▶   publish Attitude and MassDistance
  servo 2 -> newest      │
  ...                   ─┘
```

- The bus thread (`bus_callback`) is the only code that uses the bus. It takes
  turns: HWT101, one servo, HWT101, next servo. On the rig that is about 106
  turns per second: the HWT101 is read about 106 times a second, each servo
  about 26 times.
- The 200 Hz timer (`timer_callback`) publishes the newest values. Between two
  bus readings the same value is published again. `MassDistance.header.stamp`
  is the time of the newest servo reading, so a repeated value keeps its age.
- If the HWT101 has no new reading for `IMU_TIMEOUT` (0.5 s), the node stops
  instead of publishing old yaw. One bad reply is only skipped.
- If the bus does not answer at start, the node fails at once.

### Subscribing

A client only needs the address and the generated code, not the node:

```python
import grpc
from hil_interface.grpc_gen import hardware_pb2, hardware_pb2_grpc

stub = hardware_pb2_grpc.HardwareServiceStub(grpc.insecure_channel("localhost:50051"))
for msg in stub.SubscribeAttitude(hardware_pb2.AttitudeSubscribeRequest()):
    print(msg.header.seq, msg.roll, msg.pitch, msg.yaw)   # one message per tick
```

`SubscribeMassDist(hardware_pb2.MassDistSubscribeRequest())` works the same.
Each open stream holds one of the 32 server worker threads (`GRPC_WORKERS`).

### Moving the masses (unary commands)

Three unary calls (one command in, one reply out) move the servos:

| RPC | Request | Does | Driver call |
| --- | --- | --- | --- |
| `SetMassPosition` | `MassPositionCommand` | moves one mass to `position` from the zero point | `servo_move_abs_axis` |
| `SetMassRelative` | `MassRelativeCommand` | moves one mass by `distance` from where it is now | `servo_move_relative_axis` |
| `MassGoHome` | `MassGoHomeCommand` (empty) | sends all 4 masses to their home position | `servo_go_home` for 1-4 |
| `MassStop` | `MassStopCommand` | stops one mass, or all 4 when `motor_id` is 0 (unset) | `servo_stop_relative_axis` and `servo_stop_abs_axis` |

All three reply with `MassCommandReply`, whose `stamp` is when the command went on the bus:

```python
stub.SetMassPosition(hardware_pb2.MassPositionCommand(motor_id=1, position=0.1, speed=300), timeout=2.0)
stub.SetMassRelative(hardware_pb2.MassRelativeCommand(motor_id=1, distance=-0.02), timeout=2.0)
stub.MassStop(hardware_pb2.MassStopCommand(), timeout=2.0)                # all 4, at once
stub.MassStop(hardware_pb2.MassStopCommand(motor_id=2, acc=50), timeout=2.0)  # servo 2, decelerating
reply = stub.MassGoHome(hardware_pb2.MassGoHomeCommand(), timeout=2.0)   # all 4
print(reply.stamp.ToDatetime())
```

| Field | Range | Unset (0) |
| --- | --- | --- |
| `motor_id` | 1-4 | refused |
| `position` (absolute) | m, 0–0.495 from the zero point | 0 m |
| `distance` (relative) | m, +-0.5 per command, negative moves backward | no move |
| `speed` | motor rpm, 0-3000 | 3000 |
| `acc` | 0-255 | 255 |

`MassStopCommand`: `motor_id` 1-4, or 0 (unset) for all 4. `acc` 0-255 is the
deceleration, 0 (unset) stops at once like the driver does, so a stop with no
fields stops everything at once. The node does not know which move a servo is
doing (after a go home nobody does), so it sends both the relative and the
absolute stop to each servo: 2 bus transactions per servo, all 4 in one turn.

- The reply comes when the servo took the command, not when the mass got
  there. Watch `SubscribeMassDist` for that.
- Out of range values are refused with `INVALID_ARGUMENT` and nothing moves.
  Absolute endpoints must be within 0–0.495 m. Relative moves read a fresh
  encoder position on the bus, check the endpoint, and send that absolute target.
- The gRPC thread never uses the bus. It queues the command and the bus thread
  sends it at the start of its next turn, so it never mixes with an IMU read.
  Commands are sent in the order they arrive.
- A servo that does not answer gives `UNAVAILABLE`, the node keeps running.
  A servo refuses a move or home while it is still moving to its last target:
  that gives `FAILED_PRECONDITION`, send it again once the mass stopped.
  `MassGoHome` sends all 4 in one bus turn. If one servo does not answer, the
  others still go home, and the error names the servo that did not answer. If the bus thread does not take the command in `COMMAND_TIMEOUT` (0.5 s)
  it is dropped, never sent late, and the call gives `UNAVAILABLE`.

From the command line, with the node running (**these move the servo**):

```bash
python tests/test_hardware.py --set-mass 1 0.1        # servo 1 to 0.1 m, 3000 rpm
python tests/test_hardware.py --set-mass 1 0.1 300    # 300 rpm
python tests/test_hardware.py --mass-rel 1 -0.02      # servo 1, 2 cm back
python tests/test_hardware.py --mass-home             # all 4 servos home
python tests/test_hardware.py --mass-stop             # all 4 servos stop at once
python tests/test_hardware.py --mass-stop 2           # servo 2 stops
```

### Zero yaw (ZeroYaw)

`ZeroYaw` makes the heading of now yaw 0 in the attitude stream (yaw and its
quaternion; the z rate does not change), for every client, so Hover and the
other controllers hold this heading. It is the "Zero yaw" button under the
attitude readouts in the app.

```python
reply = stub.ZeroYaw(hardware_pb2.ZeroYawCommand(), timeout=2.0)
print(reply.offset)   # rad, the sensor yaw that is now 0, within +-pi
```

- Refused with `FAILED_PRECONDITION` while the wheels get torque commands (one
  in the last 0.5 s, `ZERO_YAW_QUIET`): a running controller would turn the rig
  to the new 0. Stop RW control first.
- A second call replaces the offset. It is kept in the node only, a restart
  starts from the sensor's yaw again (HWT101, or the VN-100 start heading with
  `--no-rs485`).

### Reaction wheel torque (SetRWTorque)

`SetRWTorque` is a unary call that sets the torque of all 4 reaction wheels at once:

```python
reply = stub.SetRWTorque(
    hardware_pb2.RWTorqueCommand(torque_motor1=0.01, torque_motor2=0.0,
                                 torque_motor3=0.0, torque_motor4=-0.01),   # Nm
    timeout=2.0,
)
print(reply.stamp.ToDatetime())   # when the VESC thread sent them
```

- `torque_motor1` ... `torque_motor4` in Nm, each within +-0.05 (`MAX_TORQUE_NM`,
  about 5.4 A at Km 0.00925). An unset torque is 0.
- One torque over the limit, or NaN, refuses the whole command with
  `INVALID_ARGUMENT` and none of the 4 is sent.
- The torque is held until the next command, but at most 0.2 s
  (`TORQUE_WATCHDOG`): a non-zero torque with no new command for that long
  gets 0 Nm once, so a client that crashed or hangs does not leave the wheels
  spinning up. To keep a torque, send it again faster than that, like the
  reaction wheel control node does at 200 Hz. Send all 0 to stop the wheels.
  When the node stops, `motor_close` sets 0 A.
- Only the VESC thread uses the VESCs: the command is queued and sent at the
  start of its next tick (5 ms at most), then the VESCs are read as before.
- A VESC error (USB cable pulled) gives `UNAVAILABLE` and stops the node, like
  a failed VESC read does.

From the command line, with the node running (**this spins the wheels**):

```bash
python tests/test_hardware.py --rw-torque 0.01 0 0 -0.01   # Nm per wheel, sent again at 20 Hz until Ctrl+C, then 0
python tests/test_hardware.py --rw-torque 0 0 0 0          # stop
```

### UI node

`ui/app.py` is the UI node of the system diagram, a Qt window (PySide6,
graphs by pyqtgraph). It runs on any machine that reaches the rig, needs only
`requirements-ui.txt` (none of the hardware or control libraries), and
connects to the hardware node (port 50051), the RW control node (port 50052)
and the AMB control node (port 50053).
On a machine that only shows the GUI (a laptop), from `interface_package/`:

```bash
python3 -m venv .venv
.venv/bin/pip install -r requirements-ui.txt
.venv/bin/pip install -e .
.venv/bin/hil-ui --host 192.168.68.65                  # the nodes on the rig computer
```

`hil-ui` is the same as `python -m hil_interface.ui.app`, it takes the same
options:

```bash
python -m hil_interface.ui.app                        # nodes on this machine
python -m hil_interface.ui.app --host 192.168.68.65   # nodes on the rig
python -m hil_interface.ui.app --host 192.168.68.65 --hw-port 50051 --rw-port 50052 --amb-port 50053
python tests/test_ui.py --mock                    # no hardware: every node on fake drivers in the UI process
```

If the rig IP or a port changes, type it in the bar on top of the window and press **Connect** (or Enter): the window switches to the new
address without a restart. A goal running on an old control node stops.

One window, refreshed at 20 Hz, in the glass-cockpit color code: white for
measured values, magenta for targets and setpoints, green for an engaged
mode, cyan for what you type in, amber for caution, red for a fault. Fonts:
Barlow and Barlow Condensed, bundled in `src/hil_interface/ui/fonts/` (SIL Open
Font License).

- **Top bar:** rig IP, the 3 ports, **Connect**, a light per node (green
  connected, orange connecting, red no answer), **Record** (a CSV of every
  attitude message with the newest of the other streams, in `~/hil_logs/`,
  `ui/recorder.py`, see [docs/usage.md](docs/usage.md#recording-data)) and **STOP ALL**.
- **Left, mode:** RW and AMB switch on and off on their own and can run
  together: Hover holds the attitude while AMB moves the masses to take the
  gravity torque off the wheels. Switching one off sends its Stop, **Idle**
  switches both off. The panels of the modes that are on show, the column
  scrolls when both are.
- **Left with RW on (or Idle), RW control (#5, #6):** **Hover** (roll, pitch,
  yaw 0) and **Moveto** (roll, pitch, yaw in
  deg) only work in RW mode, with the **PD** or **LQR** controller
  (`RWGoal.controller`, PD when unset). **RW Stop**, the status of
  the running goal (state in color, holding, controller, goal, body torque,
  the reason of a Stop, red for a fault), **Set gains** for the PD gains
  (`SetPDGains`) and **Set LQR weights** for the LQR Q and R (`SetLQRWeights`,
  defaults `LQR_WEIGHTS` in `nodes/rw_control.py`).
- **Left with AMB on, mass balancing:** **Balance** with the roll and pitch to
  hold (deg, default the level reading of the rig, **Use current** takes the
  roll, pitch of now), MPC or LQI, **XY pre-balanced**, **AMB Stop**, and the
  status: centering or the controller and its step, tracking, the Kalman
  estimate, the 4 mass targets and the reason of a Stop.
- **Center, attitude indicator:** sky and ground roll and pitch with the
  rig, the yaw on the heading tape, the goal as a magenta dashed horizon and
  bug (the RW goal while Hover or Moveto runs, else the AMB setpoint). Next to
  it roll, pitch, yaw in large numbers with their rates and goals, and what
  runs now (reaction wheels, mass balancing).
- **Center, graphs of the last 10 s:** attitude with the goal dashed, wheel
  rpm and wheel torque (measured, the commanded `u` dashed) side by side, the body torque the RW control
  node commands and the mass positions with the AMB targets dashed.
- **Right, Wheels tab (#9):** rpm, measured torque, power and voltage of each
  wheel, with the stream rate, `seq` and age. From another machine the age
  includes the clock offset to the rig.
- **Right, Masses tab (#10):** the 4 positions, speed and acc, **Go to**
  (`SetMassPosition`), **Move** (`SetMassRelative`) and **Stop** (`MassStop`,
  with the acc) per mass. **Home all** (`MassGoHome`) asks first.

**STOP ALL** or the Esc key stops AMB, the 4 masses and the wheels at once
without asking. The UI never sets wheel torques itself: only the RW control
node does. Closing the window cancels the goal streams, which stops the wheels
and the masses. The control nodes ping the UI every second, so a UI that is
gone without closing (WiFi lost) also stops them, within about 2 s. The nodes check the
values, a refused command shows its reason in the status bar. If the
hardware node stops, its streams retry once a second.

### AMB control node

`nodes/amb_control.py` (port 50053, `proto/amb_control.proto`) balances the
platform with the 4 masses. `control/mass_balance.py` uses the local
`AutoMassBalancing/ModelInit_ZOH_10_MATLAB_numeric` reference for normal MPC
and LQI; the XY pre-balanced MPC retains its previous model:

- **MPC** (`MassBalanceMPC`, the app's default and the goal's default): the
  model linearized once at the startup encoder positions, 10 states
  `[roll, pitch, x rate, y rate, integral roll, integral pitch, mass offsets 1–4]`, a
  constrained QP (ProxSuite dense ProxQP, native bounds, each solve starting from the
  previous result with fresh proximal parameters) with rail
  and travel bounds. `keepZ` fixes the sum of commanded positions to the startup
  sum, so encoder noise is not amplified through the actuator lag. Exact ZOH
  is sampled at 0.5 s; physical actuator lag remains 1.243 s (the reference's
  pole 0.2 at 2 s), rather than changing when the sampling period changes.
  States, previous commands and rail bounds use offsets from the fixed startup
  snapshot; commands sent to hardware remain absolute metres. ZOH discretization
  (`control.c2d`) and the terminal cost (`control.dlqr`, scipy method, the same call
  that gives the LQI gain) come from python-control, as in `reaction_wheel.py`; the
  prediction horizon is 30 steps (15 s). Physical constants match
  the numerical reference (platform 25.7 kg, masses 0.25 kg, full XY inertia,
  R0 z = -0.005 m). **XY pre-balanced** retains the previous 11-state, five-step
  preset because the supplied folder does not contain `ModelInit_PostBalance.m`.
- **LQI** (`MassBalanceLQI`, `hil_app/MainLQI4.m`): the MPC's 10-state model at
  2 s, the infinite-horizon gain `dlqr(Ad, Bd, Q10, R_LQI)` on the 4 mass
  offsets directly (no torque allocation), then the per-step travel limit and
  keepZ (MainLQI4's `projectBoxSum`). It shares the MPC's Kalman filter, tracking
  gate, integral and its freeze at the travel limits. Differences from
  MainLQI4: offsets instead of absolute positions in the state, a two-sided
  tracking gate (MainLQI4 holds only for `d_meas - d_cmd > tol`), R_LQI instead
  of R_MPC, and no bumpless transfer (MainLQI4's is overwritten before use).
  R_LQI defaults to 5000: with MainLQI4's R 50 the nonlinear simulation of
  `tests/test_zoh_model.py` limit-cycles at 12-46 deg at the rig's travel
  limits, at 5000 it settles from 3 deg at 1 and 5 mm/s. From 10 deg at 1 mm/s
  it has not settled after 600 s (the MPC settles within 300 s), and a `du_max`
  faster than the masses (10 mm per 2 s at 1 mm/s) limit-cycles at 9-15 deg
  (the MPC drifts too, 4-6 deg). Not tried on the rig yet.
- **Z** (`MassBalanceZ`, `AutoMassBalancing/LeastSquare.m`, goal mode `AMB_Z`):
  one sample of attitude and rates per sample period; each batch solves the
  gravity-torque least squares for the CoM (x, y, z) and, when it is observable
  (rank 3, condition under 1e6) with z <= 0, moves the masses to shift the CoM
  back by Kr of it, at most `du_max` per mass. A moving mass or a sample gap
  restarts the batch. `AMBGoal.z` (`AMBZSettings`) sets Kr x y z (0.04), the
  batch (60 s, 5-600), the sample period (0.25 s, 0.1-1: the node steps on a
  0.1 s tick, so 0.25 s lands on 0.3 s), `du_max` (2 mm) and `d_track_tol`
  (1 mm); Z no longer reads them from `AMBGoal.weights`. `AMBStatus` carries the batch so far (`z_batch_s`,
  `z_samples`, `z_rank`, `z_condition`, `z_tilt_span`), why it is not growing
  (`z_note`), the last result (`z_result`) and `com_nominal` next to `com_est`.

Normal MPC defaults to the reference's **example tuning**, since actual UI
weights were not supplied: attitude `(100,100,50,50)`, integrals `(5,5)`, mass
weight 5, input-change weight 50. A goal can carry its own `AMBWeights`
(`hil_app/UI_Requirement.md` 3.3, 3.4): the 10 Q diagonal entries in state order
`roll, pitch, x rate, y rate, ∫roll, ∫pitch, d1–d4`, the 4 R entries on the
target changes, `du_max` and `d_track_tol` in metres (the UIs show mm). They
apply from the next Balance, which re-snapshots the startup positions and the
integral; MATLAB's `newTuning` re-solves mid-run instead. Bad weights are refused
with INVALID_ARGUMENT before anything moves, a running goal keeps running. LQI
takes the same `AMBWeights` with its own defaults (`LQI_WEIGHTS`, R 5000), XY
pre-balanced ignores them. The reference travel limits (50 mm/step, 80 mm
tracking tolerance) are replaced by the existing rig calibration (2 mm per 2 s, 1 mm
tolerance).
The normal plant now includes the reference's diagnostic constant gravity torque
at non-equilibrium startup positions. Its Kalman prediction includes measured
mass states and previous commands. Integral growth freezes at active travel/rail
limits while unwinding remains possible, and the node uses actual elapsed time.
ProxQP results must report SOLVED and pass independent constraint checks; failures
hold the previous target and discard the cached solver. No MATLAB execution or
powered rig validation of the new MPC or LQI has been performed.

Each step reads roll, pitch and the body rates from the attitude stream
(VN-100 roll, pitch, HWT101 z) and the 4 positions, and sends the 4 targets
as `SetMassPosition` at speed 2880 and the goal's Acc (1–255, default 64).
Every step is logged to the journal (`journalctl -u hil-amb-control`).

- Zero is where the servo encoders were at power on, like in the app: start
  the rig with the masses at that end of the rails.
- With a mass under the start minimum (0.01 m for MPC and LQI, the app's
  `INIT_MIN_D`), **Balance** first moves all 4 together to
  0.20 m (centering, a fault after 240 s), then starts the controller. The targets
  stay within 0.001-0.495 m. The normal MPC's default target change is 0.5 mm
  every 0.5 s (the same 1 mm/s rate); XY pre-balanced and LQI keep 2 mm per 2 s. `du_max` remains metres per original 2 s interval,
  so existing clients and saved profiles retain their configured travel rate.
  A mass more than 1 mm
  behind its target holds the targets and error integral (tracking no).
- The masses move about 1 mm/s at the app's speed, slower than a step: a
  servo still moving refuses the next target and keeps its last one (busy in
  the status), like in the app, which never read the replies.
- AMB sends `MassKeepalive` before starting and every active tick. The hardware
  node stops all masses if that lease is not refreshed for 0.5 s. Manual moves
  without a lease still run to their target. Every way out of Balance also
  sends `MassStop`: AMB Stop, the goal
  stream closed, and a fault. Faults: no attitude or mass position for 0.5 s,
  a servo that does not answer, a mass off the rail, a tilt past 45 deg
  (`MAX_TILT`, the unbalanced platform leans past 30 deg on the air bearing), a mass command refused.

```bash
python -m hil_interface.nodes.amb_control    # from interface_package/, the hardware node running
```

### Start at boot (systemd)

On the rig the 3 nodes run as systemd services, see
[docs/installation.md](docs/installation.md#6-start-the-nodes-at-boot-systemd).

### Changing the proto

After editing a proto, regenerate `grpc_gen/` from `interface_package/`
(`proto/hardware.proto` here, the same for the others):

```bash
python -m grpc_tools.protoc -Ihil_interface/grpc_gen=proto \
    --python_out=src --pyi_out=src --grpc_python_out=src proto/hardware.proto
```

The `-I...=proto` mapping keeps the `from hil_interface.grpc_gen import ...`
imports in the generated files.

### Checking the node

With the node running, in another terminal:

```bash
python tests/test_hardware.py --node         # pass / fail, both topics
python tests/test_hardware.py --hz           # publish rate of both topics, once a second
python tests/test_hardware.py --echo         # attitude live
python tests/test_hardware.py --echo-mass    # mass distance live
```

`--hz` also shows how often the data really changed. A still HWT101 sits in
its zero-rate deadband and gives the same yaw, so "new HWT101 values" can be 0
while the node runs fine.

## Tests

Run these from the `interface_package/` folder. Unit tests use simulated
hardware, nothing moves. `test_hardware.py` runs the real node and gRPC
server on fake drivers:

```bash
python -m unittest tests/test_vesc.py tests/test_vn100.py tests/test_rs485.py tests/test_common.py tests/test_hardware.py tests/test_rw_control.py tests/test_amb_control.py tests/test_mass_balance.py tests/test_zoh_model.py tests/test_recorder.py tests/test_ui.py
```

Tests and UIs on the real hardware (the `test_hardware.py` ones need the
node running, see [Hardware node](#hardware-node)):

| Command | What it does |
| --- | --- |
| `python tests/test_vesc.py --hardware` | spins each reaction wheel, max 0.3 A |
| `python tests/test_vesc.py --ui` | UI to run each wheel (`--mock` for no hardware) |
| `python tests/test_vesc.py --stream` | prints rpm, power and voltage of each wheel live, read only (`--wheels 1,3` for some, `--mock` for no hardware) |
| `python tests/test_vn100.py --hardware` | checks the VN-100 stream, keep it still |
| `python tests/test_vn100.py --stream` | prints the VN-100 angles live |
| `python tests/test_rs485.py` | prints the encoders and IMU yaw live |
| `python tests/test_rs485.py --ui` | UI to move each servo axis (`--mock` for no hardware) |
| `python tests/test_hardware.py --node` | checks the running node, both topics: 200 Hz, no lost samples, angles, rates, positions, latency |
| `python tests/test_hardware.py --echo` | prints the node's attitude stream live with its rate and latency |
| `python tests/test_hardware.py --echo-mass` | prints the node's mass distance stream live |
| `python tests/test_hardware.py --echo-rw` | prints the node's reaction wheel telemetry live |
| `python tests/test_hardware.py --echo-all` | everything the node publishes, all topics in one live view |
| `python tests/test_hardware.py --set-mass 1 0.1` | moves servo 1 to 0.1 m through the node (unary `SetMassPosition`) |
| `python tests/test_hardware.py --mass-rel 1 -0.02` | moves servo 1 back 2 cm through the node (unary `SetMassRelative`) |
| `python tests/test_hardware.py --mass-home` | sends all 4 servos home through the node (unary `MassGoHome`) |
| `python tests/test_hardware.py --rw-torque 0.01 0 0 0` | sets the 4 wheel torques in Nm through the node (unary `SetRWTorque`, max 0.05) until Ctrl+C, `0 0 0 0` stops |
| `python tests/test_hardware.py --mass-stop` | stops all 4 servos at once through the node (unary `MassStop`, `--mass-stop 2` for one) |
| `python -m hil_interface.ui.app` | the UI node: every topic live, the mass commands and the RW goals (**moves the servos and the wheels**) |
| `python tests/test_ui.py --mock` | the same window on both nodes running on fake drivers, no hardware |
| `python tests/test_hardware.py --hz` | prints the publish rate of both topics once a second, like `ros2 topic hz` |

## Timing benchmark

`tools/bench_timing.py` times every driver call (min / median / p95 / p99 / max)
and gives the max safe loop rate (1 / p99) for each device. Run it before picking
loop rates. Read only by default, the wheels stay at 0 A and no servo moves:

```bash
python tools/bench_timing.py                   # vn, vesc, rs and OS sleep, one after another
python tools/bench_timing.py --device rs       # one device
python tools/bench_timing.py --concurrent      # vn, vesc and rs at the same time
python tools/bench_timing.py --writes          # also time servo stop commands
python tools/bench_timing.py --mock -n 100     # simulated hardware, checks the script
python tools/bench_timing.py --csv bench.csv   # also save every sample
```

The sleep test with `SCHED_FIFO` needs root or `CAP_SYS_NICE`, without it that
part is skipped.

The FTDI latency timer must be 1 ms for the bus timings above, see
[docs/installation.md](docs/installation.md#5-ftdi-latency-timer).

## Client guide

How to use the hardware node from your own program: read the sensors with the
3 streams, and move the masses and the reaction wheels with the unary commands.
The node must be running (`python -m hil_interface.nodes.hardware`).

### Connect

The client needs `grpcio` and the generated code. In this venv, `hil_interface`
is already installed. In another project, either install this package
(`pip install -e interface_package`) or generate the code from
`proto/hardware.proto`, see [Changing the proto](#changing-the-proto).

```python
import grpc
from hil_interface.grpc_gen import hardware_pb2, hardware_pb2_grpc

channel = grpc.insecure_channel("localhost:50051")   # the node's IP on another machine
stub = hardware_pb2_grpc.HardwareServiceStub(channel)
```

One channel and one stub are enough for everything below, also from several threads.

### Subscribe to the sensors (server streaming)

Each `Subscribe...` call sends one empty request and gets a message every 5 ms
(200 Hz) until you stop it. Looping over the call blocks, so run each stream in
its own thread if you need more than one, see [Example program](#example-program).

**Attitude** (VN-100 and HWT101CT):

```python
for msg in stub.SubscribeAttitude(hardware_pb2.AttitudeSubscribeRequest()):
    print(msg.header.seq, msg.roll, msg.pitch, msg.yaw)   # rad
    print(msg.x_rate, msg.y_rate, msg.z_rate)             # rad/s
    print(msg.q_w, msg.q_x, msg.q_y, msg.q_z)             # the same attitude as a quaternion
```

**Mass distance** (the 4 servo positions):

```python
for msg in stub.SubscribeMassDist(hardware_pb2.MassDistSubscribeRequest()):
    print(msg.dist_one, msg.dist_two, msg.dist_three, msg.dist_four)   # m, NaN: no answer
```

**Reaction wheel telemetry** (the 4 VESCs):

```python
for msg in stub.SubscribeRWTele(hardware_pb2.RWTeleSubscribeRequest()):
    for motor in msg.motors:   # motors[0] is wheel 1
        print(motor.motor_id, motor.rpm, motor.power, motor.vin)   # rpm, W, V, NaN: no answer
```

| Stream | Message | Fields | Units |
| --- | --- | --- | --- |
| `SubscribeAttitude` | `Attitude` | `roll`, `pitch`, `yaw` | rad |
| | | `x_rate`, `y_rate`, `z_rate` | rad/s |
| | | `q_w`, `q_x`, `q_y`, `q_z` | unit quaternion (ZYX of roll, pitch, yaw), `q_w` >= 0 |
| `SubscribeMassDist` | `MassDistance` | `dist_one` ... `dist_four` | m, NaN if that servo did not answer |
| `SubscribeRWTele` | `RWTele` | `motors[i].motor_id` | 1-4 |
| | | `motors[i].rpm` | motor rpm |
| | | `motors[i].power` | W |
| | | `motors[i].vin` | V |

Every message also has a `header`:

- `header.seq`: +1 per message, the same on all 3 streams at the same moment. A
  gap means you missed messages because your loop was too slow.
- `header.stamp`: when the hardware was really read. The servos and the HWT101CT
  are slower than 200 Hz, so a value can repeat with the same stamp until a new
  reading comes. Get the age with `time.time_ns() - msg.header.stamp.ToNanoseconds()`.

To stop a stream, call `cancel()` on it (or `break` out of the loop and cancel):

```python
stream = stub.SubscribeAttitude(hardware_pb2.AttitudeSubscribeRequest())
for msg in stream:
    if msg.header.seq > 1000:
        break
stream.cancel()   # frees the node's worker thread for this stream
```

The node has 32 worker threads (`GRPC_WORKERS`), and each open stream holds one.
Cancel the streams you do not need.

### Control the masses (unary)

A unary call sends one command and waits for one reply. The reply comes when the
servo took the command, not when the mass got there: watch `SubscribeMassDist`
for that. Always pass a `timeout`.

```python
# servo 1 to 0.1 m from the zero point, at 3000 rpm (the default)
stub.SetMassPosition(hardware_pb2.MassPositionCommand(motor_id=1, position=0.1), timeout=2.0)

# servo 2 back by 2 cm from where it is now, slower
stub.SetMassRelative(hardware_pb2.MassRelativeCommand(motor_id=2, distance=-0.02, speed=500), timeout=2.0)

# all 4 servos home
stub.MassGoHome(hardware_pb2.MassGoHomeCommand(), timeout=2.0)

# stop servo 3 with deceleration 50, then stop all 4 at once
stub.MassStop(hardware_pb2.MassStopCommand(motor_id=3, acc=50), timeout=2.0)
stub.MassStop(hardware_pb2.MassStopCommand(), timeout=2.0)
```

| Command | Fields | Range | Unset (0) |
| --- | --- | --- | --- |
| `SetMassPosition` | `motor_id` | 1-4 | refused |
| | `position` | m, +-0.5 from the zero point | 0 m |
| | `speed`, `acc` | rpm 0-3000, acc 0-255 | 3000, 255 |
| `SetMassRelative` | `motor_id` | 1-4 | refused |
| | `distance` | m, +-0.5 per command, negative moves backward | no move |
| | `speed`, `acc` | rpm 0-3000, acc 0-255 | 3000, 255 |
| `MassGoHome` | none | | all 4 go home |
| `MassStop` | `motor_id` | 1-4 | 0: all 4 |
| | `acc` | deceleration 0-255 | 0: stop at once |

Every mass command replies with `MassCommandReply`, whose `stamp` is when the
command went on the bus.

### Control the reaction wheels (unary)

`SetRWTorque` sets the torque of all 4 wheels at once, in Nm, each within +-0.05.
An unset wheel gets 0. **The torque stays on until the next command, at most
0.2 s**: then the node sets 0 Nm by itself (`TORQUE_WATCHDOG`), also when your
program crashes. To keep a torque, send it again faster than every 0.2 s. Still
send 0 when you are done, the watchdog is the last line, not the way to stop:

```python
stub.SetRWTorque(hardware_pb2.RWTorqueCommand(
    torque_motor1=0.01, torque_motor2=0.0, torque_motor3=0.0, torque_motor4=-0.01,   # Nm
), timeout=2.0)

stub.SetRWTorque(hardware_pb2.RWTorqueCommand(), timeout=2.0)   # all 4 to 0 Nm
```

The reply is `RWTorqueReply`, whose `stamp` is when the torques were sent to the VESCs.

### Errors

A refused command raises `grpc.RpcError`. Its `code()` says why and `details()`
says what to fix:

```python
try:
    stub.SetMassPosition(hardware_pb2.MassPositionCommand(motor_id=1, position=0.9), timeout=2.0)
except grpc.RpcError as error:
    print(error.code().name, error.details())   # INVALID_ARGUMENT position 0.9 m, expected +-0.5
```

| Code | Meaning | Did anything move? |
| --- | --- | --- |
| `INVALID_ARGUMENT` | A value is out of range, like a position over 0.5 m or a torque over 0.05 Nm | No |
| `UNAVAILABLE` | A servo or VESC did not answer, the node was busy for 0.5 s, or the node is not running | Only the servos that answered |
| `FAILED_PRECONDITION` | A servo refused a move or home: it is still moving to its last target | Only the servos that took it |
| `DEADLINE_EXCEEDED` | Your `timeout` ran out before the reply came | Maybe, check the streams |

### Example program

Reads all 3 streams in the background, moves a mass, spins the wheels for 2 s,
and leaves everything stopped. **This moves the hardware.**

```python
import threading
import time

import grpc
from hil_interface.grpc_gen import hardware_pb2, hardware_pb2_grpc

stub = hardware_pb2_grpc.HardwareServiceStub(grpc.insecure_channel("localhost:50051"))
latest = {}  # newest message of each stream


def listen(name, stream):
    try:
        for msg in stream:
            latest[name] = msg
    except grpc.RpcError as error:
        if error.code() != grpc.StatusCode.CANCELLED:   # CANCELLED: we stopped it
            print(f"{name} stream ended: {error.code().name}")


streams = {
    "attitude": stub.SubscribeAttitude(hardware_pb2.AttitudeSubscribeRequest()),
    "massdist": stub.SubscribeMassDist(hardware_pb2.MassDistSubscribeRequest()),
    "rwtele": stub.SubscribeRWTele(hardware_pb2.RWTeleSubscribeRequest()),
}
for name, stream in streams.items():
    threading.Thread(target=listen, args=(name, stream), daemon=True).start()

try:
    stub.SetMassPosition(hardware_pb2.MassPositionCommand(motor_id=1, position=0.05), timeout=2.0)
    end = time.time() + 2.0
    while time.time() < end:
        # sent again every 0.1 s, the node sets 0 Nm after 0.2 s without a new one
        stub.SetRWTorque(hardware_pb2.RWTorqueCommand(torque_motor1=0.01), timeout=2.0)
        time.sleep(0.1)
        if latest.keys() >= streams.keys():
            att, mass, rw = latest["attitude"], latest["massdist"], latest["rwtele"]
            print(f"yaw {att.yaw:+.3f} rad | mass 1 {mass.dist_one:.4f} m | wheel 1 {rw.motors[0].rpm:.0f} rpm")
except grpc.RpcError as error:
    print(f"command refused: {error.code().name}: {error.details()}")
finally:
    stub.SetRWTorque(hardware_pb2.RWTorqueCommand(), timeout=2.0)   # wheels to 0 Nm
    stub.MassStop(hardware_pb2.MassStopCommand(), timeout=2.0)       # all masses stop
    for stream in streams.values():
        stream.cancel()
```

To try a client without the hardware, `python tests/test_ui.py --mock`
runs the nodes on fake drivers. For a script, start the same mock node in your
script with `start_mock_node()` from `tests/test_hardware.py`: it returns
`(node, server, host)`, use `host` in place of `"localhost:50051"`.

# Tunnel

```bash
ssh -N -o ExitOnForwardFailure=yes \
  -L 127.0.0.1:50051:127.0.0.1:50051 \
  -L 127.0.0.1:50052:127.0.0.1:50052 \
  -L 127.0.0.1:50053:127.0.0.1:50053 \
  lunarteam@192.168.68.55

```
