# interface_package

Python interface for the hardware-in-the-loop rig, installed as `hil_interface`:

| Module (in `src/`) | Class | Hardware | Port |
| --- | --- | --- | --- |
| `hil_interface/drivers/vesc.py` | `VESCInterface` | 4 reaction wheels on VESC motor controllers (USB) | `/dev/vesc_motor1` … `/dev/vesc_motor4` |
| `hil_interface/drivers/vn100.py` | `VNInterface` | VectorNav VN-100 IMU (USB) | `/dev/vn100` |
| `hil_interface/drivers/rs485.py` | `RSInterface` | 4 MKS servo lead-screw axes (MKS serial protocol) + WITMOTION HWT101CT IMU (Modbus RTU) on one RS485 bus | `/dev/rs485` |

On top of the drivers, `hil_interface/nodes/hardware.py` reads the hardware and
publishes it over gRPC at 200 Hz, like a ROS 2 node, see [Hardware node](#hardware-node).

## Layout

```
interface_package/
├── pyproject.toml              # pip install -e makes hil_interface importable
├── requirements.txt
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
│   │   └── mass_balance.py     # MassBalanceMPC and MassBalanceLQI of the mass-balance app
│   ├── nodes/                  # the gRPC servers, run on the rig (python -m hil_interface.nodes.<name>)
│   │   ├── hardware.py         # the hardware node, uses the drivers
│   │   ├── rw_control.py       # the RW control node, a client of the hardware node
│   │   └── amb_control.py      # the AMB control node, a client of the hardware node
│   ├── ui/                     # the UI node window, runs on the laptop (hil-ui)
│   │   ├── app.py              # the window, a client of every node
│   │   ├── clients.py          # RWClient, AMBClient: the goal streams, no Qt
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

Tested on Ubuntu 24.04 with Python 3.12.

## Requirements

### System packages

```bash
sudo apt install python3-venv python3-tk git
```

`python3-tk` is only needed for the test UIs of the drivers (`--ui`).

### Python packages

| Package | Version | Used by | Install from |
| --- | --- | --- | --- |
| `pyserial` | 3.5 | `drivers.rs485`, `drivers.vesc` | PyPI |
| `crccheck` | 1.3.1 | `pyvesc` | PyPI |
| `pyvesc` | 1.0.5, GitHub commit `d2f2076` | `drivers.vesc` | GitHub, **not PyPI**: the PyPI 1.0.5 has no `VESC` class |
| `vectornav` | 1.2.0 | `drivers.vn100` | VectorNav SDK download, **not on PyPI** |
| `grpcio` | 1.84.0 | `nodes`, `ui` | PyPI |
| `grpcio-tools` | 1.84.0 | regenerating `grpc_gen/` from the proto | PyPI |
| `numpy`, `numpy-quaternion` | 2.5.4, 2024.0.13 | `common`, `control`, `nodes` | PyPI |
| `clarabel`, `scipy` | 0.11.1, 1.18.1 | `control.mass_balance` (the MPC) | PyPI |
| `control`, `proxsuite`, `pdaqp` | 0.10.2, 0.8.2, not pinned | `control.reaction_wheel` | PyPI |

## Install

1. Make the virtual environment in the repo root (all packages share it), install
   the packages from `requirements.txt` and install `hil_interface` itself in editable mode (code changes apply without
   reinstalling):

   ```bash
   cd HardwareInLoop
   python3 -m venv HIL_venv
   source HIL_venv/bin/activate
   pip install -r interface_package/requirements.txt
   pip install -e interface_package
   ```

2. Install the VectorNav SDK. Download VectorNav SDK 1.2.0 from VectorNav's
   website, unzip it (for example to `~/vectornav-sdk-1-2-0`) and install its
   Python package into the venv:

   ```bash
   pip install ~/vectornav-sdk-1-2-0/python
   ```

   This builds a C++ extension, so it takes a while. `pybind11` is pulled in
   automatically.

3. Check that everything imports:

   ```bash
   python -c "import serial, vectornav; from pyvesc import VESC; print('ok')"
   ```

## Device names (udev rules)

The code opens fixed names like `/dev/rs485` instead of `/dev/ttyUSB0`, because
the `ttyUSB`/`ttyACM` numbers change every boot. The names come from udev rules
in `/etc/udev/rules.d/`:

| Rule file | Makes | Matches on |
| --- | --- | --- |
| `99-vn100.rules` | `/dev/vn100` | the VN-100's FTDI serial number |
| `99-rs485.rules` | `/dev/rs485` | the RS485 adapter's FTDI serial number |
| `99-vesc.rules` | `/dev/vesc_motor1` … `4` | the USB port each VESC is plugged into |

Example rules:

```
SUBSYSTEM=="tty", ENV{ID_VENDOR_ID}=="0403", ENV{ID_MODEL_ID}=="6015", ENV{ID_SERIAL_SHORT}=="<serial>", SYMLINK+="vn100", MODE="0666"
SUBSYSTEM=="tty", ENV{ID_PATH}=="<usb path>", SYMLINK+="vesc_motor1", MODE="0666"
```

On a new machine, find the serial number or USB path of a device with
`udevadm info -q property -n /dev/ttyUSB0` and put it in the rule. The VESC rules
match the USB port, so **each VESC must stay in the same USB port**. Reload
after editing:

```bash
sudo udevadm control --reload-rules && sudo udevadm trigger
ls -l /dev/rs485 /dev/vn100 /dev/vesc_motor*
```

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
- If the HWT101 has no new reading for `IMU_TIMEOUT` (0.1 s), the node stops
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
| `position` (absolute) | m, +-0.5 from the zero point | 0 m |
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
- Out of range values are refused with `INVALID_ARGUMENT` and nothing moves,
  the driver would clamp them silently. A relative move only checks its own
  distance, not where the mass ends up.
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
Barlow and Barlow Condensed, bundled in `src/hil_interface/fonts/` (SIL Open
Font License).

- **Top bar:** rig IP, the 3 ports, **Connect**, a light per node (green
  connected, orange connecting, red no answer) and **STOP ALL**.
- **Left, mode:** RW and AMB switch on and off on their own and can run
  together: Hover holds the attitude while AMB moves the masses to take the
  gravity torque off the wheels. Switching one off sends its Stop, **Idle**
  switches both off. The panels of the modes that are on show, the column
  scrolls when both are.
- **Left with RW on (or Idle), RW control (#5, #6):** **Hover** (roll, pitch
  0, holds the yaw it has when pressed) and **Moveto** (roll, pitch, yaw in
  deg) only work in RW mode. The PD uses wheels 1, 3, 4 (`WHEELS` in
  `nodes/rw_control.py`): wheel 2 does not turn on the rig. **RW Stop**, the status of
  the running goal (state in color, holding, goal, body torque, the reason of
  a Stop, red for a fault) and **Set gains** for the PD gains (`SetPDGains`).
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
  rpm and measured wheel torque side by side, the body torque the RW control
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
platform with the 4 masses, with the 2 run modes of the
[mass-balance](https://github.com/ratchanonth60/mass-balance) app, ported to
`control/mass_balance.py` with its weights, quirks included:

- **MPC** (`MassBalanceMPC`, the app's default and the goal's default): the
  model linearized at the start positions, 11 states with the 4 masses, a
  constrained QP (Clarabel, like the app) with the rail bounds, `du_max` per
  step and `keepZ` (the sum of the 4 positions stays what it was at the
  start). One step per 2 s. **XY pre-balanced** picks the app's
  `ModelInit_PostBalance` preset.
- **LQI** (`MassBalanceLQI`): gains from the Ts = 1 s model, the error
  integrated over the real 3.25 s, the Pinv mass solver only. One step per 3.25 s.

Each step reads roll, pitch and the body rates from the attitude stream
(VN-100 roll, pitch, HWT101 z) and the 4 positions, and sends the 4 targets
as `SetMassPosition` at the app's speed (2880, about 1 mm/s) and acc 64.
Every step is logged to the journal (`journalctl -u hil-amb-control`).

- Zero is where the servo encoders were at power on, like in the app: start
  the rig with the masses at that end of the rails.
- With a mass under the start minimum (MPC 0.01 m, LQI 0.05 m, the app's
  `INIT_MIN_D`), **Balance** first moves all 4 together to
  0.20 m (centering, a fault after 240 s), then starts the controller. The targets
  stay within 0.001-0.495 m and move at most 0.010 m per step. A mass more
  than 0.030 m behind its target holds the targets (tracking no).
- The masses move about 1 mm/s at the app's speed, slower than a step: a
  servo still moving refuses the next target and keeps its last one (busy in
  the status), like in the app, which never read the replies.
- The masses have no watchdog in the hardware node (a move runs to its
  target), so every way out of Balance sends `MassStop`: AMB Stop, the goal
  stream closed, and a fault. Faults: no attitude or mass position for 0.5 s,
  a servo that does not answer, a mass off the rail, a tilt past 45 deg
  (`MAX_TILT`, the unbalanced platform leans past 30 deg on the air bearing), a mass command refused.

```bash
python -m hil_interface.nodes.amb_control    # from interface_package/, the hardware node running
```

### Start at boot (systemd)

On the rig computer (LattePanda) the hardware node and the control nodes run
as systemd services: they start at boot and start again 3 s after they stop.
The unit files are in `systemd/`, they expect the repo at
`~/HIL_Interface` and the venv at `~/HardwareInLoop/HIL_venv` of user
`lunarteam`. Install once:

```bash
sudo cp systemd/hil-hardware.service systemd/hil-rw-control.service systemd/hil-amb-control.service /etc/systemd/system/
sudo systemctl daemon-reload
sudo systemctl enable --now hil-hardware hil-rw-control hil-amb-control
```

```bash
systemctl status hil-hardware hil-rw-control hil-amb-control   # running?
journalctl -u hil-hardware -u hil-rw-control -u hil-amb-control -f
sudo systemctl restart hil-hardware                   # after a code update
sudo systemctl stop hil-amb-control hil-rw-control hil-hardware   # to run a node by hand
```

To run the hardware node without the RS485 bus: `sudo systemctl edit
hil-hardware`, add `[Service]` and `Environment=HW_ARGS=--no-rs485`, then
restart it. systemd stops the
nodes with SIGINT, the Ctrl+C path that sets the wheels to 0 A and stops the masses.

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
python -m unittest tests/test_vesc.py tests/test_vn100.py tests/test_rs485.py tests/test_common.py tests/test_hardware.py tests/test_rw_control.py tests/test_amb_control.py tests/test_ui.py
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

### FTDI latency timer

The VN-100 and the RS485 adapter are FTDI chips. By default the Linux driver
holds received bytes up to 16 ms before passing them on, which slows every
reply on the bus. The benchmark prints the value for each port. Set it to 1 ms:

```bash
echo 1 | sudo tee /sys/bus/usb-serial/devices/ttyUSB0/latency_timer   # until reboot
```

To keep it after a reboot, install the rule `~/99-ftdi-latency.rules`.
It sets 1 ms on every FTDI adapter when it is plugged in (the timer belongs to
the usb-serial device, not the tty, so it cannot go in the tty rules above).
On a new machine, make `~/99-ftdi-latency.rules` with this line:

```
ACTION=="add", SUBSYSTEM=="usb-serial", DRIVER=="ftdi_sio", ATTR{latency_timer}="1"
```

```bash
sudo cp ~/99-ftdi-latency.rules /etc/udev/rules.d/
sudo udevadm control --reload-rules
sudo udevadm trigger --action=add --subsystem-match=usb-serial
sudo udevadm settle                                       # wait until udev applied it
cat /sys/bus/usb-serial/devices/ttyUSB*/latency_timer   # all 1
```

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
