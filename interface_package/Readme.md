# interface_package

Python interface for the hardware-in-the-loop rig, installed as `hil_interface`:

| Module (in `src/`) | Class | Hardware | Port |
|---|---|---|---|
| `hil_interface/drivers/vesc_interface.py` | `VESCInterface` | 4 reaction wheels on VESC motor controllers (USB) | `/dev/vesc_motor1` … `/dev/vesc_motor4` |
| `hil_interface/drivers/vn_interface.py` | `VNInterface` | VectorNav VN-100 IMU (USB) | `/dev/vn100` |
| `hil_interface/drivers/rs_interface.py` | `RSInterface` | 4 MKS servo lead-screw axes + WITMOTION IMU on one RS485 Modbus RTU bus | `/dev/rs485` |

## Layout

```
interface_package/
├── pyproject.toml              # pip install -e makes hil_interface importable
├── requirements.txt
├── proto/                      # gRPC service definitions (.proto)
├── src/hil_interface/
│   ├── drivers/                # one module per device, no app logic
│   ├── grpc_gen/               # generated *_pb2.py / *_pb2_grpc.py
│   └── hardware_interface_node.py   # main code, uses the drivers
└── tests/
```

The drivers never import the node, only the node imports the drivers.

Tested on Ubuntu 24.04 with Python 3.12.

## Requirements

### System packages

```bash
sudo apt install python3-venv python3-tk git
```

`python3-tk` is only needed for the test UIs (`--ui`).

### Python packages

| Package | Version | Used by | Install from |
|---|---|---|---|
| `minimalmodbus` | 2.1.1 | `rs_interface` | PyPI |
| `pyserial` | 3.5 | `rs_interface`, `vesc_interface` | PyPI |
| `crccheck` | 1.3.1 | `pyvesc` | PyPI |
| `pyvesc` | 1.0.5, GitHub commit `d2f2076` | `vesc_interface` | GitHub, **not PyPI**: the PyPI 1.0.5 has no `VESC` class |
| `vectornav` | 1.2.0 | `vn_interface` | VectorNav SDK download, **not on PyPI** |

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
   python -c "import minimalmodbus, serial, vectornav; from pyvesc import VESC; print('ok')"
   ```

## Device names (udev rules)

The code opens fixed names like `/dev/rs485` instead of `/dev/ttyUSB0`, because
the `ttyUSB`/`ttyACM` numbers change every boot. The names come from udev rules
in `/etc/udev/rules.d/`:

| Rule file | Makes | Matches on |
|---|---|---|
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
from hil_interface.drivers.rs_interface import RSInterface
from hil_interface.drivers.vesc_interface import VESCInterface
from hil_interface.drivers.vn_interface import VNInterface

vn = VNInterface()
vn.vn_init()                                 # VN-100 streams at 200 Hz
roll, pitch, yaw = vn.vn_read()              # deg

wheels = VESCInterface()
wheels.RW_motor_init()                       # open the 4 VESCs
wheels.current_control(0.1, 0, 0, 0)         # A, one per wheel
wheels.torque_control(0, 0, 0, 0)            # N*m, one per wheel
feedback = wheels.feedback()                 # rpm, watt, v_in per wheel

rs = RSInterface()                           # opens /dev/rs485
rs.servo_move_abs_axis(1, 0.1, speed=300)    # axis 1 to 0.1 m
positions = rs.servo_position_read()         # m per axis
rate, yaw = rs.yaw_imu_read()                # deg/s, deg

wheels.motor_close()                         # 0 A and close the ports
vn.vn_close()
```

## Tests

Run these from the `interface_package/` folder. Unit tests use simulated
hardware, nothing moves:

```bash
python -m unittest tests/test_vesc.py tests/test_vn100.py tests/test_modbus.py
```

Tests and UIs on the real hardware:

| Command | What it does |
|---|---|
| `python tests/test_vesc.py --hardware` | spins each reaction wheel, max 0.3 A |
| `python tests/test_vesc.py --ui` | UI to run each wheel (`--mock` for no hardware) |
| `python tests/test_vn100.py --hardware` | checks the VN-100 stream, keep it still |
| `python tests/test_vn100.py --stream` | prints the VN-100 angles live |
| `python tests/test_modbus.py` | prints the encoders and IMU yaw live |
| `python tests/test_modbus.py --ui` | UI to move each servo axis (`--mock` for no hardware) |
