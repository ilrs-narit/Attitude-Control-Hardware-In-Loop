# HardwareInLoop

Software for the hardware-in-the-loop rig. Each folder is its own Python package
with its own `pyproject.toml`, `requirements.txt` and `Readme.md`:

| Package | Import name | What it is |
|---|---|---|
| [`interface_package`](interface_package/Readme.md) | `hil_interface` | drivers for the reaction wheels, VN-100 IMU and RS485 servos, and the gRPC hardware node |

All packages share one virtual environment in the repo root:

```bash
cd HardwareInLoop
python3 -m venv HIL_venv
source HIL_venv/bin/activate
pip install -r interface_package/requirements.txt
pip install -e interface_package
```

Full install and operating guides: [installation](interface_package/docs/installation.md),
[usage](interface_package/docs/usage.md). See each package's Readme for its extra setup (for example the VectorNav SDK and
udev rules for `interface_package`).
