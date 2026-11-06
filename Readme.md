# HardwareInLoop

Software for the hardware-in-the-loop rig. Each folder has its own `Readme.md`:

| Folder | What it is |
| --- | --- |
| [`interface_package`](interface_package/Readme.md) | Python package `hil_interface`: drivers for the reaction wheels, VN-100 IMU and RS485 servos, the gRPC nodes, the PyQt UI |
| [`hil_app`](hil_app/Readme.md) | operator app for desktop and Android (Tauri: Rust + TypeScript), talks to the nodes over TLS with a token |

The Python setup below is for `interface_package`; `hil_app` has its own build steps.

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
