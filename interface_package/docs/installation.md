# Installation

The rig software runs on two machines:

| Machine | Runs | Needs |
| --- | --- | --- |
| **Rig computer** (LattePanda "latte", `lunarteam@192.168.68.65`, Ubuntu 24.04) | the hardware node, the RW control node, the AMB control node, as systemd services | the USB devices, `requirements.txt`, the VectorNav SDK |
| **Laptop** (any Linux, macOS or Windows machine on the rig WiFi) | the UI window (`hil-ui`) | `requirements-ui.txt` only |

The nodes talk gRPC over the network on ports 50051 (hardware), 50052 (RW
control) and 50053 (AMB control). The 200 Hz control loops stay on the rig
computer, only the UI goes over WiFi.

- [Rig computer](#rig-computer)
- [Laptop (UI only)](#laptop-ui-only)
- [Updating the rig](#updating-the-rig)
- [Checking the install](#checking-the-install)

## Rig computer

Tested on Ubuntu 24.04 with Python 3.12. The paths below are the ones the
systemd units expect: the repo at `~/HIL_Interface`, the venv at
`~/HardwareInLoop/HIL_venv`, user `lunarteam`. If you use other paths, edit
`User=`, `WorkingDirectory=` and `ExecStart=` in `systemd/*.service`.

### 1. System packages

```bash
sudo apt install python3-venv python3-tk git
```

`python3-tk` is only for the driver test UIs (`--ui`).

### 2. Code and Python packages

The rig computer has no GitHub credentials, so the code comes from a laptop
over ssh:

```bash
# on the rig
git init ~/HIL_Interface

# on the laptop, in the repo
git push lunarteam@192.168.68.65:HIL_Interface Interface:refs/heads/laptop-sync

# on the rig
cd ~/HIL_Interface
git checkout -b Interface laptop-sync && git branch -d laptop-sync
python3 -m venv ~/HardwareInLoop/HIL_venv
source ~/HardwareInLoop/HIL_venv/bin/activate
pip install -r ~/HIL_Interface/interface_package/requirements.txt
```

Later updates go the same way, see [Updating the rig](#updating-the-rig).

| Package | Version | Used by | Install from |
| --- | --- | --- | --- |
| `pyserial` | 3.5 | `drivers.rs485`, `drivers.vesc` | PyPI |
| `crccheck` | 1.3.1 | `pyvesc` | PyPI |
| `pyvesc` | GitHub commit `d2f2076` | `drivers.vesc` | GitHub, **not PyPI**: the PyPI 1.0.5 has no `VESC` class |
| `vectornav` | 1.2.0 | `drivers.vn100` | VectorNav SDK download, **not on PyPI**, step 3 |
| `grpcio`, `grpcio-tools` | 1.84.0 | every node, regenerating `grpc_gen/` | PyPI |
| `numpy`, `numpy-quaternion` | 2.5.4, 2024.0.13 | `common`, `control`, `nodes` | PyPI |
| `clarabel`, `scipy` | 0.11.1, 1.18.1 | `control.mass_balance` (the AMB MPC) | PyPI |
| `control`, `proxsuite`, `pdaqp` | 0.10.2, 0.8.1, 0.7.1 | `control.reaction_wheel` | PyPI |

### 3. VectorNav SDK

Download VectorNav SDK 1.2.0 from VectorNav's website, unzip it (for example
to `~/vectornav-sdk-1-2-0`) and install its Python package into the venv:

```bash
pip install ~/vectornav-sdk-1-2-0/python
```

It builds a C++ extension, so it takes a while.

### 4. Device names (udev rules)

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

Find the serial number or USB path of a device with
`udevadm info -q property -n /dev/ttyUSB0`. The VESC rules match the USB port,
so **each VESC must stay in the same USB port**. Reload after editing:

```bash
sudo udevadm control --reload-rules && sudo udevadm trigger
ls -l /dev/rs485 /dev/vn100 /dev/vesc_motor*
```

### 5. FTDI latency timer

The VN-100 and the RS485 adapter are FTDI chips. By default Linux holds
received bytes up to 16 ms before passing them on, which slows every reply on
the bus. Set it to 1 ms on every FTDI adapter with this rule,
`/etc/udev/rules.d/99-ftdi-latency.rules`:

```
ACTION=="add", SUBSYSTEM=="usb-serial", DRIVER=="ftdi_sio", ATTR{latency_timer}="1"
```

```bash
sudo udevadm control --reload-rules
sudo udevadm trigger --action=add --subsystem-match=usb-serial
sudo udevadm settle
cat /sys/bus/usb-serial/devices/ttyUSB*/latency_timer   # all 1
```

### 6. Start the nodes at boot (systemd)

The 3 nodes run as systemd services: they start at boot and start again 3 s
after they stop. The units run the code from the repo with
`PYTHONPATH=src`, so no `pip install -e` is needed on the rig.

```bash
cd ~/HIL_Interface/interface_package
sudo cp systemd/hil-hardware.service systemd/hil-rw-control.service systemd/hil-amb-control.service /etc/systemd/system/
sudo systemctl daemon-reload
sudo systemctl enable --now hil-hardware hil-rw-control hil-amb-control
```

systemd stops the nodes with SIGINT, the Ctrl+C path that sets the wheels to
0 A and stops the masses.

The nodes bind to `127.0.0.1` by default. The service units also restrict
network traffic to loopback and the WiFi (the TLS ports below). For a laptop UI, keep this default and open an
authenticated, encrypted SSH tunnel from the laptop (leave it running):

```bash
ssh -N -o ExitOnForwardFailure=yes \
  -L 50051:127.0.0.1:50051 -L 50052:127.0.0.1:50052 -L 50053:127.0.0.1:50053 \
  lunarteam@192.168.68.65
# in another laptop terminal
hil-ui --host 127.0.0.1
```

#### TLS ports for the phone app

Each node also serves its gRPC on port + 10 (50061 hardware, 50062 RW, 50063
AMB) over TLS, and every call there needs a token. The units read the files
from `HIL_TLS_DIR` (`~/.config/hil-tls`) and let the 192.168.68.0/22 WiFi in.
Make the files once on the rig; it prints the token and the certificate
fingerprint to give the app (see `hil_app/Readme.md`):

```bash
cd ~/HIL_Interface/interface_package
tools/tls_setup.sh
```

Without the files a node runs without its TLS port and says so in its log.
Delete them and run the script again to change the token (the app then needs
the new token and **Forget rig**). The PyQt UI keeps using the SSH tunnel.

Do not expose the plain gRPC ports to the LAN: they have no authentication.
`HIL_BIND_ADDRESS` overrides the bind address for a deliberately isolated
deployment; it does not add authentication or encryption. The systemd network
rules require cgroup BPF support; the loopback bind remains the default even
without that support. Restart the three nodes together after upgrading the
mass keepalive protocol. Hardware and control nodes run on the same rig clock.

To run the hardware node without the RS485 bus (no masses, yaw from the
VN-100): `sudo systemctl edit hil-hardware`, add

```
[Service]
Environment=HW_ARGS=--no-rs485
```

then `sudo systemctl restart hil-hardware`.

## Laptop (UI only)

The UI needs none of the hardware or control libraries. From
`interface_package/`:

```bash
python3 -m venv .venv
.venv/bin/pip install -r requirements-ui.txt
.venv/bin/pip install -e .
.venv/bin/hil-ui --host 192.168.68.65
```

The laptop must be on the rig WiFi (192.168.68.x). Without the rig,
`.venv/bin/python tests/test_ui.py --mock` opens the same window on fake
hardware (this needs `requirements.txt` too).

## Updating the rig

### Continuous integration

The [Simulated rig tests workflow](../../.github/workflows/tests.yml) runs on
pushes and pull requests, and can be started from GitHub Actions with **Run
workflow**. Both jobs must pass before updating the rig:

- Python 3.12 installs the server requirements and runs the existing driver,
  controller, TLS/gRPC, recorder and UI tests with simulated hardware.
- The desktop job builds the TypeScript frontend, runs Rust Clippy and tests
  against `Cargo.lock`, and runs the browser UI tests with simulated Tauri IPC.
  It installs the [Tauri Linux build dependencies](https://v2.tauri.app/start/prerequisites/#linux)
  and protobuf compiler on Ubuntu 24.04; it does not build mobile targets.

After both jobs pass, pushes to `Interface` (or a manual run on `Interface`)
deploy the exact tested commit using a self-hosted runner on Latte with label
`hil-latte`. Pull requests and other branches never run the deployment job.
Tests run on GitHub-hosted runners; only deployment runs on Latte. The runner
makes outbound HTTPS connections, so a WiFi IP change needs no CI secret update
and no inbound port forwarding. Use the rig's current IP for manual SSH commands.

The deploy script requires a clean production checkout on `Interface` and a
fast-forward from its current commit. It refuses divergent history or local
edits. It also refuses changes to requirements, package metadata or service
units: install those manually with the steps below before retrying. Frontend,
test and documentation-only updates do not restart the server.

For server updates, read-only RPCs must show stopped RW/AMB controllers, fresh
hardware telemetry, wheels at rest and unchanged mass positions over one second.
The script then fast-forwards `~/HIL_Interface`, restarts the three services and
checks each service and fresh RPC telemetry on both loopback and authenticated
TLS ports 50061–50063 using the existing local certificate and token. A failure restores the previous
commit and restarts it, without discarding local edits. Deployments are serialized
and a new push does not cancel a deployment already running. Keep the rig idle
until deployment finishes; the preflight check does not lock out operator commands.

### One-time Latte runner setup

This requires the repository owner's GitHub access and sudo on Latte. See
[GitHub's runner setup](https://docs.github.com/en/actions/how-tos/manage-runners/self-hosted-runners/add-runners).

1. On GitHub, open **Settings → Actions → Runners → New self-hosted runner**;
   select **Linux / x64**. Run the displayed download/checksum/extract commands
   on Latte as `lunarteam`, in a dedicated directory such as `~/actions-runner`.
   Keep it outside `~/HIL_Interface`.
2. Run the displayed `./config.sh` command with its short-lived registration
   token, adding `--name latte --labels hil-latte --unattended`. Do not commit or
   paste that token into source code. No hardware TLS token is needed by CI.
3. From the runner directory, install and start its service:

   ```bash
   sudo ./svc.sh install lunarteam
   sudo ./svc.sh start
   ```

4. Use `sudo visudo -f /etc/sudoers.d/hil-deploy` to allow exactly the restart
   used by the deploy script (the command must remain on one line):

   ```sudoers
   lunarteam ALL=(root) NOPASSWD: /usr/bin/systemctl restart hil-hardware hil-rw-control hil-amb-control
   ```

5. Reconcile any Latte-only commits into `Interface` and ensure its checkout is
   clean. Do not force-reset the production branch. Confirm the runner shows
   **Idle** in GitHub, stop rig activity, then push a tested commit to `Interface`.

Only trusted repository writers should be able to change this deployment
workflow; a runner on Latte executes those writers' code as `lunarteam`. These
checks do not replace validation on powered hardware.

### Deploying a tested commit

Without a configured runner, push the tested commit from the laptop over SSH,
then fast-forward the rig's branch; this needs no GitHub credentials on the rig:

```bash
# on the laptop, in the repo
git push lunarteam@192.168.68.65:HIL_Interface Interface:refs/heads/laptop-sync

# on the rig
cd ~/HIL_Interface
git status                       # must be clean, see below if it is not
git merge --ff-only laptop-sync
git branch -d laptop-sync
sudo systemctl restart hil-hardware hil-rw-control hil-amb-control
```

If `git status` shows files changed by hand on the rig, check each one has no
difference to the new commit (`git diff laptop-sync -- <file>`), then drop the
local copy (`git checkout -- <file>`) before the merge. A file that does
differ is work that is not in the repo yet: commit it first.

If the update changed `systemd/*.service` or `requirements.txt`, also run
step 6 (copy the units, `daemon-reload`) or step 2 (`pip install -r`) again
before the restart.

## Checking the install

On the rig:

```bash
source ~/HardwareInLoop/HIL_venv/bin/activate
cd ~/HIL_Interface/interface_package
python -c "import serial, vectornav; from pyvesc import VESC; print('ok')"
systemctl status hil-hardware hil-rw-control hil-amb-control   # all active (running)
PYTHONPATH=src python tests/test_hardware.py --node            # pass / fail of the running node
```

On the laptop, the 3 lights in the top bar of `hil-ui` turn green.
