# Operating the rig

How to run a session on the rig: power on, open the UI, balance the platform
with the masses (AMB), hold the attitude with the reaction wheels (RW), and
stop. For installing, see [installation.md](installation.md).

- [Before you start](#before-you-start)
- [Open the UI](#open-the-ui)
- [The window](#the-window)
- [A typical session](#a-typical-session)
- [Stopping](#stopping)
- [Moving the masses by hand](#moving-the-masses-by-hand)
- [When something goes wrong](#when-something-goes-wrong)
- [Logs and commands on the rig](#logs-and-commands-on-the-rig)

## Before you start

1. **Masses at their zero end.** The servo encoders count from where they are
   at power on, so power the rig with the 4 masses at the zero end of their
   rails.
2. **Power on** the rig computer, the VESCs and the servos. The 3 nodes start
   by themselves (systemd) once the rig computer has booted.
3. **Platform locked** on the air bearing until you are ready to float it.
4. **Laptop on the rig WiFi** (192.168.68.x).

## Open the UI

```bash
cd interface_package
.venv/bin/hil-ui --host 192.168.68.65
```

The top bar has a light per node: green connected, orange connecting, red no
answer. All 3 must be green before you start a mode. If the rig IP changed,
type it in the top bar and press **Connect** (or Enter).

## The window

| Area | What it shows | What you can do |
| --- | --- | --- |
| Top bar | rig IP, ports, a light per node | **Connect**, **STOP ALL** (also Esc) |
| Left, Mode | which modes are on | **Idle**, **RW**, **AMB** |
| Left, RW control | the RW goal status, PD gains | **Hover**, **Moveto**, **Manual**, **RW Stop**, **Set gains** |
| Left, Mass balancing | the AMB status | **Balance**, **Use current**, MPC / LQI, **XY pre-balanced**, **AMB Stop** |
| Center | attitude indicator, roll / pitch / yaw, graphs of the last 10 s | |
| Right, Wheels tab | rpm, torque, power, voltage per wheel | |
| Right, Masses tab | the 4 mass positions | **Go to**, **Move**, **Stop** per mass, **Home all** |

Colors mean one thing each: white measured, **magenta** goals and setpoints,
**green** a mode that is engaged, **cyan** what you type in, **amber**
caution, **red** a fault.

RW and AMB are independent: either one alone, or both together. **Idle**
switches both off. Switching a mode off sends its Stop.

## A typical session

### 1. Balance the platform (AMB)

AMB moves the 4 masses until the platform hangs level by itself, so the wheels
do not have to fight gravity.

1. Unlock the platform so it can tilt.
2. Press **AMB**.
3. Set the roll and pitch to hold. The default (0.41°, 0.30°) is the reading of
   the rig balanced by hand, the VN-100 is not mounted exactly level.
   **Use current** takes the roll and pitch of now.
4. Pick the controller: **MPC** (default) or **LQI**. Tick **XY pre-balanced**
   only if the masses already balance the platform in x and y.
5. Press **Balance**.

What happens:

- If a mass is under the start minimum (MPC 0.01 m, LQI 0.05 m), the 4 masses
  first move together to 0.20 m (**centering**, up to 4 minutes, the masses
  move about 1 mm/s).
- Then the controller takes one step every 2 s (MPC) or 3.25 s (LQI). The
  status shows the step, the 4 mass targets (dashed in the masses graph) and
  the estimate.
- **busy** next to a mass means it is still moving and kept its last target,
  this is normal. **tracking no** means a mass is more than 3 cm behind its
  target, the targets wait for it.

Balancing is slow: give it several minutes. Watch roll and pitch move to the
magenta setpoint on the attitude indicator.

### 2. Hold the attitude (RW)

1. Press **RW** (AMB can stay on).
2. **Hover** drives roll, pitch and yaw to 0. Yaw 0 is the heading the HWT101
   had at power on: far from it, the wheels work hard, and a wheel that
   reaches 7000 rpm stops RW (`wheel N at … rpm`). **Moveto** drives to the
   roll, pitch, yaw (deg) you type.
3. The status turns to **holding** once the error stays under 1° for 1 s.

The PD runs on all 4 wheels. If a wheel is broken, leave it out with `WHEELS`
in `nodes/rw_control.py`, for example `(1, 3, 4)`: the other 3 still reach
all 3 axes.

**With AMB on, use the same roll and pitch for both.** Hover holds (0, 0)
while the AMB default holds (0.41°, 0.30°): the two fight each other. Either
press **Use current** in AMB once the wheels hold, or use **Moveto** with the
AMB setpoint.

**Manual** sends the 4 wheel torques you type (Nm, ±0.05), no controller. Use
it to test a wheel.

### 3. Finish

Press **Idle** (both modes stop), wait for the wheels to coast down, then lock
the platform.

## Stopping

| Button | Stops |
| --- | --- |
| **STOP ALL** or Esc | AMB, the 4 masses and the wheels, at once, without asking |
| **Idle** | RW and AMB, each through its own Stop |
| **RW Stop** | the wheel torques go to 0 and the wheels **coast**, they are never braked (braking would push their momentum into the rig) |
| **AMB Stop** | the masses stop where they are |

Closing the window stops both modes too. If the laptop drops off the WiFi, the
nodes notice within about 2 s and stop by themselves. The wheels also go to
0 Nm by themselves if no torque command came for 0.2 s.

## Moving the masses by hand

In the **Masses** tab, per mass:

- **Go to**: to a position, m from the zero point (±0.5).
- **Move**: by a distance from where it is, m (negative moves back).
- **Stop**: stops that mass.
- **Home all**: sends all 4 to their home position, asks first.

A servo refuses a new target while it is still moving: the status bar says
`FAILED_PRECONDITION`, send it again once the mass stopped. Do not move masses
by hand while **Balance** runs.

## When something goes wrong

A fault stops the mode, and its reason shows in red in the mode's status.

The text in the table is the start of the message the UI shows.

**RW faults**

| Message | Meaning | What to do |
| --- | --- | --- |
| `no attitude …` / `no rwtele from the hardware node for 0.1 s` | the hardware node stopped publishing | check the hardware light and `journalctl -u hil-hardware` |
| `wheel N: VESC did not answer` | a wheel gives no rpm | check that VESC's USB cable and power |
| `wheel N at … rpm, limit +-7000` | a wheel is saturated, it cannot give more torque | the platform is out of balance: run AMB first |
| `tilt roll … pitch … deg, limit +-30` | the platform leans too far for the wheels | lock it, balance it with AMB, start again |
| `SetRWTorque: …` | the hardware node refused the torque | see `journalctl -u hil-hardware` |

**AMB faults**

| Message | Meaning | What to do |
| --- | --- | --- |
| `no attitude …` / `no masses from the hardware node for 0.5 s` | the hardware node stopped publishing | check the hardware light and the RS485 bus |
| `mass N: servo did not answer for 0.5 s` | a servo gives no position | check the servo power and the RS485 cable |
| `mass N at … m, off the rail 0-0.495 m` | a mass reads outside its rail | move it back in the Masses tab; if it reads wrong, the rig was powered with the masses away from zero |
| `tilt roll … pitch … deg, limit +-45` | the platform leans too far | lock it, start again |
| `centering: the masses did not reach 0.2 m in 240 s` | centering took too long | check the masses move (Masses tab) |
| `SetMassPosition N: …` | the hardware node refused a target | see `journalctl -u hil-hardware` |

**Other problems**

| Problem | Cause | What to do |
| --- | --- | --- |
| a light stays red | the node is not running, or wrong IP | `systemctl status` on the rig, check the IP in the top bar |
| Balance does not level the platform | the setpoint is not the level reading, or the masses were not at zero at power on | re-check the setpoint, restart with the masses at zero |
| `Could not exclusively lock port` when running a test | the hardware node holds `/dev/rs485` | stop the services first, see below |

## Logs and commands on the rig

```bash
ssh lunarteam@192.168.68.65
systemctl status hil-hardware hil-rw-control hil-amb-control    # running?
journalctl -u hil-amb-control -f                                 # AMB, one line per step
journalctl -u hil-hardware -u hil-rw-control -u hil-amb-control -f
sudo systemctl restart hil-hardware hil-rw-control hil-amb-control
sudo systemctl stop hil-amb-control hil-rw-control hil-hardware  # to run a node or a driver test by hand
```

Run a node by hand (services stopped), from `~/HIL_Interface/interface_package`
with the venv active:

```bash
PYTHONPATH=src python -m hil_interface.nodes.hardware
PYTHONPATH=src python -m hil_interface.nodes.rw_control
PYTHONPATH=src python -m hil_interface.nodes.amb_control
```

Start the services again afterwards with `sudo systemctl start hil-hardware
hil-rw-control hil-amb-control`.
