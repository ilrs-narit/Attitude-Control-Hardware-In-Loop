# Operating the rig

How to run a session on the rig: power on, open the UI, balance the platform
with the masses (AMB), hold the attitude with the reaction wheels (RW), and
stop. For installing, see [installation.md](installation.md).

- [Before you start](#before-you-start)
- [Open the UI](#open-the-ui)
- [The window](#the-window)
- [A typical session](#a-typical-session)
- [Recording data](#recording-data)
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

First open the SSH tunnel described in [installation](installation.md#6-start-the-nodes-at-boot-systemd).
The nodes accept local connections by default; the tunnel carries the laptop's traffic.

```bash
cd interface_package
.venv/bin/hil-ui --host 127.0.0.1
```

The top bar has a light per node: green connected, orange connecting, red no
answer. All 3 must be green before you start a mode. If the rig IP changes,
restart the SSH tunnel with the new address; keep the UI host at `127.0.0.1`.

## The window

| Area | What it shows | What you can do |
| --- | --- | --- |
| Top bar | rig IP, ports, a light per node | **Connect**, **Record**, **STOP ALL** (also Esc) |
| Left, Mode | which modes are on | **Idle**, **RW**, **AMB** |
| Left, RW control | the RW goal status, PD gains, LQR weights | **Hover**, **Moveto**, PD / LQR, **Manual**, **RW Stop**, **Set gains**, **Set LQR weights** |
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

Normal MPC now follows the local MATLAB 10-state ZOH reference, using its example
tuning and the rig's existing speed limits. LQI is `hil_app/MainLQI4.m` on the
same model (R 5000 instead of its 50, which oscillated in simulation). **XY
pre-balanced** retains its previous model because its MATLAB initializer was not
supplied. The new MPC and LQI have passed numerical and simulated checks; they
have not been validated on the powered rig. See [controller details](../Readme.md#amb-control-node).

What happens:

- If a mass is under the start minimum (0.01 m), the 4 masses
  first move together to 0.20 m (**centering**, up to 4 minutes, the masses
  move about 1 mm/s).
- Then the controller takes one step every 0.5 s (normal MPC) or 2 s (XY
  pre-balanced, LQI). The
  status shows the step, the 4 mass targets (dashed in the masses graph) and
  the estimate.
- **busy** next to a mass means it is still moving and kept its last target.
  **tracking no** means a mass is more than 1 mm behind its target; the
  targets and error integral wait for it. Target travel is limited to about
  1 mm/s (0.5 mm per normal MPC update, 2 mm per XY pre-balanced or LQI
  update). `du_max` still specifies travel over the original
  2 s interval, so saved tuning keeps the same travel rate.

Balancing is slow: give it several minutes. Watch roll and pitch move to the
magenta setpoint on the attitude indicator.

### 2. Hold the attitude (RW)

1. Press **RW** (AMB can stay on).
2. **Hover** drives roll, pitch and yaw to 0. Yaw 0 is the heading the HWT101
   had at power on: far from it, the wheels work hard, and a wheel that
   reaches 7000 rpm stops RW (`wheel N at … rpm`). **Moveto** drives to the
   roll, pitch, yaw (deg) you type.
3. The status turns to **holding** once the error stays under 1° for 1 s.

**PD or LQR.** Pick the controller under the goal buttons before pressing
Hover or Moveto, it applies from the next goal. The status shows the one
running. Both use all 4 wheels and the same ±0.05 Nm limit and faults.

| Controller | Tune with | Default |
| --- | --- | --- |
| PD | **Set gains**: natural frequency ωn (rad/s) and damping ζ per axis | ωn 0.5, ζ 1 |
| LQR | **Set LQR weights**: Q on the attitude and rate error per axis, R on the wheel torque | Q att 100, Q rate 10, R 100 (about 0.3 rad/s, a bit slower than the PD) |

Larger Q makes the LQR correct faster, larger R makes it use less torque. New
gains or weights take effect on the next control step, also while a goal
runs.

**With AMB on, use the same roll and pitch for both.** Hover holds (0, 0)
while the AMB default holds (0.41°, 0.30°): the two fight each other. Either
press **Use current** in AMB once the wheels hold, or use **Moveto** with the
AMB setpoint.

**Manual** sends the 4 wheel torques you type (Nm, ±0.05), no controller. Use
it to test a wheel.

### 3. Finish

Press **Idle** (both modes stop), wait for the wheels to coast down, then lock
the platform.

## Recording data

Press **Record** in the top bar to start, press it again to stop. While it
records, the button shows the time and the number of rows. The file is saved
on the laptop in `~/hil_logs/`, named after the start time, for example
`~/hil_logs/2026-11-03_113838_<unique>.csv` (each recording gets its own file).

- **One row per attitude message, 200 Hz**, with the newest wheel, mass, RW
  and AMB data at that moment. A gap in `seq` is a message lost on the WiFi.
- **The first lines start with `#`**: the start time, the rig IP, and the PD
  gains and LQR weights last set from this UI (the node defaults if none).
- Units: angles in deg, rates in deg/s, torques in Nm, masses in m. `nan` or
  empty: no data yet, or no goal running.

| Columns | What |
| --- | --- |
| `t_rig_s`, `t_ui_s`, `seq` | when the rig read the sensors (rig clock, Unix s), when the laptop got it, message number |
| `roll_deg` … `yaw_deg`, `x_rate_dps` … `z_rate_dps`, `q_w` … `q_z` | attitude, body rates, quaternion |
| `rw_state`, `rw_controller`, `rw_holding` | RW goal: HOVER / MOVETO / MANUAL / STOP, PD / LQR, 1 when holding |
| `goal_roll_deg` … `goal_yaw_deg` | the RW goal attitude |
| `torque_x_Nm` … `torque_z_Nm` | body torque the RW node commands |
| `u1_Nm` … `u4_Nm` | wheel torque the RW node commands (u) |
| `rw1_rpm` … `rw4_rpm`, `rw1_torque_Nm` … `rw4_torque_Nm` | wheel speed, measured wheel torque (Km × current) |
| `mass1_m` … `mass4_m` | mass positions |
| `amb_state`, `amb_setpoint_roll_deg`, `amb_setpoint_pitch_deg`, `amb_target1_m` … `amb_target4_m` | AMB goal and its mass targets |

Read it skipping the `#` lines:

```python
import pandas as pd
df = pd.read_csv("~/hil_logs/2026-11-03_113838.csv", comment="#")
```

```matlab
T = readtable("2026-11-03_113838.csv", "CommentStyle", "#");
```

The wheel torque graph also shows `u` dashed, next to the measured torque.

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

- **Go to**: to a position, m from the zero point (0–0.495).
- **Move**: by a distance from where it is, m (negative moves back).
- **Stop**: stops that mass.
- **Home all**: sends all 4 to their home position, asks first.

Manual mass commands first stop AMB and wait for confirmation. A failed AMB
stop refuses a move or home; a manual Stop still attempts the hardware stop.
Relative moves read the current position on the bus and check the resulting
absolute target against 0–0.495 m. A servo can still refuse a new target while
moving: retry after it has stopped.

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
