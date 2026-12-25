# Attitude Control Hardware-in-the-Loop

[![Simulated rig tests](https://github.com/ilrs-narit/Attitude-Control-Hardware-In-Loop/actions/workflows/tests.yml/badge.svg)](https://github.com/ilrs-narit/Attitude-Control-Hardware-In-Loop/actions/workflows/tests.yml)
![Python 3.12+](https://img.shields.io/badge/python-3.12%2B-blue)
![Platform: Ubuntu 24.04](https://img.shields.io/badge/platform-Ubuntu%2024.04-orange)
[![License: MIT](https://img.shields.io/badge/license-MIT-green)](LICENSE)

Software for a satellite attitude control testbed, developed by the International Lunar Research Station (ILRS) laboratory at the National Astronomical Research Institute of Thailand (NARIT).
The platform floats on an air bearing. Four sliding masses balance it automatically, and four reaction wheels in a pyramid configuration control its attitude.

<p align="center">
  <img src="Image/SideView.png" alt="Side view of the rig: the platform with the auto mass-balancing system on its air bearing stand, and the air pump" width="500">
</p>

[Features](#features) · [Architecture](#architecture) · [Hardware](#hardware) · [Demo videos](#demo-videos) · [Citation](#citation)

## Features

**Attitude control with the reaction wheels.** Hover holds zero attitude, and MoveTo drives to a chosen roll, pitch and yaw.

| Controller | Method | Runs at |
| --- | --- | --- |
| PD | Quaternion feedback, set by natural frequency and damping per axis | 50 Hz |
| LQR | Linearized model, separate weights per state and per wheel | 50 Hz |
| MPC | Online quadratic program with wheel torque limits (ProxQP) | 50 Hz |
| exMPC | Explicit MPC, solved in advance as a piecewise-affine law (PDAQP) | 50 Hz |
| SDRE | State-dependent Riccati equation | 10 Hz solve, 50 Hz output |
| NMPC | Nonlinear MPC with wheel speed and body rate limits (CasADi, IPOPT) | 10 Hz solve, 50 Hz output |

**Wheel failure tests.** Any wheel can be marked as failed. Any three of the four wheels still reach all three axes.

**Automatic mass balancing.** The sliding masses shift the center of mass towards the bearing's pivot, so the wheels do not have to work against gravity.

| Mode | Method |
| --- | --- |
| XY | MPC or LQI, with a Kalman filter |
| Z | Batch least-squares estimate of the center of mass |
| RLS | Recursive least-squares estimate of inertia and center of mass together |

**Satellite pass replay.** The operator app predicts the next THEOS-2 pass over the ground station and flies the pointing profile on the rig in real time.

## Architecture

Three nodes run on the rig computer and talk over gRPC, and a fourth one relays the app over Bluetooth. The control loops stay on that computer, and only the operator apps connect from outside.

<p align="center">
  <img src="Image/Software_diagram.png" alt="Software diagram: the hardware node on the LattePanda reads the sensors and drives the actuators at 200 Hz, the RW control and AMB control nodes exchange states and commands with it, and the HIL app sends goals and receives status and live telemetry over Wi-Fi or, through the Bluetooth node, over Bluetooth LE, with orbits from CelesTrak and attitude trajectories from MATLAB AOCS" width="100%">
</p>

The hardware node publishes attitude, mass positions and wheel telemetry at 200 Hz.
The nodes listen on ports 50051 (hardware), 50052 (RW control) and 50053 (AMB control).
The desktop window reaches them through an SSH tunnel. The app connects over TLS with a token, on the plain ports plus 10 (50061 to 50063).

Without WiFi, the app reaches the same TLS ports over Bluetooth LE through the Bluetooth node, with the same token and no pairing.
Bluetooth is much slower, so telemetry then comes at 2 Hz and goal status at 5 Hz: use WiFi to record data. Only one device can use Bluetooth at a time.

The diagram is drawn in TikZ, its source is [`Image/Software_diagram.tex`](Image/Software_diagram.tex).

## Hardware

<p align="center">
  <img src="Image/TopView.png" alt="Top view of the platform showing the four reaction wheel modules, the LattePanda Alpha, the VN-100 and HWT101CT IMUs, the batteries and the body axes" width="800">
</p>

| Part | Used for | Connection |
| --- | --- | --- |
| 4 reaction wheels on VESC motor controllers | Attitude control, up to ±0.05 Nm per wheel | USB |
| VectorNav VN-100 IMU | Roll, pitch and their rates | USB |
| WitMotion HWT101CT IMU | Yaw and yaw rate | RS485 |
| 4 MKS servo lead-screw axes | Balancing masses, 0 to 0.495 m of travel | RS485 |
| LattePanda, Ubuntu 24.04 | Rig computer, runs the three nodes | WiFi |

### Component diagram

The platform runs on two batteries: a 14 V battery for the computer, the servos and the yaw IMU, and a 16.8 V battery for the four wheel controllers.
Each wheel is a Sunnysky X2212 KV980 motor driven by a Flipsky Mini V6.7 PRO controller, with an MT6701 encoder for speed feedback.

<p align="center">
  <img src="Image/Component.png" alt="Component diagram of the platform: mass-balancing actuation on a 14 V bus and RS485, the LattePanda with the VN-100 IMU over USB, four reaction wheel drives on a 16.8 V bus, and the operator's computer or phone over WiFi" width="100%">
</p>

## Repository structure

| Folder | Contents |
| --- | --- |
| [`interface_package`](interface_package) | Python package `hil_interface`: drivers, controllers, gRPC nodes and the desktop window |
| [`hil_app`](hil_app) | Operator app for desktop and Android (Tauri: Rust and TypeScript) |
| [`AOCS_package`](AOCS_package) | MATLAB script for the THEOS-2 pass, with the exported orbit and attitude commands |

## Safety limits

| Limit | Value | What happens |
| --- | --- | --- |
| Wheel torque | ±0.05 Nm | The command is refused |
| Wheel speed | 7000 rpm | Wheel control stops and the wheels coast |
| Tilt during wheel control | 30° | Wheel control stops |
| Tilt during mass balancing | 45° | The masses stop |
| No new torque command | 0.2 s | Wheel torque goes to zero |
| No signal from the balancing node | 0.5 s | The masses stop |

The plain gRPC ports have no authentication. Do not expose them to a network.

## Team

| Name | Role | Affiliation |
| --- | --- | --- |
| Jirattanun Leeudomwong | GNC Research Intern | King Mongkut's University of Technology Thonburi (KMUTT) |
| Ratchanonth Plumanut | AI Research Engineer | National Astronomical Research Institute of Thailand (NARIT) |
| Kanatip Anuchit | GNC Research Engineer | National Astronomical Research Institute of Thailand (NARIT) |
| Wutthiphat Hantrakul | Mechatronics Research Engineer | National Astronomical Research Institute of Thailand (NARIT) |
| Shariff Manuthasna | System Research Engineer | National Astronomical Research Institute of Thailand (NARIT) |
| Thanayuth Panyalert | GNC Research Engineer | National Astronomical Research Institute of Thailand (NARIT) |
| Dr. Peerapong Torteeka | Project Manager | National Astronomical Research Institute of Thailand (NARIT) |

## Demo Videos

Click a thumbnail to watch the video on YouTube.

### Attitude tracking with the pyramid reaction wheels

The four reaction wheels, mounted in a pyramid configuration, steer the floating platform to follow a commanded attitude.

<p align="center">
  <a href="https://youtu.be/IXrE8qVf9-I">
    <img src="https://img.youtube.com/vi/IXrE8qVf9-I/hqdefault.jpg" alt="Demonstration of Pyramidal Configuration Reaction Wheel Attitude Tracking Control" width="600">
  </a>
</p>

### Attitude control with the pyramid reaction wheels

A short clip of the four reaction wheels controlling the attitude of the floating platform.

<p align="center">
  <a href="https://www.youtube.com/shorts/lUcjfUPJdMM">
    <img src="https://img.youtube.com/vi/lUcjfUPJdMM/hqdefault.jpg" alt="Demonstration of Pyramidal Configuration Reaction Wheel Attitude Control" width="600">
  </a>
</p>

## Citation

The paper describing this testbed is awaiting publication. Its citation will be added here once it is published.
Until then, please cite this repository:

```bibtex
@misc{narit_hil_attitude_2026,
  title        = {Attitude Control Hardware-in-the-Loop},
  author       = {{International Lunar Research Station Laboratory, NARIT}},
  year         = {2026},
  howpublished = {\url{https://github.com/ilrs-narit/Attitude-Control-Hardware-In-Loop}}
}
```

## License

The code is released under the [MIT License](LICENSE).
The VectorNav SDK, the NASA Earth textures and the Barlow fonts keep their own licenses.

## Acknowledgements

This research was supported by Thailand Science Research and Innovation (TSRI) through the Science and Technology Development Funding (Grant No. 965) and by the Hub of Talents in Spacecraft Scientific Payload (Grant No. N35E690062). The development and experimental testing were conducted at the Excellent Center in Deep-Space Exploration Engineering (EXIDE).

