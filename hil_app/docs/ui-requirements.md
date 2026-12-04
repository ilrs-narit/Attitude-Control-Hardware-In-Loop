# Operator UI implementation

The desktop Tauri app follows `../UI_Requirement.md`. Numeric tuning uses Apply;
state selectors send immediately. All reported states, failures and COM come
from backend feedback, including when another client changes the rig. An
unconfirmed state or failure selection is marked as a mismatch. A lost status
stream is shown as unavailable rather than assumed to be Stop.

| Requirement | Implementation | Evidence |
| --- | --- | --- |
| 1.1, 2.1 RW Stop / Hover / Move | Single-choice selector, SubscribeStatus, requested/confirmed state | Browser IPC flow and real gRPC on fake hardware |
| 1.2 PD | Six sliders with numeric values, Apply, read-back from GetSettings | Browser rejects non-positive values; existing PD RPC checks |
| 1.3 LQR | Q6 and independent R4 | RPC round trip and existing attitude tests |
| 1.4 MPC | Q6/R4; existing constrained online QP, horizon 10 at 200 Hz | Selected-controller RPC and torque bounds |
| 1.5 exMPC | Q6/R4; exact precomputed affine laws for the one-step box QP | 100 seeded comparisons against the online QP, including saturation |
| 1.6 Wheel Fail | Four checkboxes, Apply, confirmed flags; failed wheel gets zero in every controller and Manual | Real RPC on fake hardware; a running goal goes on through a Wheel Fail change |
| 1.7 Setpoint | Roll / pitch / yaw in degrees, converted to radians | Browser IPC flow and Rust goal conversion |
| 2.2 Torque | Three-axis graph and one numeric indicator per axis, mNm | Existing plots plus browser rendering |
| 3.1, 3.2, 4.1 AMB | xy / z selector and Start / Stop, confirmed state and mode | Real AMB status and mode RPC; browser flow |
| 3.3, 3.4 Weights / constraints | Q10/R4, du_max and du_to (d_track_tol), mm converted to m | Browser mapping, Rust validation and model tests |
| 4.2 COM | xyz metres; nominal geometry in xy, identified batch LS in z | Independent geometry and rigid-body trajectory tests |
| 5.1, 5.2 Home / Stop | Home all, per-motor Stop, mass Stop all and global STOP ALL | Existing home/stop RPC checks and browser command checks |
| 5.3, 5.4 Manual moves | Independent relative/absolute speed, acceleration and mm position per motor | Browser range/freshness checks, Rust validation, existing hardware command tests |
| 6.1, 6.2 Angles / mass positions | Three-angle graph in degrees; four mass positions in mm | Browser layout and existing telemetry contracts |
| 6.3 Voltage | Mean of four finite voltages and 12.0–16.8 V battery meter; missing input stays unavailable | Browser known-value example |
| 6.4 Power | Four motor power traces in W and total power indicator | Browser rendering and known-value example |

## Decisions where the document leaves questions open

- Plot axes are time on x, torque/angle/power on y.
- PD sliders expose the requested −15…15 range, but Apply preserves the backend's
  strictly positive natural frequency and damping validation. Negative damping
  is not enabled by a UI change.
- The document says 500 mm; the rig's calibrated rail limit remains **495 mm**.
  UI, Rust and hardware all block unsafe endpoints. Relative targets are checked
  against fresh measured positions again by the hardware bus owner.
- Speed and acceleration use the existing driver's native units, ranges 0–3000
  and 0–255. Zero retains the hardware API's existing default semantics.
- Manual moves stop AMB first. The page renews a Rust heartbeat; Rust renews the
  hardware lease. Missing heartbeat, stale position data, app backgrounding or
  disconnection stops the move. A late accepted move after Stop is stopped again.
- Wheel Fail changes do not stop the running controller, pass or MATLAB
  flight; failed wheels get 0 Nm from the next step in every controller. PD,
  LQR and applied MPC/exMPC are rebuilt for the working wheels; SDRE and NMPC
  keep their 4-wheel model. Fewer than three working pyramid wheels cannot hold
  all three axes: control still runs, but LQR/MPC/exMPC keep their old model.
- MPC constraints allow min = max = 0 Nm on a wheel, holding it at 0 Nm.
- Z mode uses 60 s batches of the gravity-torque least-squares model from
  `AutoMassBalancing/LeastSquare.m`. It integrates the rigid-body equation,
  including gyroscopic torque, rather than pairing a rate derivative with the
  reference's time-integrated regressor. It waits for a full-rank estimate before
  moving, then applies the reference's 0.04 correction gain with calibrated
  travel, tracking and rail limits. An unobservable batch never commands a move.
  Nominal geometry is explicitly distinguished from an identified COM.

## Checks

`npm run check` checks TypeScript, Clippy and Rust tests. With `npm run tauri dev`
running, `npm run test:ui` runs Chrome with a simulated Tauri IPC boundary; it
cannot send commands to the physical rig. Set `CHROME_BIN` if Chrome is not at
`/opt/google/chrome/chrome`; `HIL_UI_URL` selects another dev server.

Backend contracts run with `python -m unittest tests/test_operator_requirements.py`
from `interface_package`, with `PYTHONPATH=src`. They start real gRPC servers on
fake drivers. Powered validation of the new controllers and z estimator is a
separate hardware exercise and has not been performed.
