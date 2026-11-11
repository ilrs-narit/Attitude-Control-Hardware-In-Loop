# MPC response trial — 2026-11-10

The pre-trial checkpoint is [42d64ed](https://github.com/Tien-Jirattanun/Attitude-Control-Hardware-In-Loop/commit/42d64ed)
on `Interface`. It includes the operator UI, Acc control and separate saved
MPC/LQI weights. Claude owns integration, the next commit and deployment.
The trial below has not been deployed or used to command real motion by Codex.

## Changes

- Normal MPC replans every 0.5 s, with 30 prediction steps (15 s).
  XY pre-balanced retains 2 s; LQI retains 3.25 s.
- SciPy performs ZOH discretization and DARE. Actuator lag stays at the reference's
  1.243 s instead of changing with the sample period. The model includes constant
  gravity torque at a non-equilibrium startup. Kalman prediction includes previous
  mass positions and commands.
- Existing `du_max` inputs and saved profiles remain metres per original 2 s.
  The normal MPC scales its command increment by `0.5 / 2`, preserving the
  configured travel rate. Reachability bounds apply to predicted mass travel,
  accounting for actuator lag. Rail limits remain 0.001–0.495 m.
- `keepZ` constrains the sum of commanded positions directly. Correcting encoder
  sum error through the lag model amplified small measurement errors at faster
  sample rates; a regression test reproduces that failure.
- Integral growth freezes at active travel/rail bounds while unwinding is allowed.
  The node passes actual elapsed time to the controller.
- ProxSuite 0.8.1 uses native two-sided/box bounds and reuses its QP within a goal.
  A warm start is requested only after a previous solve. Only SOLVED, finite,
  independently constraint-checked results are accepted; failure holds the last
  target, restores the integral and discards the cached solver.

## Verification

The frozen candidate passed 109 backend tests on Latte, including nonlinear
gravity/actuator integration, model/reference numerical checks, MPC/LQI RPCs,
UI clients, failure paths and a ProxSuite/Clarabel cross-check. Rust's 19 tests,
Clippy and the frontend build passed separately.
The browser checks passed against an isolated dev server on port 1421, including
saved-weight reload, storage failure, validation, manual-stop races and layout.

Latte benchmark: 24 seeded QPs, 120 variables, no hardware commands:

| Measurement | Median | Maximum |
| --- | ---: | ---: |
| Complete controller step | 21.40 ms | 79.13 ms |
| ProxSuite preparation/update + solve | 6.73 ms | 20.07 ms |
| Clarabel initialization + solve, same QP | 24.47 ms | 49.68 ms |

Maximum difference between the first commands was 0.000012 mm. These are bounded
offline samples, not a measurement of worst-case live callback/RPC latency.

Independent nonlinear simulation, initial tilt 3° / −1.5°, same travel-rate limits:

| Start / actuator lag | Checkpoint settles below 0.1° | Trial |
| --- | ---: | ---: |
| All masses 0.20 m, lag 0.1 s, 1 mm/s | 50 s | 49.5 s |
| Asymmetric masses, lag 0.1 s, 5 mm/s | 30 s | 18 s |
| All masses 0.20 m, lag 1.243 s, 1 mm/s | 68 s | 79.5 s |

The trial is not uniformly faster: the high-lag case settles more slowly.
These simulations do not establish the real rig's axis mapping, inertia, COM or
actuator dynamics. Physical calibration and controlled motion validation remain.

## Integration boundary

Claude subsequently changed `nodes/amb_control.py` and `tests/test_amb_control.py`
to retry refused servo commands and log goal settings. Those edits are preserved;
they were not part of the frozen 109-test result. Rerun the combined checks after
Claude finishes editing, before committing or deploying the combined implementation:

```bash
python -m unittest tests.test_zoh_model tests.test_mass_balance tests.test_amb_control tests.test_operator_requirements tests.test_ui
```

The staged source, exact hashes and benchmark script/results are in
`/tmp/hil-mpc-response-20261110` on the laptop; the frozen source is also staged
under that path on Latte. No production service was restarted for this trial.

## Configurable sampling follow-up

The user's follow-up to make Ts adjustable is implemented and tested in an
isolated worktree, so it does not overwrite concurrent node edits. Claude remains
the integration/commit/deploy owner. The incremental patch and verification notes
are at `/home/noobmaster/.cache/hil-sampling-20261110/sampling.patch` and
`/home/noobmaster/.cache/hil-sampling-20261110/HANDOFF.md`; source is under
`/tmp/hil-sampling-20261110/worktree`. This follow-up has not been applied here.
