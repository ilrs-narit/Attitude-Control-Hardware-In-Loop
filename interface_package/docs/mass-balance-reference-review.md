# Yaw with AMB only

The review below predates the 2026-11-10 normal MPC update to the local
`AutoMassBalancing/ModelInit_ZOH_10_MATLAB_numeric` reference. The normal MPC now
uses its 10-state ZOH plant, startup-relative coordinates and DARE terminal cost.
LQI now follows `hil_app/MainLQI4.m` on the same model; XY pre-balanced MPC
retains its previous model; see the current
[controller notes](../Readme.md#amb-control-node) for tuning and verification limits.

The user confirms roll/pitch are acceptable and that only AMB is enabled.
Yaw has no active attitude controller in this operating mode. The running
roll/pitch controller has been retained.

The reference is `ratchanonth60/mass-balance` at commit
`0e582645b5368954c3a613185e0049c42312278a`, matching GitHub master during review.

- [MPC loop](https://github.com/ratchanonth60/mass-balance/blob/0e582645b5368954c3a613185e0049c42312278a/crates/io/src/mpc_loop.rs):
  two attitude setpoints, roll and pitch. A gyro z measurement is also used
  in estimation; this does not add a commanded yaw angle.
- [Mass allocation](https://github.com/ratchanonth60/mass-balance/blob/0e582645b5368954c3a613185e0049c42312278a/crates/control/src/allocation.rs):
  gravity-based mass allocation has zero torque about the vertical axis in
  the level, small-angle model.
- The HIL AMB goal likewise has only roll/pitch. The RW MoveTo goal accepts
  roll, pitch and yaw.

A passive four-second hardware sample showed yaw changing from 104.634° to
107.864° (0.808°/s), with mean reported z rate 0.776°/s and all four wheel RPM
readings ending at zero. This is consistent with the user's AMB-only mode.
The confirmed hardware sources are VN-100 for roll/pitch and HWT101CT for yaw.

To hold yaw, use RW MoveTo with the same roll/pitch setpoints as AMB and the
desired yaw. A new powered RW test was not started during this review.

The broader source comparison also identified a missing XY-preset workflow
and differences between the current and reference controller equations.
Its six-case, eighteen-step MockBus comparison and an uninstalled draft are
archived at `/tmp/mass-balance-reference.GBytJN/`. Those draft controller/app
changes were set aside after the user confirmed roll/pitch were working.

No hardware motion, service restart or APK installation was performed during
this review. Physical yaw holding with RW remains unverified.
