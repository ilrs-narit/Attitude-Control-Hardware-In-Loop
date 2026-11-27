"""Solves the explicit MPC offline with pdaqp and saves its PWA, so the RW node
loads it at once instead of solving (the node never runs pdaqp itself).

Needs pdaqp and its Julia runtime, installed on the first import (minutes,
about 300 MB). Run on a PC, commit the file it writes in
src/hil_interface/control/exmpc_solutions/, deploy as usual.

    python tools/build_exmpc.py --q 95 110 95 10 10 10 --r 2 2 2 2 --horizon 3

The file only fits the weights, horizon, limits and wheels it was solved for:
the 50 Hz model with all four wheels unless --failed is given. The node uses
it when exMPC is applied with exactly these weights, otherwise it falls back
to N = 1.
"""
import argparse
import time

import numpy as np
import quaternion

from hil_interface.control.reaction_wheel import EXMPC_DIR, ReactionWheelControl
from hil_interface.nodes.rw_control import CONTROL_PERIOD


def check(control, q, r, horizon, u_max, u_min, samples, seed=1):
    """Largest difference to the online MPC of the same problem, on random states"""
    online = ReactionWheelControl(sf=control.sampling_frequency)
    online.use_wheels(tuple(k + 1 for k in np.flatnonzero(control._wheel_mask)))
    online.MPC_formulation(q, r, N=horizon, u_max=u_max, u_min=u_min)
    random = np.random.default_rng(seed)
    worst = 0.0
    for _ in range(samples):
        attitude = quaternion.from_rotation_vector(random.uniform(-0.6, 0.6, 3))
        rates = random.uniform(-0.2, 0.2, 3) * random.choice([0.01, 0.1, 1.0])
        if random.random() < 0.5:  # near the goal, where the law is not saturated
            attitude = quaternion.from_rotation_vector(random.uniform(-0.01, 0.01, 3))
        args = (attitude, rates, quaternion.one, np.zeros(3))
        worst = max(worst, np.max(np.abs(control.exMPC_controller(*args) - online.MPC_controller(*args))))
    return worst


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--q", type=float, nargs=6, required=True, help="Q diagonal: q_att x y z, q_rate x y z")
    parser.add_argument("--r", type=float, nargs=4, required=True, help="R diagonal, one per wheel")
    parser.add_argument("--horizon", type=int, default=3)
    parser.add_argument("--u-max", type=float, default=0.05, help="wheel torque limit [Nm], +-")
    parser.add_argument("--q-max", type=float, default=1.0, help="largest attitude error solved, quaternion vector part")
    parser.add_argument("--w-max", type=float, default=1.0, help="largest rate error solved [rad/s]")
    parser.add_argument("--failed", type=int, nargs="*", default=[], help="failed wheels 1-4, at most one")
    parser.add_argument("--out", default=str(EXMPC_DIR))
    parser.add_argument("--check", type=int, default=2000, help="random states compared with the online MPC")
    args = parser.parse_args()
    if args.horizon < 2:
        parser.error("N = 1 needs no file, the node solves it exactly at Apply")

    control = ReactionWheelControl(sf=round(1 / CONTROL_PERIOD))
    control.use_wheels(tuple(k for k in (1, 2, 3, 4) if k not in args.failed))
    q, r = np.diag(args.q), np.diag(args.r)
    state_max = [args.q_max] * 3 + [args.w_max] * 3
    started = time.monotonic()
    control.exMPC_formulation(q, r, state_max=state_max, N=args.horizon, u_max=args.u_max, u_min=-args.u_max,
                              solution_dir=args.out)
    regions = len(control._pwa["region_law"])
    print(f"{control.exmpc_file}: {regions} regions, {time.monotonic() - started:.0f} s")
    if args.check:
        worst = check(control, q, r, args.horizon, args.u_max, -args.u_max, args.check)
        print(f"largest difference to the online MPC over {args.check} states: {worst:.2e} Nm")


if __name__ == "__main__":
    main()
