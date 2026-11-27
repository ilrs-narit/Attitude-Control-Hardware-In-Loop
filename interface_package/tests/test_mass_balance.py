import json
import math
import os
import unittest

import numpy as np
from scipy.integrate import solve_ivp

from hil_interface.control import mass_balance as mb

FIXTURE = os.path.join(os.path.dirname(__file__), "fixtures", "ctrl_mpc.json")
D0S = (0.02, 0.2, 0.45)


class TestModel(unittest.TestCase):
    def test_startup_offsets_are_zero_at_the_operating_point(self):
        m = mb.mpc_model([0.2] * 4)
        future = m["ad"] @ np.zeros(10) + m["bd"] @ np.zeros(4)
        np.testing.assert_array_equal(future, np.zeros(10))
        np.testing.assert_array_equal(m["d_op"], [0.2] * 4)

    def test_moving_mass_prediction_matches_first_order_actuators(self):
        m = mb.mpc_model([0.2] * 4)
        x = np.zeros(10)
        target = np.array([0.002, -0.002, -0.002, 0.002])
        future = m["ad"] @ x + m["bd"] @ target
        np.testing.assert_allclose(future[6:], (1 - np.exp(-0.5 / (-2 / np.log(0.2)))) * target, atol=1e-12)

    def test_linearization_at_default(self):
        a, e = mb.mpc_linearize([0.2] * 4, 0.0)
        self.assertAlmostEqual(e[2, 0], 0.4691696314, places=6)
        self.assertAlmostEqual(a[0, 2], 1.0)
        self.assertAlmostEqual(a[1, 3], 1.0)
        self.assertAlmostEqual(a[2, 0], 0.0, places=9)  # A_base + 4 * 0.2 * A_d ~ 0

    def test_10_state_shape(self):
        m = mb.mpc_model([0.2] * 4)
        self.assertEqual((m["ad"].shape, m["bd"].shape, m["gd"].shape), ((10, 10), (10, 4), (10, 2)))

    def test_continuous_geometry_matches_model_init_fixture(self):
        """Keep the original geometry fixture; its undiscretized Ad is not a valid discrete plant."""
        with open(FIXTURE) as f:
            fx = json.load(f)
        ad = np.array(fx["Ad_op"])
        r0z = mb.PRESET_POST_BALANCE["r0z"]
        sum_d = (ad[2, 0] - mb._A_BASE[2, 0] - r0z * mb._A_R0Z[2, 0]) / mb._A_D[0, 2, 0]
        c = abs(mb._A_D[0, 4, 0])
        d34 = (sum_d + ad[4, 0] / c) / 2  # d3 + d4
        d12 = (sum_d - ad[4, 0] / c) / 2
        t = ad[4, 1] / c / 2
        d_op = [d12 / 2 - t, d12 / 2 + t, d34 / 2, d34 / 2]
        a, e = mb.mpc_linearize(d_op, r0z)
        np.testing.assert_allclose(a, ad[:5, :5], atol=1e-8)
        np.testing.assert_allclose(e, ad[:5, 7:], atol=1e-8)
        self.assertEqual(mb.mpc_model(d_op, post_balance=True)["n"], fx["N_mpc"])

    def test_bad_weights(self):
        for w in ({"r": (50, 50, 50, 0)}, {"r": 50.0}, {"q": (1, 2, 3, 4)}, {"q": (-1,) + (5,) * 9},
                  {"q": (float("inf"),) * 10}, {"qd": 5.0}, {"du_max": float("nan")}, {"d_track_tol": 0.0},
                  {"q": (0,) * 10}):  # the last: no attitude weight, no stabilizing terminal cost
            with self.subTest(w=w), self.assertRaises(ValueError):
                mb.MassBalanceMPC([0.2] * 4, weights=w)
        mb.MassBalanceMPC([0.2] * 4, post_balance=True, weights={"r": 0.0})  # ignored there

    def test_defaults_use_reference_tuning_and_calibrated_travel_limits(self):
        m = mb.mpc_model([0.2] * 4)
        np.testing.assert_allclose(np.diag(m["q"]), [100, 100, 50, 50, 5, 5, 5, 5, 5, 5])
        np.testing.assert_allclose(m["r"], 50 * np.eye(4))
        self.assertEqual(m["n"], 30)
        self.assertEqual(m['period'], 0.5)
        self.assertEqual((m["du_max"], m["d_track_tol"]), (0.0005, 0.001))

    def test_each_q_and_r_entry_reaches_its_diagonal_slot(self):
        q, r = tuple(range(11, 21)), (51.0, 52.0, 53.0, 54.0)
        m = mb.mpc_model([0.2] * 4, weights={"q": q, "r": r, "du_max": 0.003, "d_track_tol": 0.004})
        np.testing.assert_array_equal(m["q"], np.diag(q))
        np.testing.assert_array_equal(m["r"], np.diag(r))
        self.assertEqual((m["du_max"], m["d_track_tol"]), (0.00075, 0.004))


class TestBatchAndQP(unittest.TestCase):
    def test_horizon_1(self):
        ad, bd, gd = np.eye(2), np.array([[1.0], [0.0]]), np.zeros((2, 1))
        x0 = np.array([1.0, 2.0])
        m = mb.batch_mats(ad, bd, gd, 1, x0, np.zeros(1), np.array([0.5]))
        np.testing.assert_array_equal(m["gamma"], bd)
        np.testing.assert_array_equal(m["x_free"], x0)
        self.assertEqual((m["d"][0, 0], m["d0"][0]), (1.0, 0.5))

    def test_difference_operator(self):
        m = mb.batch_mats(np.eye(1), np.eye(1), np.zeros((1, 1)), 3, np.zeros(1), np.zeros(1), np.zeros(1))
        np.testing.assert_array_equal(m["d"], [[1, 0, 0], [-1, 1, 0], [0, -1, 1]])

    @staticmethod
    def _scalar(q, r, x0, horizon, lo, hi):
        model = dict(ad=np.eye(1), bd=np.eye(1), gd=np.zeros((1, 0)), q=np.array([[q]]),
                     r=np.array([[r]]), pf=np.array([[q]]), n=horizon)
        return mb.solve_qp(model, np.array([x0]), np.zeros(0), np.zeros(1), np.array([lo]), np.array([hi]))

    def test_tracking_pushes_state_to_zero(self):
        u0, ok = self._scalar(100.0, 0.01, 1.0, 3, -10.0, 10.0)
        self.assertTrue(ok)
        self.assertLess(u0[0], -0.5)

    def test_box_bounds(self):
        u0, ok = self._scalar(100.0, 0.001, 10.0, 2, -1.0, 1.0)
        self.assertTrue(ok)
        self.assertTrue(-1.0 - 1e-6 <= u0[0] <= 1.0 + 1e-6)


def run(mpc, steps, rates_and_angles):
    """Closed loop where the masses reach each target; returns the targets of every step"""
    out = []
    d = mpc.d_cmd.copy()
    for _ in range(steps):
        d, _ = mpc.step(d, rates_and_angles)
        out.append(d)
    return np.array(out)


class TestLoop(unittest.TestCase):
    def test_closed_loop_converges_with_masses_moving_at_real_speed(self):
        cases = ((mb.MassBalanceMPC([0.2] * 4), mb.PLANT_T_MPC, 3.0, 0.0),
                 (mb.MassBalanceMPC([0.2] * 4, post_balance=True), mb.PLANT_T_MPC_PRESET, 0.1, -0.007),
                 (mb.MassBalanceLQI([0.2] * 4), mb.PLANT_T_LQI, 3.0, 0.0))
        for control, dt, angle, r0z in cases:
            with self.subTest(controller=type(control).__name__, r0z=r0z):
                d = np.full(4, 0.2)
                x = np.array([math.radians(angle), -math.radians(angle) / 2, 0, 0, 0])
                a, e = mb.mpc_linearize(d, r0z)
                if isinstance(control, mb.MassBalanceMPC) and not r0z:
                    # Independently integrate the new physical plant, retaining real rail speed.
                    a = np.zeros((5, 5))
                    a[:2, 2:4] = np.eye(2)
                    jxy = np.array([[2.990441, 0.00917974915], [0.00917974915, 2.990441]])
                    a[2:4, :2] = np.linalg.solve(jxy, 9.81 * 25.7 * -0.005 * np.eye(2))
                    e = np.zeros((5, 4))
                    e[2:4] = np.linalg.solve(jxy, 0.25 * mb.ALLOCATION[:2])
                tail = []
                for _ in range(max(120, round(240 / dt))):
                    targets, solved = control.step(d, x)
                    self.assertTrue(solved)
                    self.assertLessEqual(np.max(abs(targets - d)), mb.MASS_TRAVEL_SPEED * dt + 1e-7)
                    # Integrate the continuous plant independently of the discrete predictor.
                    start = d.copy()
                    x = solve_ivp(lambda t, y: a @ y + e @ (start + (targets - start) * t / dt),
                                  (0, dt), x, rtol=1e-9, atol=1e-12).y[:, -1]
                    d = targets
                    self.assertLess(np.max(abs(np.degrees(x[:2]))), 6)
                    tail.append(np.degrees(x[:2]))
                self.assertLess(np.max(abs(np.array(tail[-20:]))), 0.02)

    def test_waiting_for_masses_does_not_wind_up_integral(self):
        for control in (mb.MassBalanceMPC([0.2] * 4), mb.MassBalanceLQI([0.2] * 4)):
            control.step([0.2] * 4, [0.05, 0, 0, 0, 0])
            integral = control.e_int.copy()
            targets = control.d_cmd.copy()
            held, tracking = control.step(targets + 0.04, [0.05, 0, 0, 0, 0])
            self.assertFalse(tracking)
            np.testing.assert_array_equal(held, targets)
            np.testing.assert_array_equal(control.e_int, integral)

    def test_lqi_first_target_respects_start_position_and_speed(self):
        d0 = np.array([0.189, 0.191, 0.191, 0.190])
        control = mb.MassBalanceLQI(d0)
        targets, _ = control.step(d0, [0.01, 0, 0, 0, 0])
        self.assertLessEqual(np.max(abs(targets - d0)), 0.001 * mb.PLANT_T_LQI + 1e-9)

    def test_both_presets_solve(self):
        for post in (False, True):
            for d0 in D0S:
                with self.subTest(post_balance=post, d0=d0):
                    mpc = mb.MassBalanceMPC([d0] * 4, post_balance=post)
                    tilt = [math.radians(2), math.radians(-1), 0, 0, 0]
                    targets, solved = mpc.step([d0] * 4, tilt)
                    self.assertTrue(solved)
                    self.assertEqual((mpc.exitflag, mpc.cycle), (1, 1))
                    self.assertTrue(np.all(np.isfinite(targets)))

    def test_keep_z_rate_and_rail(self):
        for post in (False, True):
            for d0 in D0S:
                with self.subTest(post_balance=post, d0=d0):
                    mpc = mb.MassBalanceMPC([d0] * 4, post_balance=post)
                    tilt = [math.radians(5), math.radians(3), 0, 0, 0]
                    t = run(mpc, 6, tilt)
                    self.assertEqual(mpc.exitflag, 1)
                    np.testing.assert_allclose(t.sum(axis=1), 4 * d0, atol=1e-4)
                    steps = np.abs(np.diff(np.vstack([[d0] * 4, t]), axis=0))
                    self.assertTrue(np.all(steps <= mpc.model["du_max"] + 1e-6))
                    self.assertTrue(np.all(t >= mb.D_MIN - 1e-9) and np.all(t <= mb.D_MAX + 1e-9))

    def test_tracking_gate_holds_targets(self):
        mpc = mb.MassBalanceMPC([0.2] * 4)
        targets, solved = mpc.step([0.2] * 4, [0.05, 0, 0, 0, 0])
        far = targets + [0.0, 0.0, 0.0, mpc.model["d_track_tol"] + 0.01]
        held, solved = mpc.step(far, [0.05, 0, 0, 0, 0])
        np.testing.assert_array_equal(held, targets)
        self.assertFalse(solved)
        self.assertEqual((mpc.exitflag, mpc.cycle), (-99, 2))
        _, solved = mpc.step(targets, [0.05, 0, 0, 0, 0])  # back in the band
        self.assertTrue(solved)

    def test_d_start_is_saturated(self):
        mpc = mb.MassBalanceMPC([0.0, 0.2, 0.6, 0.2])
        np.testing.assert_allclose(mpc.d_cmd, [mb.D_MIN, 0.2, mb.D_MAX, 0.2])

    def test_diverged_estimate_is_thrown_away(self):
        mpc = mb.MassBalanceMPC([0.2] * 4)
        mpc.step([0.2] * 4, [0, 0, 0, 0, 0])
        before = mpc.x_est.copy()
        mpc.step(mpc.d_cmd, [math.radians(60), 0, 0, 0, 0])
        np.testing.assert_array_equal(mpc.x_est, before)

    def test_tilt_is_pushed_against(self):
        # roll acceleration from the masses is E_op[2] . d, pitch E_op[3] . d
        # The legacy neutral/stable preset needs an immediate opposing torque.
        # The new ZOH plant has a different natural restoring torque; convergence
        # of its full trajectory is checked above instead of assuming a first move.
        for post in (True,):
            for axis in (0, 1):
                for sign in (1, -1):
                    with self.subTest(post_balance=post, axis=axis, sign=sign):
                        mpc = mb.MassBalanceMPC([0.2] * 4, post_balance=post)
                        y = [0.0] * 5
                        y[axis] = sign * math.radians(3)
                        t, solved = mpc.step([0.2] * 4, y)
                        self.assertTrue(solved)
                        torque = mb._E_OP[2 + axis] @ (t - 0.2)
                        self.assertLess(sign * torque, 0)
                        self.assertGreater(abs(torque), 1e-5)


if __name__ == "__main__":
    unittest.main()
