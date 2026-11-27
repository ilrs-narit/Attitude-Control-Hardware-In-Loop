"""Numerical contracts of AutoMassBalancing/ModelInit_ZOH_10_MATLAB_numeric."""

import unittest
from unittest import mock

import numpy as np
import clarabel
import scipy.sparse as sp
from scipy.integrate import solve_ivp

from hil_interface.control import mass_balance as mb


class TestZOHModel(unittest.TestCase):
    def test_fast_loop_settles_with_rate_limited_nonlinear_plant_and_actuator_lag(self):
        # Independent rigid-body gravity and actuator integration, not the predictor matrices.
        j = np.array([[2.990441, 0.00917974915], [0.00917974915, 2.990441]])
        c = np.array([[-1, -1, 1, 1], [-1, 1, 1, -1], [0, 0, 0, 0]], float)
        c[:2] *= np.cos(np.pi / 3) * np.cos(np.pi / 4)
        c[2] = np.sin(np.pi / 3)
        b = np.array([[0.3, 0.3, -0.3, -0.3], [0.3, -0.3, -0.3, 0.3], [0, 0, 0, 0]])
        for start, travel, lag in (([0.2]*4, 0.002, 0.1),
                                   ([0.2]*4, 0.002, -2 / np.log(0.2)),
                                   ([0.19, 0.21, 0.205, 0.195], 0.01, 0.1)):
            with self.subTest(start=start, lag=lag):
                control = mb.MassBalanceMPC(start, weights={'du_max': travel})
                state = np.r_[np.radians([3, -1.5]), [0, 0], start]
                angles = []
                for _ in range(180):
                    target, solved = control.step(state[4:], np.r_[state[:4], 0])
                    self.assertNotEqual(control.exitflag, -1)
                    self.assertTrue(np.all((target >= 0.001) & (target <= 0.495)))
                    self.assertAlmostEqual(float(target.sum()), sum(start), places=6)

                    def derivative(t, s):
                        phi, theta = s[:2]
                        gravity = 9.81 * np.array([np.sin(theta), -np.cos(theta)*np.sin(phi),
                                                   -np.cos(theta)*np.cos(phi)])
                        moment = 25.7*np.array([0, 0, -0.005]) + 0.25*(b + c*(s[4:] - 0.2)).sum(axis=1)
                        acceleration = np.linalg.solve(j, np.cross(moment, gravity)[:2])
                        velocity = np.clip((target - s[4:]) / lag, -travel / 2, travel / 2)
                        return np.r_[s[2:4], acceleration, velocity]

                    state = solve_ivp(derivative, (0, 0.5), state, rtol=1e-7, atol=1e-10).y[:, -1]
                    angles.append(np.degrees(state[:2]))
                self.assertLess(np.max(abs(np.array(angles))), 4)
                self.assertLess(np.max(abs(np.array(angles[-20:]))), 0.1)

    def test_lqi_settles_at_rig_travel_limits_with_the_nonlinear_plant(self):
        # MainLQI4's R_MPC 50 limit-cycles here (12-46 deg); LQI_WEIGHTS R_LQI 5000 settles
        j = np.array([[2.990441, 0.00917974915], [0.00917974915, 2.990441]])
        c = np.array([[-1, -1, 1, 1], [-1, 1, 1, -1], [0, 0, 0, 0]], float)
        c[:2] *= np.cos(np.pi / 3) * np.cos(np.pi / 4)
        c[2] = np.sin(np.pi / 3)
        b = np.array([[0.3, 0.3, -0.3, -0.3], [0.3, -0.3, -0.3, 0.3], [0, 0, 0, 0]])
        start = [0.19, 0.21, 0.205, 0.195]
        for speed, travel, tol in ((0.001, 0.002, 0.001), (0.005, 0.010, 0.002)):  # calibrated, measured
            with self.subTest(speed=speed, travel=travel):
                control = mb.MassBalanceLQI(start, {'du_max': travel, 'd_track_tol': tol})
                state = np.r_[np.radians([3, -1.5]), [0, 0], start]
                angles = []
                for _ in range(150):
                    target, _ = control.step(state[4:], np.r_[state[:4], 0])
                    self.assertAlmostEqual(float(target.sum()), sum(start), places=6)

                    def derivative(t, s):
                        phi, theta = s[:2]
                        gravity = 9.81 * np.array([np.sin(theta), -np.cos(theta)*np.sin(phi),
                                                   -np.cos(theta)*np.cos(phi)])
                        moment = 25.7*np.array([0, 0, -0.005]) + 0.25*(b + c*(s[4:] - 0.2)).sum(axis=1)
                        acceleration = np.linalg.solve(j, np.cross(moment, gravity)[:2])
                        velocity = np.clip((target - s[4:]) / 0.1, -speed, speed)
                        return np.r_[s[2:4], acceleration, velocity]

                    state = solve_ivp(derivative, (0, mb.PLANT_T_LQI), state, rtol=1e-6, atol=1e-9).y[:, -1]
                    angles.append(np.degrees(state[:2]))
                self.assertLess(np.max(abs(np.array(angles))), 6)
                self.assertLess(np.max(abs(np.array(angles[-20:]))), 0.1)

    def test_proxsuite_matches_independent_clarabel_and_reuses_solver(self):
        control = mb.MassBalanceMPC([0.2] * 4, weights={'du_max': 0.01})
        rng = np.random.default_rng(761)
        previous = None
        for _ in range(12):
            _, solved = control.step(control.d_cmd.copy(), rng.normal(0, [0.03, 0.03, 0.005, 0.005, 0]))
            self.assertTrue(solved)
            qp = control.model['_qp']
            if previous is not None:
                self.assertIs(qp, previous)
            previous = qp
            mdl = qp.model
            n = len(qp.results.x)
            a = np.vstack([mdl.A, mdl.C, -mdl.C, np.eye(n), -np.eye(n)])
            b = np.r_[mdl.b, mdl.u, -mdl.l, mdl.u_box, -mdl.l_box]
            settings = clarabel.DefaultSettings()
            settings.verbose = False
            settings.tol_gap_abs = settings.tol_gap_rel = settings.tol_feas = 1e-10
            reference = clarabel.DefaultSolver(sp.triu(sp.csc_matrix(mdl.H)).tocsc(), mdl.g,
                                               sp.csc_matrix(a), b,
                                               [clarabel.ZeroConeT(len(mdl.b)),
                                                clarabel.NonnegativeConeT(len(b) - len(mdl.b))], settings).solve()
            self.assertIn(reference.status, (clarabel.SolverStatus.Solved, clarabel.SolverStatus.AlmostSolved))
            np.testing.assert_allclose(qp.results.x[:4], np.asarray(reference.x)[:4], atol=5e-6, rtol=0)

    def test_failed_or_nonfinite_proxsuite_results_hold_last_targets(self):
        for status, value in ((object(), 0.0), (mb.proxsuite.proxqp.QPSolverOutput.PROXQP_SOLVED, float('nan'))):
            with self.subTest(value=value):
                control = mb.MassBalanceMPC([0.2] * 4)
                fake = mock.Mock()
                fake.results.info.status = status
                fake.results.x = np.full(4 * control.model['n'], value)
                with mock.patch.object(mb.proxsuite.proxqp.dense, 'QP', return_value=fake):
                    targets, solved = control.step(control.d_cmd, [0.01, 0, 0, 0, 0])
                self.assertFalse(solved)
                np.testing.assert_array_equal(targets, [0.2] * 4)
                np.testing.assert_array_equal(control.e_int, [0, 0])
                self.assertNotIn('_qp', control.model)

    def test_keep_z_targets_do_not_amplify_encoder_sum_error(self):
        control = mb.MassBalanceMPC([0.2] * 4)
        d = np.full(4, 0.2)
        for _ in range(30):
            targets, solved = control.step(d + 5e-6, [0.01, -0.005, 0, 0, 0])
            self.assertTrue(solved)
            self.assertAlmostEqual(float(targets.sum()), 0.8, places=7)
            d = targets

    def test_resampling_preserves_physical_actuator_lag(self):
        original = mb.zoh_model([0.2] * 4, period=2.0)
        faster = mb.zoh_model([0.2] * 4, period=0.5)
        np.testing.assert_allclose(np.linalg.matrix_power(faster['ad'], 4), original['ad'], atol=1e-10)
        self.assertAlmostEqual(faster['du_max'] / faster['period'], original['du_max'] / original['period'])

    def test_rate_limited_commands_do_not_accumulate_integral(self):
        control = mb.MassBalanceMPC([0.2] * 4, weights={'du_max': 1e-5})
        d = np.full(4, 0.2)
        for _ in range(8):
            d, solved = control.step(d, [0.03, -0.02, 0, 0, 0])
            self.assertTrue(solved)
        self.assertLess(np.linalg.norm(control.e_int), 1e-8)

    def test_saturated_integral_can_unwind(self):
        control = mb.MassBalanceMPC([0.2] * 4, weights={'du_max': 1e-5})
        control.e_int[:] = [1, 1]
        _, solved = control.step(control.d_cmd, [-0.03, -0.02, 0, 0, 0])
        self.assertTrue(solved)
        self.assertTrue(np.all(control.e_int < 1))

    def test_unbalanced_operating_point_has_gravity_bias_and_filter_uses_it(self):
        start = np.array([0.19, 0.21, 0.205, 0.195])
        control = mb.MassBalanceMPC(start)
        self.assertGreater(np.linalg.norm(control.model['bias'][:4]), 1e-5)
        control.d_cmd += [0.001, -0.001, -0.001, 0.001]
        control.p_kf[:] = 0
        expected = control.model['bd'][:4] @ (control.d_cmd - start) + control.model['bias'][:4]
        with mock.patch.object(mb, 'KF_Q', np.zeros((5, 5))):
            control._filter(np.zeros(5), start)
        np.testing.assert_allclose(control.x_est, expected, atol=1e-12)

    def test_encoder_snapshot_stays_fixed_and_commands_are_absolute(self):
        start = np.array([0.19, 0.21, 0.205, 0.195])
        control = mb.MassBalanceMPC(start)
        targets, solved = control.step(start, np.zeros(5))
        self.assertTrue(solved)
        self.assertLessEqual(max(abs(targets - start)), control.model['du_max'] + 1e-8)
        self.assertGreater(max(abs(targets - start)), 1e-5)  # non-equilibrium gravity needs correction
        measured = start + [0.0003, -0.0003, 0.0002, -0.0002]
        for _ in range(3):
            targets, solved = control.step(measured, [0.01, -0.01, 0.001, -0.001, 0])
            self.assertTrue(solved)
            np.testing.assert_array_equal(control.model["d_op"], start)
            self.assertTrue(np.all((targets >= mb.D_MIN) & (targets <= mb.D_MAX)))
            self.assertLessEqual(max(abs(targets - measured)), 0.002 + 1e-7)
            measured = targets

    def test_solver_failure_holds_absolute_targets_and_integral(self):
        control = mb.MassBalanceMPC([0.19, 0.21, 0.205, 0.195])
        before = control.d_cmd.copy()
        integral = control.e_int.copy()
        with mock.patch.object(mb.proxsuite.proxqp.dense, "QP", side_effect=RuntimeError("solver failed")):
            targets, solved = control.step(before, [0.01, 0, 0, 0, 0])
        self.assertFalse(solved)
        self.assertEqual(control.exitflag, -1)
        np.testing.assert_allclose(targets, before, atol=1e-15)
        np.testing.assert_array_equal(control.e_int, integral)

    def test_nonfinite_or_wrong_size_operating_point_is_refused(self):
        for start in ([0.2] * 3, [0.2, 0.2, float("nan"), 0.2]):
            with self.subTest(start=start), self.assertRaises(ValueError):
                mb.zoh_model(start)

    def test_actuator_pole_and_reference_integral(self):
        model = mb.zoh_model([0.2] * 4, period=2.0)
        self.assertEqual(model["ad"].shape, (10, 10))
        np.testing.assert_allclose(model["ad"][6:, 6:], 0.2 * np.eye(4), atol=1e-12)
        np.testing.assert_allclose(model["bd"][6:], 0.8 * np.eye(4), atol=1e-12)
        np.testing.assert_allclose(model["gd"][4:6], -2 * np.eye(2), atol=1e-12)

    def test_terminal_cost_solves_riccati_equation(self):
        model = mb.mpc_model([0.2] * 4)
        a, b, q, r, p = (model[key] for key in ("ad", "bd", "q", "r", "pf"))
        gain = np.linalg.solve(r + b.T @ p @ b, b.T @ p @ a)
        residual = a.T @ p @ a - p - a.T @ p @ b @ gain + q
        self.assertLess(np.linalg.norm(residual) / np.linalg.norm(p), 1e-8)
        self.assertLess(max(abs(np.linalg.eigvals(a - b @ gain))), 1)

    def test_zoh_matches_independent_continuous_integration(self):
        for d_op in ([0.02] * 4, [0.2] * 4, [0.19, 0.21, 0.205, 0.195]):
            with self.subTest(d_op=d_op):
                model = mb.zoh_model(d_op, period=2.0)
                x = np.array([0.01, -0.02, 0.003, -0.004, 0.02, -0.01, 0.001, -0.002, 0.003, -0.004])
                command = np.array([0.002, -0.001, -0.002, 0.001])
                reference = np.array([0.005, -0.006])
                # Constants and equations from the MATLAB example, independent of model internals.
                jxy = np.array([[2.990441, 0.00917974915], [0.00917974915, 2.990441]])
                c = np.array([[-1, -1, 1, 1], [-1, 1, 1, -1], [0, 0, 0, 0]], float)
                c[:2] *= np.cos(np.pi / 3) * np.cos(np.pi / 4)
                c[2] = np.sin(np.pi / 3)
                b = np.array([[0.3, 0.3, -0.3, -0.3], [0.3, -0.3, -0.3, 0.3], [0, 0, 0, 0]])
                moment = 25.7 * np.array([0, 0, -0.005]) + 0.25 * (b + c * (np.array(d_op) - 0.2)).sum(axis=1)
                mass_torque = 0.25 * np.cross(c.T, [0, 0, -9.81]).T[:2]

                def derivative(t, state):
                    acceleration = np.linalg.solve(jxy, 9.81 * moment[2] * state[:2] + mass_torque @ state[6:]
                                                   + np.cross(moment, [0, 0, -9.81])[:2])
                    velocity = (command - state[6:]) / (-2 / np.log(0.2))
                    return np.r_[state[2:4], acceleration, state[:2] - reference, velocity]

                expected = solve_ivp(derivative, (0, 2), x, rtol=1e-11, atol=1e-13).y[:, -1]
                actual = model["ad"] @ x + model["bd"] @ command + model["gd"] @ reference + model['bias']
                np.testing.assert_allclose(actual, expected, atol=1e-10)


if __name__ == "__main__":
    unittest.main()
