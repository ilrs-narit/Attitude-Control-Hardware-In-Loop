"""Numerical contracts of AutoMassBalancing/ModelInit_ZOH_10_MATLAB_numeric."""

import unittest
from unittest import mock

import numpy as np
from scipy.integrate import solve_ivp

from hil_interface.control import mass_balance as mb


class TestZOHModel(unittest.TestCase):
    def test_encoder_snapshot_stays_fixed_and_commands_are_absolute(self):
        start = np.array([0.19, 0.21, 0.205, 0.195])
        control = mb.MassBalanceMPC(start)
        targets, solved = control.step(start, np.zeros(5))
        self.assertTrue(solved)
        np.testing.assert_allclose(targets, start, atol=1e-8)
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
        with mock.patch.object(mb.clarabel, "DefaultSolver", side_effect=RuntimeError("solver failed")):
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
        model = mb.mpc_model([0.2] * 4)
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
                model = mb.mpc_model(d_op)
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
                    acceleration = np.linalg.solve(jxy, 9.81 * moment[2] * state[:2] + mass_torque @ state[6:])
                    velocity = (command - state[6:]) / (-2 / np.log(0.2))
                    return np.r_[state[2:4], acceleration, state[:2] - reference, velocity]

                expected = solve_ivp(derivative, (0, 2), x, rtol=1e-11, atol=1e-13).y[:, -1]
                actual = model["ad"] @ x + model["bd"] @ command + model["gd"] @ reference
                np.testing.assert_allclose(actual, expected, atol=1e-10)


if __name__ == "__main__":
    unittest.main()
