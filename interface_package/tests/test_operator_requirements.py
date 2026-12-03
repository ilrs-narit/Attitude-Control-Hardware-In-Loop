"""Operator spec contracts, with real RPC servers on fake hardware only."""
import math
import unittest

import grpc
import numpy as np
import quaternion
from scipy.integrate import solve_ivp

from tests.test_rw_control import RWNodeTestBase, HOVER
from tests.test_amb_control import AMBNodeTestBase
from hil_interface.control.reaction_wheel import EXMPC_DIR, ReactionWheelControl, exmpc_matches
from hil_interface.control import mass_balance as mb
from hil_interface.nodes import rw_control as rw_control_node
from hil_interface.grpc_gen import rw_control_pb2 as rw, amb_control_pb2 as amb


class TestPredictiveControl(unittest.TestCase):
    def test_explicit_affine_laws_match_online_qp_including_saturation(self):
        control = ReactionWheelControl(sf=200)
        q, r = np.diag([100, 110, 120, 10, 11, 12]), np.diag([100, 200, 300, 400])
        control.MPC_formulation(q, r, N=1)
        control.exMPC_formulation(q, r, N=1)
        random = np.random.default_rng(1234)
        for _ in range(100):
            current = quaternion.from_rotation_vector(random.uniform(-1, 1, 3))
            rates = random.uniform(-2, 2, 3)
            online = control.MPC_controller(current, rates, quaternion.one, np.zeros(3))
            explicit = control.exMPC_controller(current, rates, quaternion.one, np.zeros(3))
            np.testing.assert_allclose(explicit, online, atol=1e-7)
            self.assertLessEqual(max(abs(explicit)), 0.05 + 1e-10)

    def test_saved_n3_explicit_mpc_matches_online_qp_without_pdaqp(self):
        q, r = np.diag([95, 110, 95, 10, 10, 10]), np.diag([2, 2, 2, 2])
        explicit = ReactionWheelControl(sf=50)
        explicit.exMPC_formulation(q, r, N=3, solve=False)  # the committed file, never pdaqp
        self.assertTrue(explicit.exmpc_file.name.startswith("exmpc_N3_"))
        online = ReactionWheelControl(sf=50)
        online.MPC_formulation(q, r, N=3)
        random = np.random.default_rng(7)
        for _ in range(300):
            current = quaternion.from_rotation_vector(random.uniform(-0.6, 0.6, 3) * random.choice([0.01, 1]))
            rates = random.uniform(-0.2, 0.2, 3) * random.choice([0.01, 1])
            args = (current, rates, quaternion.one, np.zeros(3))
            np.testing.assert_allclose(explicit.exMPC_controller(*args), online.MPC_controller(*args), atol=1e-7)

    def test_saved_explicit_mpc_matches_across_machines_but_not_other_settings(self):
        # the Riccati solution differs in about the 12th digit between a Mac and Linux
        path = next(EXMPC_DIR.glob("exmpc_N3_*.npz"))
        with np.load(path) as saved:
            saved = {key: saved[key] for key in saved.files}
        H, F, u_min, u_max, mask = saved["H"], saved["F"], saved["u_min"], saved["u_max"], saved["wheel_mask"]
        noise = np.random.default_rng(3)
        for scale in (1e-12, 1e-11):
            nearby = [M * (1 + scale * noise.uniform(-1, 1, M.shape)) for M in (H, F)]
            self.assertTrue(exmpc_matches(saved, *nearby, u_min, u_max, 3, mask), scale)
        self.assertFalse(exmpc_matches(saved, H * 1.001, F, u_min, u_max, 3, mask), "other weights")
        self.assertFalse(exmpc_matches(saved, H, F, u_min * 0.5, u_max, 3, mask), "other limits")
        self.assertFalse(exmpc_matches(saved, H, F, u_min, u_max, 2, mask), "other horizon")
        self.assertFalse(exmpc_matches(saved, H, F, u_min, u_max, 3, np.array([1, 1, 1, 0.0])), "a failed wheel")

    def test_explicit_mpc_without_a_saved_solution_is_refused_not_solved(self):
        control = ReactionWheelControl(sf=50)
        with self.assertRaises(FileNotFoundError):
            control.exMPC_formulation(np.diag([1.0] * 6), np.diag([1.0] * 4), N=3, solve=False)
        control.use_wheels((1, 2, 3))  # another model: the all-wheel file must not match
        with self.assertRaises(FileNotFoundError):
            control.exMPC_formulation(np.diag([95, 110, 95, 10, 10, 10]), np.diag([2.0] * 4), N=3, solve=False)

    def test_nominal_com_uses_metres_and_all_four_masses(self):
        expected = 25.7 * np.array([0, 0, -0.005]) / 26.7
        np.testing.assert_allclose(mb.center_of_mass([0.2] * 4), expected, atol=1e-15)
        shifted = mb.center_of_mass([0.201] * 4) - expected
        np.testing.assert_allclose(shifted, [0, 0, 0.25 * 4 * math.sin(math.pi / 3) * 0.001 / 26.7], atol=1e-15)

    def test_z_waits_for_observability_without_moving_masses(self):
        control = mb.MassBalanceZ([0.2] * 4)
        for _ in range(242):
            target, _ = control.step([0.2] * 4, np.zeros(5), dt=0.25)
            np.testing.assert_array_equal(target, [0.2] * 4)
        self.assertIsNone(control.com_est)
        # level and still: gravity never changes direction, the z axis is not observable
        self.assertTrue(control.result.startswith("not observable, rank 2"), control.result)

    def test_z_batch_restarts_while_a_mass_moves(self):
        control = mb.MassBalanceZ([0.2] * 4)
        for _ in range(5):
            control.step([0.2] * 4, [0.1, -0.1, 0.01, 0.0, 0.0], dt=0.25)
        self.assertEqual((len(control.rows), control.batch_elapsed, control.note), (4, 1.0, ""))
        _, tracking = control.step([0.2, 0.2, 0.2, 0.205], [0.1, -0.1, 0.01, 0.0, 0.0], dt=0.25)
        self.assertFalse(tracking)
        self.assertEqual((len(control.rows), control.batch_elapsed, control.rank, control.tilt_span()), (0, 0.0, 0, ()))
        self.assertTrue(control.note.startswith("waiting for the masses"), control.note)

    @staticmethod
    def z_trajectory(com, seconds, period):
        """Independent rigid-body swing of a platform with its CoM at com (m)"""
        def derivative(t, x):
            roll, pitch = x[:2]
            gravity = 9.81 * np.array([math.sin(pitch), -math.sin(roll) * math.cos(pitch), -math.cos(roll) * math.cos(pitch)])
            acceleration = np.linalg.solve(mb.J, np.cross(26.7 * com, gravity) - np.cross(x[2:], mb.J @ x[2:]))
            return np.r_[x[2] + math.sin(roll) * math.tan(pitch) * x[3] + math.cos(roll) * math.tan(pitch) * x[4],
                         math.cos(roll) * x[3] - math.sin(roll) * x[4], acceleration]
        return solve_ivp(derivative, (0, seconds), [0.2, -0.15, 0.01, -0.01, 0.005],
                         t_eval=np.linspace(0, seconds, round(seconds / period) + 1), rtol=1e-10, atol=1e-12).y.T

    def test_z_settings_set_the_batch_the_sample_period_and_kr(self):
        com = np.array([-0.0001, 0.0002, -0.003])
        kr = np.array([0.04, 0.04, 0.08])
        control = mb.MassBalanceZ([0.2] * 4, {"kr": tuple(kr), "batch_s": 30.0, "period_s": 0.1, "du_max": 1.0})
        self.assertEqual((control.batch_s, control.period), (30.0, 0.1))
        for sample in self.z_trajectory(com, 30, 0.1):
            targets, _ = control.step([0.2] * 4, sample, dt=0.1)
        np.testing.assert_allclose(control.com_est, com, atol=1e-5)
        expected = np.linalg.pinv(mb.rail_directions().T) @ (-kr * control.com_est) * 26.7 / 0.25
        np.testing.assert_allclose(targets - 0.2, expected, atol=1e-12)

    def test_z_settings_out_of_range_are_refused(self):
        for settings in ({"kr": (0.0, 0.04, 0.04)}, {"kr": (0.04, 0.04)}, {"kr": (1.5, 0.04, 0.04)},
                         {"period_s": 0.05}, {"period_s": 2.0}, {"batch_s": 2.0}, {"du_max": 0.0},
                         {"d_track_tol": float("nan")}, {"q": (1,) * 10}):
            with self.subTest(settings=settings), self.assertRaises(ValueError):
                mb.MassBalanceZ([0.2] * 4, settings)

    def test_z_identifies_com_from_independent_rigid_body_trajectory(self):
        com = np.array([-0.0001, 0.0002, -0.003])
        def derivative(t, x):
            roll, pitch = x[:2]
            wx, wy, wz = x[2:]
            # body-frame gravity of LeastSquare.m and the MPC plant of test_zoh_model
            gravity = 9.81 * np.array([math.sin(pitch), -math.sin(roll) * math.cos(pitch), -math.cos(roll) * math.cos(pitch)])
            acceleration = np.linalg.solve(mb.J, np.cross(26.7 * com, gravity) - np.cross(x[2:], mb.J @ x[2:]))
            return np.r_[wx + math.sin(roll) * math.tan(pitch) * wy + math.cos(roll) * math.tan(pitch) * wz,
                         math.cos(roll) * wy - math.sin(roll) * wz, acceleration]
        for period in (0.25, 0.3):
            trajectory = solve_ivp(derivative, (0, 60), [0.2, -0.15, 0.01, -0.01, 0.005],
                                   t_eval=np.linspace(0, 60, round(60 / period) + 1), rtol=1e-10, atol=1e-12).y.T
            control = mb.MassBalanceZ([0.2] * 4)
            for k, sample in enumerate(trajectory):
                targets, _ = control.step([0.2] * 4, sample, dt=period)
                if k == len(trajectory) // 2:  # the batch so far, as the status shows it
                    self.assertEqual((control.rank, control.note, control.result), (3, "", ""))
                    self.assertTrue(0 < control.condition < mb.MassBalanceZ.max_condition)
                    self.assertTrue(all(span > 1 for span in control.tilt_span()), control.tilt_span())
            self.assertTrue(control.result.startswith("CoM ") and "masses moved" in control.result, control.result)
            self.assertEqual((len(control.rows), control.batch_elapsed), (0, 0.0))
            np.testing.assert_allclose(control.com_est, com, atol=1e-5)
            self.assertLessEqual(max(abs(targets - 0.2)), 0.002 + 1e-12)
            # CoM 3 mm below the pivot: all 4 masses move up their rails to raise it
            self.assertTrue(np.all(targets > 0.2), targets)
            self.assertTrue(np.all((targets >= mb.D_MIN) & (targets <= mb.D_MAX)))


class TestRWOperatorRPC(RWNodeTestBase):
    def test_status_subscription_does_not_start_a_goal(self):
        stream = self.stub.SubscribeStatus(rw.RWStatusRequest(), timeout=2)
        self.addCleanup(stream.cancel)
        status = next(stream)
        self.assertEqual((status.state, status.goal), (rw.RW_STOP, 0))
        self.assertEqual(list(status.failed), [False] * 4)

    def test_independent_r_weights_and_settings_round_trip(self):
        request = rw.ControllerWeights(controller=rw.RW_LQR, q=[100, 101, 102, 10, 11, 12], r=[50, 100, 200, 400])
        self.assertEqual(self.stub.SetControllerWeights(request, timeout=3), request)
        settings = self.stub.GetSettings(rw.RWStatusRequest(), timeout=2)
        self.assertEqual(next(w for w in settings.weights if w.controller == rw.RW_LQR), request)

    def test_mpc_and_explicit_mpc_run_the_selected_controller(self):
        for kind in (rw.RW_MPC, rw.RW_EXMPC):
            with self.subTest(kind=kind):
                request = rw.ControllerWeights(controller=kind, q=[100] * 3 + [10] * 3, r=[100] * 4)
                self.stub.SetControllerWeights(request, timeout=3)
                stream, statuses = self.execute(rw.RWGoal(state=rw.RW_HOVER, controller=kind), 5)
                stream.cancel()
                self.assertEqual({s.controller for s in statuses}, {kind})
                self.assertLess(statuses[-1].torque_z, 0)
                self.assertLessEqual(max(abs(v) for s in statuses for v in s.wheel_torques), 0.05)

    def test_explicit_mpc_uses_the_saved_n3_solution_for_its_weights(self):
        def in_use():  # what the UI shows: the horizon and saved solution in GetSettings
            weights = self.stub.GetSettings(rw.RWStatusRequest(), timeout=2).weights
            exmpc = next(w for w in weights if w.controller == rw.RW_EXMPC)
            return exmpc.exmpc_horizon, exmpc.exmpc_solution

        self.assertEqual(in_use(), (0, ""), "not set up before the first Apply")
        saved = rw.ControllerWeights(controller=rw.RW_EXMPC, q=[95, 110, 95, 10, 10, 10], r=[2] * 4)
        reply = self.stub.SetControllerWeights(saved, timeout=3)
        self.assertTrue(hasattr(self.node.prepared[rw.RW_EXMPC], "_pwa"), "N=3 from the saved file")
        self.assertEqual((reply.exmpc_horizon, reply.exmpc_solution), (3, "exmpc_N3_6e9ebc2e456c.npz"))
        self.assertEqual(list(reply.q), list(saved.q))
        self.assertEqual(in_use(), (3, "exmpc_N3_6e9ebc2e456c.npz"))
        other = rw.ControllerWeights(controller=rw.RW_EXMPC, q=[100] * 3 + [10] * 3, r=[100] * 4)
        reply = self.stub.SetControllerWeights(other, timeout=3)
        self.assertTrue(hasattr(self.node.prepared[rw.RW_EXMPC], "_explicit_regions"), "no file: N=1")
        self.assertEqual((reply.exmpc_horizon, reply.exmpc_solution), (1, ""))
        self.assertEqual(in_use(), (1, ""))
        self.stub.SetControllerWeights(saved, timeout=3)
        stream, statuses = self.execute(rw.RWGoal(state=rw.RW_HOVER, controller=rw.RW_EXMPC), 5)
        stream.cancel()
        self.assertEqual({s.controller for s in statuses}, {rw.RW_EXMPC})
        self.assertLessEqual(max(abs(v) for s in statuses for v in s.wheel_torques), 0.05)

    def test_operator_chooses_the_exmpc_horizon(self):
        saved = dict(controller=rw.RW_EXMPC, q=[95, 110, 95, 10, 10, 10], r=[2] * 4)
        other = dict(controller=rw.RW_EXMPC, q=[100] * 3 + [10] * 3, r=[100] * 4)
        reply = self.stub.SetControllerWeights(rw.ControllerWeights(**saved, exmpc_choice=rw.EXMPC_EXACT_N1), timeout=3)
        self.assertEqual((reply.exmpc_horizon, reply.exmpc_solution, reply.exmpc_choice), (1, "", rw.EXMPC_EXACT_N1))
        self.assertTrue(hasattr(self.node.prepared[rw.RW_EXMPC], "_explicit_regions"), "N=1 although a file fits")
        reply = self.stub.SetControllerWeights(rw.ControllerWeights(**saved, exmpc_choice=rw.EXMPC_SAVED_N3), timeout=3)
        self.assertEqual((reply.exmpc_horizon, reply.exmpc_choice), (3, rw.EXMPC_SAVED_N3))
        with self.assertRaises(grpc.RpcError) as refused:
            self.stub.SetControllerWeights(rw.ControllerWeights(**other, exmpc_choice=rw.EXMPC_SAVED_N3), timeout=3)
        self.assertEqual(refused.exception.code(), grpc.StatusCode.INVALID_ARGUMENT)
        self.assertIn("no saved N=3", refused.exception.details())
        kept = next(w for w in self.stub.GetSettings(rw.RWStatusRequest(), timeout=2).weights
                    if w.controller == rw.RW_EXMPC)
        self.assertEqual((list(kept.q), kept.exmpc_horizon, kept.exmpc_choice),
                         (saved["q"], 3, rw.EXMPC_SAVED_N3), "a refused Apply keeps the one in use")
        with self.assertRaises(grpc.RpcError) as unknown:
            self.stub.SetControllerWeights(rw.ControllerWeights(**saved, exmpc_choice=7), timeout=3)
        self.assertEqual(unknown.exception.code(), grpc.StatusCode.INVALID_ARGUMENT)

    def test_mpc_limits_survive_apply_and_change_a_running_goal(self):
        limits = rw.MPCLimits(u_min=[-0.01, -0.02, -0.01, -0.02], u_max=[0.02, 0.01, 0.02, 0.01])
        self.assertEqual(self.stub.SetMPCLimits(limits, timeout=3), limits)
        self.stub.SetControllerWeights(rw.ControllerWeights(controller=rw.RW_MPC, q=[100] * 3 + [10] * 3,
                                                            r=[100] * 4), timeout=3)
        self.assertEqual(self.stub.GetSettings(rw.RWStatusRequest(), timeout=2).mpc_limits, limits)
        stream, statuses = self.execute(rw.RWGoal(state=rw.RW_HOVER, controller=rw.RW_MPC), 5)
        self.addCleanup(stream.cancel)
        for status in statuses:
            for u, low, high in zip(status.wheel_torques, limits.u_min, limits.u_max):
                self.assertTrue(low - 1e-9 <= u <= high + 1e-9, (u, low, high))
        tight = rw.MPCLimits(u_min=[-0.004] * 4, u_max=[0.004] * 4)
        self.stub.SetMPCLimits(tight, timeout=3)
        later = [next(stream) for _ in range(5)][-1]
        self.assertEqual(later.state, rw.RW_HOVER)
        self.assertLessEqual(max(abs(u) for u in later.wheel_torques), 0.004 + 1e-9)

    def test_zero_mpc_limits_hold_that_wheel_at_zero(self):
        limits = rw.MPCLimits(u_min=[-0.05, 0.0, -0.05, -0.05], u_max=[0.05, 0.0, 0.05, 0.05])
        self.assertEqual(self.stub.SetMPCLimits(limits, timeout=3), limits)
        self.stub.SetControllerWeights(rw.ControllerWeights(controller=rw.RW_MPC, q=[100] * 3 + [10] * 3,
                                                            r=[100] * 4), timeout=3)
        stream, statuses = self.execute(rw.RWGoal(state=rw.RW_HOVER, controller=rw.RW_MPC), 5)
        stream.cancel()
        self.assertEqual({s.state for s in statuses}, {rw.RW_HOVER})
        self.assertTrue(all(abs(s.wheel_torques[1]) <= 1e-9 for s in statuses))

    def test_bad_mpc_limits_are_refused_and_old_ones_stay(self):
        before = self.stub.GetSettings(rw.RWStatusRequest(), timeout=2).mpc_limits
        nan = float("nan")
        for low, high in (([-0.06] * 4, [0.05] * 4), ([-0.05] * 4, [0.06] * 4), ([0.01] * 4, [0.05] * 4),
                          ([-0.05] * 4, [-0.01] * 4), ([nan] * 4, [0.05] * 4),
                          ([-0.05] * 3, [0.05] * 4)):
            with self.subTest(low=low, high=high), self.assertRaises(grpc.RpcError) as caught:
                self.stub.SetMPCLimits(rw.MPCLimits(u_min=low, u_max=high), timeout=3)
            self.assertEqual(caught.exception.code(), grpc.StatusCode.INVALID_ARGUMENT)
        self.assertEqual(self.stub.GetSettings(rw.RWStatusRequest(), timeout=2).mpc_limits, before)

    def test_control_loop_runs_at_50_hz(self):
        self.assertEqual(rw_control_node.CONTROL_PERIOD, 0.02)
        self.assertEqual(self.node.control.sampling_frequency, 50)

    def test_sdre_and_nmpc_need_settings_then_run_within_limits(self):
        setters = {rw.RW_SDRE: (self.stub.SetSDRESettings, rw_control_node.default_sdre()),
                   rw.RW_NMPC: (self.stub.SetNMPCSettings, rw_control_node.default_nmpc())}
        for kind, (setter, settings) in setters.items():
            with self.subTest(kind=kind):
                goal = rw.RWGoal(state=rw.RW_HOVER, controller=kind)
                with self.assertRaises(grpc.RpcError) as caught:
                    next(self.stub.Execute(goal, timeout=2))
                self.assertEqual(caught.exception.code(), grpc.StatusCode.FAILED_PRECONDITION)
                settings.tau_max = 0.03
                self.assertEqual(setter(settings, timeout=30), settings)
                stream, statuses = self.execute(goal, 25)
                stream.cancel()
                self.assertEqual({s.controller for s in statuses}, {kind})
                self.assertEqual({s.state for s in statuses}, {rw.RW_HOVER})
                torques = [abs(v) for s in statuses for v in s.wheel_torques]
                self.assertGreater(max(torques), 0)
                self.assertLessEqual(max(torques), 0.03 + 1e-9)
        stored = self.stub.GetSettings(rw.RWStatusRequest(), timeout=2)
        self.assertEqual((stored.sdre.tau_max, stored.nmpc.tau_max), (0.03, 0.03))

    def test_preparing_a_solver_does_not_disturb_the_running_one(self):
        self.stub.SetSDRESettings(rw_control_node.default_sdre(), timeout=30)
        stream, _ = self.execute(rw.RWGoal(state=rw.RW_HOVER, controller=rw.RW_SDRE), 5)
        self.addCleanup(stream.cancel)
        self.stub.SetNMPCSettings(rw_control_node.default_nmpc(), timeout=30)
        self.assertEqual(next(stream).state, rw.RW_HOVER)
        self.assertEqual(self.node.state, rw.RW_HOVER)

    def test_a_crashed_solver_stops_the_wheels_and_the_node_survives(self):
        self.stub.SetSDRESettings(rw_control_node.default_sdre(), timeout=30)
        goal = rw.RWGoal(state=rw.RW_HOVER, controller=rw.RW_SDRE)
        stream, _ = self.execute(goal, 5)
        self.addCleanup(stream.cancel)
        self.node.prepared[rw.RW_SDRE].process.kill()
        final = list(stream)[-1]
        self.assertEqual(final.state, rw.RW_STOP)
        self.assertIn("solver", final.reason)
        self.assertEqual(list(final.wheel_torques), [0] * 4)
        self.assertTrue(self.node.is_alive())
        # Apply starts a new solver process, the same controller runs again
        self.stub.SetSDRESettings(rw_control_node.default_sdre(), timeout=30)
        again, statuses = self.execute(goal, 5)
        again.cancel()
        self.assertEqual({s.state for s in statuses}, {rw.RW_HOVER})

    def test_bad_nonlinear_settings_are_refused(self):
        bad_sdre = rw_control_node.default_sdre()
        bad_sdre.tau_max = 0.06
        bad_nmpc = rw_control_node.default_nmpc()
        bad_nmpc.rpm_max = 7000
        for setter, settings in ((self.stub.SetSDRESettings, bad_sdre), (self.stub.SetNMPCSettings, bad_nmpc)):
            with self.assertRaises(grpc.RpcError) as caught:
                setter(settings, timeout=3)
            self.assertEqual(caught.exception.code(), grpc.StatusCode.INVALID_ARGUMENT)

    def test_sdre_runs_with_a_failed_wheel_at_zero(self):
        self.stub.SetWheelFailures(rw.WheelFailures(failed=[False, True, False, False]), timeout=3)
        self.stub.SetSDRESettings(rw_control_node.default_sdre(), timeout=30)
        stream, statuses = self.execute(rw.RWGoal(state=rw.RW_HOVER, controller=rw.RW_SDRE), 5)
        stream.cancel()
        self.assertEqual({s.state for s in statuses}, {rw.RW_HOVER})
        self.assertTrue(all(s.wheel_torques[1] == 0 for s in statuses))

    def test_failure_is_confirmed_and_zeroes_that_wheel_in_manual_and_pd(self):
        requested = rw.WheelFailures(failed=[False, True, False, False])
        self.assertEqual(self.stub.SetWheelFailures(requested, timeout=3), requested)
        for goal in (HOVER, rw.RWGoal(state=rw.RW_MANUAL, torque_motor2=0.03, torque_motor1=0.01)):
            stream, statuses = self.execute(goal, 5)
            stream.cancel()
            self.assertTrue(statuses[-1].failed[1])
            self.assertEqual(statuses[-1].wheel_torques[1], 0)

    def test_attitude_control_runs_whatever_wheels_fail(self):
        for failed in ([True, True, False, False], [True] * 4):
            with self.subTest(failed=failed):
                self.stub.SetWheelFailures(rw.WheelFailures(failed=failed), timeout=3)
                for kind in (rw.RW_PD, rw.RW_LQR):
                    stream, statuses = self.execute(rw.RWGoal(state=rw.RW_HOVER, controller=kind), 5)
                    stream.cancel()
                    self.assertEqual({s.state for s in statuses}, {rw.RW_HOVER})
                    for status in statuses:
                        self.assertTrue(all(u == 0 for u, fail in zip(status.wheel_torques, failed) if fail))

    def test_all_feedback_controllers_leave_failed_wheel_at_zero(self):
        self.stub.SetWheelFailures(rw.WheelFailures(failed=[False, True, False, False]), timeout=3)
        for kind in (rw.RW_LQR, rw.RW_MPC, rw.RW_EXMPC):
            with self.subTest(kind=kind):
                request = rw.ControllerWeights(controller=kind, q=[100] * 3 + [10] * 3, r=[100] * 4)
                self.stub.SetControllerWeights(request, timeout=3)
                stream, statuses = self.execute(rw.RWGoal(state=rw.RW_HOVER, controller=kind), 5)
                stream.cancel()
                self.assertTrue(all(s.wheel_torques[1] == 0 for s in statuses))

    def test_changing_failures_keeps_a_running_goal_without_reapply(self):
        for kind in (rw.RW_PD, rw.RW_MPC, rw.RW_EXMPC):
            with self.subTest(kind=kind):
                self.stub.SetWheelFailures(rw.WheelFailures(failed=[False] * 4), timeout=3)
                if kind != rw.RW_PD:
                    request = rw.ControllerWeights(controller=kind, q=[100] * 3 + [10] * 3, r=[100] * 4)
                    self.stub.SetControllerWeights(request, timeout=3)
                stream, _ = self.execute(rw.RWGoal(state=rw.RW_HOVER, controller=kind), 3)
                self.addCleanup(stream.cancel)
                goal_id = self.node.goal
                self.stub.SetWheelFailures(rw.WheelFailures(failed=[True, False, False, False]), timeout=3)
                later = [next(stream) for _ in range(5)]
                stream.cancel()
                self.assertEqual({s.state for s in later}, {rw.RW_HOVER})
                self.assertEqual(self.node.goal, goal_id)
                self.assertEqual(later[-1].wheel_torques[0], 0)
                self.assertNotEqual(list(later[-1].wheel_torques[1:]), [0] * 3)
                # a new goal runs on the rebuilt model, no Apply needed
                again, statuses = self.execute(rw.RWGoal(state=rw.RW_HOVER, controller=kind), 3)
                again.cancel()
                self.assertEqual({s.state for s in statuses}, {rw.RW_HOVER})

    def test_bad_weights_do_not_replace_running_goal(self):
        stream, _ = self.execute(HOVER, 3)
        self.addCleanup(stream.cancel)
        goal_id = self.node.goal
        for request in [rw.ControllerWeights(controller=rw.RW_MPC, q=[1] * 5, r=[1] * 4),
                        rw.ControllerWeights(controller=rw.RW_LQR, q=[1] * 6, r=[1, 1, 1, float('nan')])]:
            with self.assertRaises(grpc.RpcError) as caught:
                self.stub.SetControllerWeights(request, timeout=2)
            self.assertEqual(caught.exception.code(), grpc.StatusCode.INVALID_ARGUMENT)
            self.assertEqual(self.node.goal, goal_id)


class TestAMBOperatorRPC(AMBNodeTestBase):
    def test_mode_and_com_are_real_feedback(self):
        observer = self.stub.SubscribeStatus(amb.AMBStatusRequest(), timeout=3)
        self.addCleanup(observer.cancel)
        initial = next(observer)
        self.assertEqual(initial.state, amb.AMB_STOP)
        initial = self.until(observer, lambda status: len(status.com_est) == 3)
        self.assertEqual(len(initial.com_est), 3)
        stream = self.stub.Execute(amb.AMBGoal(mode=amb.AMB_Z), timeout=3)
        self.addCleanup(stream.cancel)
        status = next(stream)
        self.assertEqual(status.mode, amb.AMB_Z)
        self.assertIsInstance(self.node.control, mb.MassBalanceZ)
        self.assertFalse(status.com_identified)
        np.testing.assert_allclose(status.com_nominal, status.com_est)  # nominal until identified
        status = self.until(stream, lambda status: status.z_samples >= 2)
        self.assertGreater(status.z_batch_s, 0)
        self.assertEqual(len(status.z_tilt_span), 2)
        self.assertEqual(status.z_note, "")
        self.assertEqual((status.z_batch_target_s, status.z_period_s), (60.0, 0.25))
        np.testing.assert_allclose(status.z_kr, [0.04] * 3)

    def test_z_settings_reach_the_controller_and_its_sample_rate(self):
        settings = amb.AMBZSettings(kr=[0.05, 0.06, 0.07], batch_s=30, period_s=0.1, du_max=0.003, d_track_tol=0.002)
        stream = self.stub.Execute(amb.AMBGoal(mode=amb.AMB_Z, z=settings), timeout=3)
        self.addCleanup(stream.cancel)
        first = self.until(stream, lambda status: status.z_samples >= 1)
        later = self.until(stream, lambda status: status.header.stamp.ToNanoseconds() - first.header.stamp.ToNanoseconds() >= 1e9)
        control = self.node.control
        np.testing.assert_allclose(control.kr, [0.05, 0.06, 0.07])
        self.assertEqual((control.batch_s, control.period, control.du_max, control.d_track_tol), (30, 0.1, 0.003, 0.002))
        self.assertEqual((later.z_batch_target_s, later.z_period_s), (30, 0.1))
        np.testing.assert_allclose(later.z_kr, [0.05, 0.06, 0.07])
        self.assertGreaterEqual(later.z_samples - first.z_samples, 5)  # 10 per s at 0.1 s (about 3 at 0.25 s), with slack for load

    def test_bad_z_settings_are_refused_before_anything_moves(self):
        for settings in (amb.AMBZSettings(), amb.AMBZSettings(kr=[0.04] * 3, batch_s=60, period_s=0.01, du_max=0.002,
                                                               d_track_tol=0.001)):
            with self.subTest(settings=settings), self.assertRaises(grpc.RpcError) as caught:
                next(self.stub.Execute(amb.AMBGoal(mode=amb.AMB_Z, z=settings), timeout=3))
            self.assertEqual(caught.exception.code(), grpc.StatusCode.INVALID_ARGUMENT)
            self.assertIn("Z settings", caught.exception.details())


if __name__ == '__main__':
    unittest.main()
