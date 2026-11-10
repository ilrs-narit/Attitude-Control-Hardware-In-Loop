"""Tests for hil_interface/control/mass_balance.py and nodes/amb_control.py, no
hardware: the real hardware node and its gRPC server run on the fake drivers
of test_hardware.py, the AMB node connects to it like on the rig.

    python -m unittest tests/test_amb_control.py -v
"""

import math
import threading
import time
import unittest
from concurrent import futures
from unittest import mock

import grpc
import numpy as np

# the fakes of the hardware libraries and drivers, imported first
from tests.test_hardware import FakeRS, FakeRW, FakeVN  # isort: skip

from hil_interface.nodes import amb_control as amb_control_node

from hil_interface.nodes import hardware as hardware_node
from hil_interface.control import mass_balance as mbc
from hil_interface.nodes.amb_control import AMBControlNode, AMBControlServicer
from hil_interface.grpc_gen import amb_control_pb2, amb_control_pb2_grpc, hardware_pb2, hardware_pb2_grpc
from hil_interface.common import SERVER_OPTIONS

BALANCE = amb_control_pb2.AMBGoal()


class TestController(unittest.TestCase):
    def test_lqi_uses_mass_torque_and_the_real_control_period(self):
        kx, ki, ku = mbc.lqi_gains()
        self.assertEqual((kx.shape, ki.shape, ku.shape), ((3, 5), (3, 2), (3, 3)))
        # A constant 1 rad/s must advance roll by the real elapsed seconds.
        self.assertEqual((mbc.AD_OP @ [0, 0, 1, 0, 0])[0], 3.25)

    def test_bad_weights_are_refused(self):
        for qx, qi, r in (((1,) * 5, (1, 1), 0.0), ((1,) * 5, (-1, 1), 1.0), ((float("nan"),) * 5, (1, 1), 1.0)):
            with self.subTest(qx=qx, qi=qi, r=r), self.assertRaises(ValueError):
                mbc.MassBalanceLQI([0.2] * 4, qx=qx, qi=qi, r=r)

    def test_roll_gives_a_torque_against_it(self):
        control = mbc.MassBalanceLQI([0.2] * 4)
        targets, tracking = control.step([0.2] * 4, [0.05, 0.0, 0.0, 0.0, 0.0])
        self.assertTrue(tracking)
        torque = mbc.ALLOCATION @ (targets - mbc.D0_CENTER)
        self.assertLess(torque[0], 0)
        self.assertAlmostEqual(torque[1], 0)

    def test_targets_move_at_most_du_max_per_step(self):
        control = mbc.MassBalanceLQI([0.2] * 4)
        last = np.full(4, mbc.D0_CENTER)
        for _ in range(5):
            targets, _ = control.step(last, [0.2, -0.2, 0.0, 0.0, 0.0])
            self.assertLessEqual(np.abs(targets - last).max(), mbc.DU_MAX + 1e-12)
            last = targets

    def test_mass_behind_its_target_holds_the_targets(self):
        control = mbc.MassBalanceLQI([0.2] * 4)
        first, _ = control.step([0.2] * 4, [0.05, 0.0, 0.0, 0.0, 0.0])
        behind = list(first)
        behind[2] -= mbc.D_TRACK_TOL + 0.001
        held, tracking = control.step(behind, [0.05, 0.0, 0.0, 0.0, 0.0])
        self.assertFalse(tracking)
        np.testing.assert_array_equal(held, first)

    def test_targets_stay_on_the_rail(self):
        control = mbc.MassBalanceLQI([0.2] * 4, du_max=1.0, d_track_tol=1.0)
        targets, _ = control.step([0.2] * 4, [0.8, 0.8, 0.0, 0.0, 0.0])
        self.assertTrue(np.all((targets >= mbc.D_MIN) & (targets <= mbc.D_MAX)))


class AMBNodeTestBase(unittest.TestCase):
    """Hardware node on fake drivers + AMB node + its gRPC server, one
    controller step per 0.3 s instead of 2 (MPC) or 3.25 (LQI)"""

    def setUp(self):
        self.vn, self.rs, self.rw = FakeVN(), FakeRS(), FakeRW()
        self.vn.angles = [0.01, 0.02, 0.0]  # rad, inside the tilt limit
        self.vn.rates = [0.0, 0.0, 0.0]
        for name, fake in (("VNInterface", self.vn), ("RSInterface", self.rs), ("VESCInterface", self.rw)):
            patcher = mock.patch.object(hardware_node, name, return_value=fake)
            patcher.start()
            self.addCleanup(patcher.stop)
        for patcher in (mock.patch("builtins.print"), mock.patch.object(amb_control_node, "PLANT_T", 0.3),
                        mock.patch.object(amb_control_node, "PLANT_T_MPC", 0.3)):
            patcher.start()
            self.addCleanup(patcher.stop)

        hw = hardware_node.InterfaceNode()
        self.addCleanup(hw.close)
        hw_server = grpc.server(futures.ThreadPoolExecutor(max_workers=8))
        hardware_pb2_grpc.add_HardwareServiceServicer_to_server(hardware_node.HardwareServicer(hw), hw_server)
        hw_port = hw_server.add_insecure_port("localhost:0")
        hw_server.start()
        self.addCleanup(hw_server.stop, None)

        self.node = AMBControlNode(f"localhost:{hw_port}")
        self.addCleanup(self.node.close)
        server = grpc.server(futures.ThreadPoolExecutor(max_workers=8), options=SERVER_OPTIONS)
        amb_control_pb2_grpc.add_AMBControlServiceServicer_to_server(AMBControlServicer(self.node), server)
        port = server.add_insecure_port("localhost:0")
        server.start()
        self.addCleanup(server.stop, None)
        self.host = f"localhost:{port}"
        channel = grpc.insecure_channel(self.host)
        self.addCleanup(channel.close)
        self.stub = amb_control_pb2_grpc.AMBControlServiceStub(channel)

        deadline = time.time() + 2.0
        # both hardware streams connected, every servo read once (NaN until then)
        while None in self.node.newest.values() or self.node._fault():
            self.assertLess(time.time(), deadline, "no data from the hardware node")
            time.sleep(0.01)

    def until(self, stream, check, timeout=3.0):
        """Reads statuses until check(status) is true

        Returns:
            amb_control_pb2.AMBStatus: that status
        """
        deadline = time.time() + timeout
        for status in stream:
            if check(status):
                return status
            self.assertLess(time.time(), deadline, "status never came")
        self.fail("stream ended")

    def assert_refused(self, code, goal=BALANCE):
        with self.assertRaises(grpc.RpcError) as caught:
            next(self.stub.Execute(goal, timeout=2.0))
        self.assertEqual(caught.exception.code(), code)
        return caught.exception.details()

    def stops_sent(self):
        return [move for move in self.rs.moves if move[0].startswith("stop")]


class TestHomeAll(AMBNodeTestBase):
    def test_home_all_stops_balance_then_uses_home_commands_for_all_four(self):
        old = self.stub.Execute(BALANCE, timeout=5.0)
        self.until(old, lambda s: s.cycle >= 1)
        sent = len(self.rs.moves)
        stream = self.stub.HomeAll(amb_control_pb2.AMBHomeRequest(), timeout=5.0)
        status = self.until(stream, lambda s: s.state == amb_control_pb2.AMB_STOP)
        moves = self.rs.moves[sent:]
        self.assertTrue(moves[0][0].startswith("stop"))
        self.assertEqual([m for m in moves if m[0] == "home"], [("home", i) for i in (1, 2, 3, 4)])
        self.assertFalse(any(m[0] == "abs" for m in moves))
        self.assertEqual(status.reason, "Home all complete")
        self.assertIsNone(self.node.control)
        old.cancel()

    def test_cancel_stops_homing(self):
        with mock.patch.object(self.rs, "servo_go_home"):
            stream = self.stub.HomeAll(amb_control_pb2.AMBHomeRequest(), timeout=5.0)
            status = self.until(stream, lambda s: s.homing)
            self.assertTrue(status.zeroing)
            stream.cancel()
            deadline = time.monotonic() + 2
            while self.node.state != amb_control_pb2.AMB_STOP:
                self.assertLess(time.monotonic(), deadline)
                time.sleep(0.01)
            self.assertFalse(self.node.homing)

    def test_failed_home_stops_all_motors(self):
        error = grpc.RpcError()
        error.code = lambda: grpc.StatusCode.UNAVAILABLE
        error.details = lambda: "servo home failed"
        with mock.patch.object(self.node.hardware, "MassGoHome", side_effect=error):
            with self.assertRaises(grpc.RpcError):
                next(self.stub.HomeAll(amb_control_pb2.AMBHomeRequest(), timeout=5.0))
        self.assertEqual(self.node.state, amb_control_pb2.AMB_STOP)
        self.assertEqual({m[1] for m in self.stops_sent()}, {1, 2, 3, 4})


class TestZeroing(AMBNodeTestBase):
    def test_stops_balance_before_sending_four_absolute_zeros(self):
        old = self.stub.Execute(BALANCE, timeout=5.0)
        self.until(old, lambda s: s.cycle >= 1)
        sent = len(self.rs.moves)
        stream = self.stub.ZeroMasses(amb_control_pb2.AMBZeroRequest(), timeout=5.0)
        status = self.until(stream, lambda s: s.state == amb_control_pb2.AMB_STOP)
        moves = self.rs.moves[sent:]
        self.assertTrue(moves[0][0].startswith("stop"))
        self.assertEqual([m for m in moves if m[0] == "abs"],
                         [("abs", i, 0.0, 2880, 64) for i in (1, 2, 3, 4)])
        self.assertEqual(status.reason, "masses at zero")
        self.assertEqual(status.cycle, 0)
        self.assertEqual(list(status.targets), [0.0] * 4)
        self.assertIsNone(self.node.control)
        old.cancel()

    def test_cancel_stops_zeroing_without_starting_a_balance_controller(self):
        with mock.patch.object(self.rs, "servo_move_abs_axis"):
            stream = self.stub.ZeroMasses(amb_control_pb2.AMBZeroRequest(), timeout=5.0)
            status = self.until(stream, lambda s: s.zeroing)
            self.assertFalse(status.centering)
            self.assertIsNone(self.node.control)
            sent = len(self.stops_sent())
            stream.cancel()
            deadline = time.monotonic() + 2
            while self.node.state != amb_control_pb2.AMB_STOP:
                self.assertLess(time.monotonic(), deadline)
                time.sleep(0.01)
            self.assertGreater(len(self.stops_sent()), sent)

    def test_zeroing_times_out_if_masses_do_not_move(self):
        with mock.patch.object(self.rs, "servo_move_abs_axis"), \
                mock.patch.object(amb_control_node, "ZERO_TIMEOUT", 0.3):
            stream = self.stub.ZeroMasses(amb_control_pb2.AMBZeroRequest(), timeout=5.0)
            status = self.until(stream, lambda s: s.state == amb_control_pb2.AMB_STOP)
        self.assertIn("did not reach zero", status.reason)

    def test_stop_command_ends_zeroing(self):
        with mock.patch.object(self.rs, "servo_move_abs_axis"):
            stream = self.stub.ZeroMasses(amb_control_pb2.AMBZeroRequest(), timeout=5.0)
            self.until(stream, lambda s: s.zeroing)
            status = self.stub.Stop(amb_control_pb2.AMBStopRequest(), timeout=2.0)
        self.assertEqual(status.state, amb_control_pb2.AMB_STOP)
        self.assertFalse(status.zeroing)
        self.assertEqual(status.reason, "Stop command")
        stream.cancel()

    def test_tilt_fault_stops_zeroing(self):
        with mock.patch.object(self.rs, "servo_move_abs_axis"):
            stream = self.stub.ZeroMasses(amb_control_pb2.AMBZeroRequest(), timeout=5.0)
            self.until(stream, lambda s: s.zeroing)
            self.vn.angles[0] = math.radians(46)
            status = self.until(stream, lambda s: s.state == amb_control_pb2.AMB_STOP)
        self.assertIn("tilt roll", status.reason)
        self.assertFalse(status.zeroing)

    def test_busy_servo_is_retried_until_it_reaches_zero(self):
        error = grpc.RpcError()
        error.code = lambda: grpc.StatusCode.FAILED_PRECONDITION
        error.details = lambda: "servo 1 still moving"
        move = self.node.hardware.SetMassPosition
        with mock.patch.object(self.node.hardware, "SetMassPosition", wraps=move,
                               side_effect=[error] + [mock.DEFAULT] * 7):
            stream = self.stub.ZeroMasses(amb_control_pb2.AMBZeroRequest(), timeout=5.0)
            status = self.until(stream, lambda s: s.state == amb_control_pb2.AMB_STOP)
        self.assertEqual(status.reason, "masses at zero")
        self.assertEqual(self.rs.positions, [0.0] * 4)

    def test_zeroing_is_refused_when_the_stop_failed(self):
        error = grpc.RpcError()
        error.code = lambda: grpc.StatusCode.UNAVAILABLE
        error.details = lambda: "hardware offline"
        with mock.patch.object(self.node.hardware, "MassStop", side_effect=error):
            with self.assertRaises(grpc.RpcError) as caught:
                next(self.stub.ZeroMasses(amb_control_pb2.AMBZeroRequest(), timeout=5.0))
            self.assertEqual(caught.exception.code(), grpc.StatusCode.FAILED_PRECONDITION)
            reason = caught.exception.details()
        self.assertIn("MassStop failed", reason)
        self.assertFalse(any(m[0] == "abs" for m in self.rs.moves))


class TestGoals(AMBNodeTestBase):
    def test_lqi_weights_reach_gains_after_centering_and_do_not_change_mpc(self):
        weights = amb_control_pb2.AMBLQIWeights(qx=[80, 90, 30, 40, 60], qi=[0.7, 0.8], r=250)
        expected = mbc.lqi_gains(weights.qx, weights.qi, weights.r)
        self.rs.positions[0] = 0.005
        time.sleep(0.1)
        stream = self.stub.Execute(amb_control_pb2.AMBGoal(controller=amb_control_pb2.AMB_LQI,
                                                          lqi_weights=weights), timeout=5.0)
        self.until(stream, lambda s: s.cycle >= 1)
        for actual, wanted in zip((self.node.control.kx, self.node.control.ki, self.node.control.ku), expected):
            np.testing.assert_allclose(actual, wanted)
        stream.cancel()
        stream = self.stub.Execute(BALANCE, timeout=5.0)
        self.until(stream, lambda s: s.cycle >= 1)
        np.testing.assert_array_equal(np.diag(self.node.control.model['q']), mbc.MPC_WEIGHTS['q'])
        stream.cancel()
        stream = self.stub.Execute(amb_control_pb2.AMBGoal(controller=amb_control_pb2.AMB_LQI), timeout=5.0)
        self.until(stream, lambda s: s.cycle >= 1)
        for actual, wanted in zip((self.node.control.kx, self.node.control.ki, self.node.control.ku), mbc.lqi_gains()):
            np.testing.assert_allclose(actual, wanted)
        stream.cancel()

    def test_invalid_lqi_weights_leave_running_goal_and_masses_untouched(self):
        stream = self.stub.Execute(BALANCE, timeout=5.0)
        self.until(stream, lambda s: s.cycle >= 1)
        goal = self.node.goal
        for weights in (amb_control_pb2.AMBLQIWeights(),
                        amb_control_pb2.AMBLQIWeights(qx=[1]*4, qi=[1, 1], r=1),
                        amb_control_pb2.AMBLQIWeights(qx=[1]*5, qi=[-1, 1], r=1),
                        amb_control_pb2.AMBLQIWeights(qx=[1]*5, qi=[1, 1], r=float('nan'))):
            with self.subTest(weights=weights), \
                    mock.patch.object(self.node.hardware, 'MassStop') as stop:
                reason = self.assert_refused(grpc.StatusCode.INVALID_ARGUMENT,
                                            amb_control_pb2.AMBGoal(controller=amb_control_pb2.AMB_LQI,
                                                                    lqi_weights=weights))
                self.assertIn('weights', reason)
                self.assertEqual(self.node.goal, goal)
                self.assertEqual(self.node.state, amb_control_pb2.AMB_BALANCE)
                stop.assert_not_called()
        stream.cancel()

    def test_goal_acc_reaches_all_motors_including_centering(self):
        for acc, controller, mode in ((1, amb_control_pb2.AMB_MPC, amb_control_pb2.AMB_XY),
                                      (255, amb_control_pb2.AMB_LQI, amb_control_pb2.AMB_XY),
                                      (128, amb_control_pb2.AMB_MPC, amb_control_pb2.AMB_Z)):
            with self.subTest(acc=acc, controller=controller, mode=mode):
                self.rs.positions[:] = [0.005] * 4
                time.sleep(0.1)
                self.rs.moves.clear()
                stream = self.stub.Execute(amb_control_pb2.AMBGoal(acc=acc, controller=controller, mode=mode),
                                           timeout=5.0)
                try:
                    status = self.until(stream, lambda s: s.goal == self.node.goal)
                    self.assertEqual(status.acc, acc)
                    moves = [m for m in self.rs.moves if m[0] == "abs"]
                    self.assertEqual({m[1] for m in moves}, {1, 2, 3, 4})
                    self.assertEqual({(m[3], m[4]) for m in moves}, {(2880, acc)})
                finally:
                    stream.cancel()
                    time.sleep(0.05)

    def test_bad_acc_keeps_the_running_goal_and_makes_no_motor_command(self):
        stream = self.stub.Execute(BALANCE, timeout=5.0)
        self.until(stream, lambda s: s.cycle >= 1)
        goal = self.node.goal
        with mock.patch.object(self.node.hardware, "SetMassPosition") as move, \
                mock.patch.object(self.node.hardware, "MassStop") as stop:
            reason = self.assert_refused(grpc.StatusCode.INVALID_ARGUMENT, amb_control_pb2.AMBGoal(acc=256))
            self.assertIn("acc", reason)
            self.assertEqual(self.node.goal, goal)
            self.assertEqual(self.node.state, amb_control_pb2.AMB_BALANCE)
            move.assert_not_called()
            stop.assert_not_called()
        stream.cancel()

    def test_each_step_moves_the_4_masses_at_the_app_speed(self):
        stream = self.stub.Execute(BALANCE, timeout=5.0)
        status = self.until(stream, lambda s: s.cycle >= 2)
        stream.cancel()
        self.assertEqual(status.state, amb_control_pb2.AMB_BALANCE)
        self.assertEqual(len(status.targets), 4)
        moves = [move for move in self.rs.moves if move[0] == "abs"]
        self.assertGreaterEqual(len(moves), 8)
        self.assertEqual([move[1] for move in moves[:4]], [1, 2, 3, 4])
        self.assertEqual({(move[3], move[4]) for move in moves}, {(2880, 64)})
        self.assertTrue(all(mbc.D_MIN <= move[2] <= mbc.D_MAX for move in moves))

    def test_mass_near_zero_centers_all_4_first(self):
        self.rs.positions[1] = 0.005
        time.sleep(0.1)
        stream = self.stub.Execute(BALANCE, timeout=5.0)
        next(stream)
        self.assertEqual(self.rs.moves[:4], [("abs", i, mbc.D0_CENTER, 2880, 64) for i in (1, 2, 3, 4)])
        # the fake masses get there at once, then the LQI runs
        status = self.until(stream, lambda s: s.cycle >= 1)
        stream.cancel()
        self.assertFalse(status.centering)

    def test_centering_that_never_gets_there_stops(self):
        self.rs.positions[1] = 0.005
        time.sleep(0.1)
        with mock.patch.object(amb_control_node, "CENTER_TIMEOUT", 0.3), \
                mock.patch.object(self.rs, "servo_move_abs_axis"):  # the masses do not move
            stream = self.stub.Execute(BALANCE, timeout=5.0)
            self.assertTrue(next(stream).centering)
            status = self.until(stream, lambda s: s.state == amb_control_pb2.AMB_STOP)
        self.assertIn("did not reach 0.2 m", status.reason)
        self.assertEqual(status.cycle, 0)
        self.assertEqual({move[1] for move in self.stops_sent()}, {1, 2, 3, 4})

    def test_mpc_by_default_lqi_when_asked(self):
        for goal, controller in ((BALANCE, amb_control_pb2.AMB_MPC),
                                 (amb_control_pb2.AMBGoal(controller=amb_control_pb2.AMB_LQI), amb_control_pb2.AMB_LQI)):
            with self.subTest(controller=controller):
                stream = self.stub.Execute(goal, timeout=5.0)
                status = self.until(stream, lambda s: s.cycle >= 1)
                stream.cancel()
                self.assertEqual(status.controller, controller)
                self.assertEqual(len(status.targets), 4)

    def test_lqi_needs_more_room_to_start_than_mpc(self):
        self.rs.positions[0] = 0.03  # over the MPC 0.01 m, under the LQI 0.05 m
        time.sleep(0.1)
        stream = self.stub.Execute(BALANCE, timeout=5.0)
        self.assertFalse(next(stream).centering)
        stream.cancel()
        time.sleep(0.2)
        sent = len(self.rs.moves)
        stream = self.stub.Execute(amb_control_pb2.AMBGoal(controller=amb_control_pb2.AMB_LQI), timeout=5.0)
        next(stream)
        stream.cancel()
        self.assertEqual(self.rs.moves[sent:sent + 4], [("abs", i, mbc.D0_CENTER, 2880, 64) for i in (1, 2, 3, 4)])

    def test_positive_roll_moves_masses_1_and_4_out(self):
        # on the rig masses 1 and 4 out lowered the VN-100 roll, see ROLL_SIGN
        self.rs.positions = [0.2] * 4
        self.vn.angles = [0.05, 0.0, 0.0]
        self.vn.rates = [0.0, 0.0, 0.0]
        time.sleep(0.1)
        stream = self.stub.Execute(amb_control_pb2.AMBGoal(controller=amb_control_pb2.AMB_LQI, roll=0.0),
                                   timeout=5.0)
        status = self.until(stream, lambda s: s.cycle >= 1)
        stream.cancel()
        d1, d2, d3, d4 = status.targets
        self.assertGreater(d1, d2)
        self.assertGreater(d4, d3)
        self.assertGreater(status.roll_est, 0)  # shown in the attitude stream frame

    def test_goal_weights_reach_the_mpc_and_a_goal_without_them_keeps_the_defaults(self):
        weights = amb_control_pb2.AMBWeights(q=range(11, 21), r=(51, 52, 53, 54), du_max=0.003, d_track_tol=0.004)
        for goal, q, r in ((amb_control_pb2.AMBGoal(weights=weights), range(11, 21), (51, 52, 53, 54)),
                           (BALANCE, mbc.MPC_WEIGHTS["q"], mbc.MPC_WEIGHTS["r"])):
            with self.subTest(weights=goal.HasField("weights")):
                stream = self.stub.Execute(goal, timeout=5.0)
                self.until(stream, lambda s: s.cycle >= 1)
                model = self.node.control.model
                stream.cancel()
                np.testing.assert_array_equal(np.diag(model["q"]), list(q))
                np.testing.assert_array_equal(np.diag(model["r"]), r)

    def test_bad_weights_are_refused_and_the_running_goal_goes_on(self):
        running = self.stub.Execute(BALANCE, timeout=5.0)
        self.until(running, lambda s: s.cycle >= 1)
        control, goal, sent, stops = self.node.control, self.node.goal, len(self.rs.moves), len(self.stops_sent())
        for weights in (amb_control_pb2.AMBWeights(),  # every field is needed
                        amb_control_pb2.AMBWeights(q=[5] * 10, r=[50, 50, 50, 0], du_max=0.002, d_track_tol=0.001)):
            with self.subTest(weights=weights):
                details = self.assert_refused(grpc.StatusCode.INVALID_ARGUMENT, amb_control_pb2.AMBGoal(weights=weights))
                self.assertIn("weights", details)
        # the running goal keeps stepping, so only what a refusal must not do: stop or center the masses
        self.assertEqual(len(self.stops_sent()), stops)
        self.assertNotIn(mbc.D0_CENTER, [move[2] for move in self.rs.moves[sent:] if move[0] == "abs"])
        self.assertEqual(self.node.goal, goal)
        self.assertIs(self.node.control, control)
        refused_at = control.cycle
        self.until(running, lambda s: s.cycle > refused_at and s.state == amb_control_pb2.AMB_BALANCE)
        running.cancel()

    def test_bad_weights_are_refused_before_centering(self):
        self.rs.positions[1] = 0.005
        time.sleep(0.1)
        self.assert_refused(grpc.StatusCode.INVALID_ARGUMENT,
                            amb_control_pb2.AMBGoal(weights=amb_control_pb2.AMBWeights(q=[1] * 3)))
        self.assertEqual(self.rs.moves, [])

    def test_unknown_controller_is_refused(self):
        self.assert_refused(grpc.StatusCode.INVALID_ARGUMENT, amb_control_pb2.AMBGoal(controller=7))

    def test_setpoint_past_the_tilt_limit_is_refused(self):
        self.assert_refused(grpc.StatusCode.INVALID_ARGUMENT, amb_control_pb2.AMBGoal(roll=1.0))
        self.assert_refused(grpc.StatusCode.INVALID_ARGUMENT, amb_control_pb2.AMBGoal(pitch=float("nan")))

    def test_cancelled_stream_stops_the_masses(self):
        stream = self.stub.Execute(BALANCE, timeout=5.0)
        self.until(stream, lambda s: s.cycle >= 1)
        stream.cancel()
        time.sleep(0.2)
        self.assertEqual(self.node.state, amb_control_pb2.AMB_STOP)
        self.assertEqual(self.node.reason, "goal stream closed")
        self.assertEqual({move[1] for move in self.stops_sent()}, {1, 2, 3, 4})

    def test_mass_still_moving_keeps_its_target_and_the_goal_runs(self):
        stream = self.stub.Execute(BALANCE, timeout=5.0)
        self.until(stream, lambda s: s.cycle >= 1)
        self.rs.move_refusals = 1  # the next move: servo 1 is still moving
        status = self.until(stream, lambda s: s.cycle >= 2)
        self.assertEqual(list(status.busy), [1])
        self.assertEqual(status.state, amb_control_pb2.AMB_BALANCE)
        status = self.until(stream, lambda s: s.cycle >= 3)
        stream.cancel()
        self.assertEqual(list(status.busy), [])

    def test_servo_reply_lost_once_keeps_the_goal_running(self):
        stream = self.stub.Execute(BALANCE, timeout=5.0)
        self.until(stream, lambda s: s.cycle >= 1)
        self.rs.move_fails = 1  # the next move gets no answer
        status = self.until(stream, lambda s: s.cycle >= 2)
        self.assertEqual(list(status.busy), [1])
        status = self.until(stream, lambda s: s.cycle >= 3)
        stream.cancel()
        self.assertEqual(status.state, amb_control_pb2.AMB_BALANCE)

    def test_stop_command_stops_once_then_nothing(self):
        stream = self.stub.Execute(BALANCE, timeout=5.0)
        self.until(stream, lambda s: s.cycle >= 1)
        status = self.stub.Stop(amb_control_pb2.AMBStopRequest(), timeout=2.0)
        self.assertEqual((status.state, status.reason), (amb_control_pb2.AMB_STOP, "Stop command"))
        sent = len(self.rs.moves)
        time.sleep(0.5)  # more than one LQI step
        self.assertEqual(len(self.rs.moves), sent)
        self.assertEqual(len(self.stops_sent()), 8)  # relative and absolute stop per mass


class TestFaults(AMBNodeTestBase):
    def assert_fault_stops(self, make_fault, reason):
        stream = self.stub.Execute(BALANCE, timeout=5.0)
        self.until(stream, lambda s: s.cycle >= 1)
        make_fault()
        status = self.until(stream, lambda s: s.state == amb_control_pb2.AMB_STOP)
        self.assertIn(reason, status.reason)
        self.assertEqual({move[1] for move in self.stops_sent()}, {1, 2, 3, 4})

    def test_tilt_past_the_limit(self):
        self.assert_fault_stops(lambda: self.vn.angles.__setitem__(0, 0.9), "tilt")

    def test_servo_not_answering(self):
        self.assert_fault_stops(lambda: self.rs.answers.__setitem__(2, False), "mass 3: servo did not answer")

    def test_one_missed_servo_read_does_not_stop(self):
        stream = self.stub.Execute(BALANCE, timeout=5.0)
        self.until(stream, lambda s: s.cycle >= 1)
        self.rs.answers[2] = False
        time.sleep(0.15)
        self.rs.answers[2] = True
        status = self.until(stream, lambda s: s.cycle >= 3)
        stream.cancel()
        self.assertEqual(status.state, amb_control_pb2.AMB_BALANCE)

    def test_mass_off_the_rail(self):
        self.assert_fault_stops(lambda: self.rs.positions.__setitem__(0, 0.6), "mass 1 at 0.600 m")

    def test_goal_refused_while_a_fault_is_there(self):
        self.vn.angles[1] = -0.9
        time.sleep(0.1)
        self.assertIn("tilt", self.assert_refused(grpc.StatusCode.FAILED_PRECONDITION))


class TestStartupCancellationAndSourceAge(unittest.TestCase):
    def test_cancellation_during_start_does_not_leave_a_goal_running(self):
        node = mock.Mock()
        node.start_goal.return_value = 7
        context = mock.Mock()
        context.add_callback.return_value = False
        context.is_active.return_value = False
        self.assertEqual(list(AMBControlServicer(node).Execute(amb_control_pb2.AMBGoal(), context)), [])
        node.end_goal.assert_called_once_with(7)

    def test_failed_mass_keepalive_stops_or_refuses_the_goal(self):
        for starting in (True, False):
            with self.subTest(starting=starting):
                node = AMBControlNode.__new__(AMBControlNode)
                node.lock = threading.Lock()
                node.goal = 0
                node.state = amb_control_pb2.AMB_STOP if starting else amb_control_pb2.AMB_BALANCE
                node.d_good = [0.2] * 4
                node._fault = mock.Mock(return_value="")
                node.hardware = mock.Mock()
                error = grpc.RpcError()
                error.code = lambda: grpc.StatusCode.UNAVAILABLE
                error.details = lambda: "hardware away"
                node.hardware.MassKeepalive.side_effect = error
                if starting:
                    with self.assertRaises(amb_control_node.GoalRefused):
                        node.start_goal((0, 0))
                else:
                    node._step()
                self.assertEqual(node.state, amb_control_pb2.AMB_STOP)
                self.assertIn("MassKeepalive", node.reason)
                node.hardware.MassStop.assert_called_once()
                node.hardware.SetMassPosition.assert_not_called()

    def test_fresh_arrival_cannot_hide_an_old_or_future_device_read(self):
        node = AMBControlNode.__new__(AMBControlNode)
        node.d_good, node.nan_since = [0.2] * 4, {}
        messages = {"attitude": hardware_pb2.Attitude(q_w=1),
                    "masses": hardware_pb2.MassDistance(dist_one=0.2, dist_two=0.2,
                                                       dist_three=0.2, dist_four=0.2)}
        now = time.time_ns()
        for name in messages:
            for offset in (-10_000_000_000, 10_000_000_000):
                with self.subTest(topic=name, offset=offset):
                    for msg in messages.values():
                        msg.header.stamp.FromNanoseconds(now)
                    messages[name].header.stamp.FromNanoseconds(now + offset)
                    node.newest = {key: (msg, time.monotonic()) for key, msg in messages.items()}
                    self.assertIn(f"stale {name}", node._fault())
        for msg in messages.values():
            msg.header.stamp.FromNanoseconds(time.time_ns())
        self.assertEqual(node._fault(), "")


if __name__ == "__main__":
    unittest.main()
