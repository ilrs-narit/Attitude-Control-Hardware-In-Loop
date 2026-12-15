"""Tests for hil_interface/nodes/rw_control.py, no hardware: the real hardware
node and its gRPC server run on the fake drivers of test_hardware.py, the
RW control node connects to it like on the rig.

    python -m unittest tests/test_rw_control.py -v

The fake rig stands still at roll 0.1, pitch 0.2 rad, yaw 45 deg, z rate 90 deg/s,
wheels at 1000-4000 rpm, so every Hover goal needs more than the torque limit.
"""

import math
import os
import signal
import subprocess
import sys
import time
import unittest
from concurrent import futures
from unittest import mock

import grpc
import numpy as np
import quaternion

# the fakes of the hardware libraries and drivers, imported first
from tests.test_hardware import FakeRS, FakeRW, FakeVN  # isort: skip

from hil_interface.nodes import hardware as hardware_node

from hil_interface.nodes import rw_control as rw_control_node
from hil_interface.grpc_gen import hardware_pb2, hardware_pb2_grpc, rw_control_pb2, rw_control_pb2_grpc
from hil_interface.nodes.rw_control import LQR_WEIGHTS, MAX_TORQUE_NM, RWControlNode, RWControlServicer
from hil_interface.common import euler_to_quaternion

HOVER = rw_control_pb2.RWGoal(state=rw_control_pb2.RW_HOVER)


class RWNodeTestBase(unittest.TestCase):
    """Hardware node on fake drivers + RW control node + its gRPC server"""

    def setUp(self):
        self.vn, self.rs, self.rw = FakeVN(), FakeRS(), FakeRW()
        for name, fake in (("VNInterface", self.vn), ("RSInterface", self.rs), ("VESCInterface", self.rw)):
            patcher = mock.patch.object(hardware_node, name, return_value=fake)
            patcher.start()
            self.addCleanup(patcher.stop)
        print_patcher = mock.patch("builtins.print")  # the timers print when they stop
        print_patcher.start()
        self.addCleanup(print_patcher.stop)
        # 50 ms is the rig budget: a busy CI runner can miss it once and stop the goal
        timeout_patcher = mock.patch.object(rw_control_node, "TORQUE_TIMEOUT", 1.0)
        timeout_patcher.start()
        self.addCleanup(timeout_patcher.stop)

        hw = hardware_node.InterfaceNode()
        self.addCleanup(hw.close)
        hw_server = grpc.server(futures.ThreadPoolExecutor(max_workers=8))
        hardware_pb2_grpc.add_HardwareServiceServicer_to_server(hardware_node.HardwareServicer(hw), hw_server)
        hw_port = hw_server.add_insecure_port("localhost:0")
        hw_server.start()
        self.addCleanup(hw_server.stop, None)

        self.node = RWControlNode(f"localhost:{hw_port}")
        self.addCleanup(self.node.close)
        server = grpc.server(futures.ThreadPoolExecutor(max_workers=8), options=rw_control_node.SERVER_OPTIONS)
        rw_control_pb2_grpc.add_RWControlServiceServicer_to_server(RWControlServicer(self.node), server)
        port = server.add_insecure_port("localhost:0")
        server.start()
        self.addCleanup(server.stop, None)
        self.host = f"localhost:{port}"
        channel = grpc.insecure_channel(self.host)
        self.addCleanup(channel.close)
        self.stub = rw_control_pb2_grpc.RWControlServiceStub(channel)

        deadline = time.time() + 2.0
        # both hardware streams connected, and the VESC thread read once: the
        # hardware node publishes NaN rpm before that, a goal would be refused
        while None in self.node.newest.values() or math.isnan(self.node.newest["rwtele"][0].motors[0].rpm):
            self.assertLess(time.time(), deadline, "no data from the hardware node")
            time.sleep(0.01)

    def execute(self, goal, count):
        """Starts goal and takes count statuses

        Returns:
            tuple: (the stream, the statuses)
        """
        stream = self.stub.Execute(goal, timeout=5.0)
        statuses = []
        for _ in range(count):
            try:
                statuses.append(next(stream))
            except StopIteration:  # the goal stopped early: say why, not a bare StopIteration
                reason = statuses[-1].reason if statuses else "no status at all"
                self.fail(f"goal ended after {len(statuses)} of {count} statuses: {reason}")
        return stream, statuses

    def torques_after(self, seconds):
        """Wheel torques sent from now for seconds s"""
        start = len(self.rw.torques)
        time.sleep(seconds)
        return self.rw.torques[start:]


class TestGoals(RWNodeTestBase):
    def test_hover_keeps_every_wheel_within_the_limit(self):
        stream, statuses = self.execute(HOVER, 20)
        stream.cancel()
        self.assertEqual({s.state for s in statuses}, {rw_control_pb2.RW_HOVER})
        wheel = [abs(t) for torques in self.rw.torques for t in torques]
        self.assertLessEqual(max(wheel), MAX_TORQUE_NM)  # no tolerance, the hardware node has none
        self.assertAlmostEqual(max(wheel), MAX_TORQUE_NM)  # the fake rig needs more, so scaled to the limit

    def test_hover_goes_to_zero_on_every_axis(self):
        # the fake rig is at yaw 45 deg: Hover drives yaw back to 0 too
        stream, _ = self.execute(HOVER, 5)
        stream.cancel()
        expected = euler_to_quaternion(0.0, 0.0, 0.0)
        self.assertAlmostEqual(abs((self.node.q_d.conjugate() * expected).w), 1.0)

    def test_every_wheel_gets_torque(self):
        stream, _ = self.execute(HOVER, 20)
        stream.cancel()
        for k in range(4):
            self.assertTrue(any(abs(torques[k]) > 0 for torques in self.rw.torques), f"wheel {k + 1}")

    def test_a_wheel_left_out_gets_no_torque(self):
        # WHEELS = (1, 3, 4): wheel 2 gets 0, the other 3 still make the body torque
        control = self.node.control
        control.use_wheels((1, 3, 4))
        self.addCleanup(control.use_wheels, (1, 2, 3, 4))
        for body in np.eye(3) * 0.01:
            wheels = control._inverse_torque_map(*body)
            self.assertEqual(wheels[1], 0.0)
            np.testing.assert_allclose(control._map_matrix @ wheels, body, atol=1e-12)

    def test_cancelled_stream_stops_the_wheels(self):
        stream, _ = self.execute(HOVER, 5)
        stream.cancel()
        time.sleep(0.1)
        self.assertEqual(self.node.state, rw_control_pb2.RW_STOP)
        self.assertEqual(self.node.reason, "goal stream closed")
        self.assertEqual(self.rw.torques[-1], (0.0, 0.0, 0.0, 0.0))

    def test_stop_sends_zero_once_then_nothing(self):
        stream, _ = self.execute(HOVER, 5)
        status = self.stub.Stop(rw_control_pb2.RWStopRequest(), timeout=1.0)
        self.assertEqual(status.state, rw_control_pb2.RW_STOP)
        self.assertEqual(status.reason, "Stop command")
        last = list(stream)[-1]  # the stream ends with the Stop status
        self.assertEqual(last.state, rw_control_pb2.RW_STOP)
        self.assertEqual(self.rw.torques[-1], (0.0, 0.0, 0.0, 0.0))
        self.assertEqual(self.torques_after(0.1), [])  # no torque while stopped, the UI may set its own

    def test_new_goal_replaces_the_old_one_without_stopping(self):
        first, old = self.execute(HOVER, 5)
        moveto = rw_control_pb2.RWGoal(state=rw_control_pb2.RW_MOVETO, yaw=0.5)
        second, statuses = self.execute(moveto, 5)
        rest = list(first)  # the old stream ends, maybe after statuses already on the way
        self.assertEqual({(s.goal, s.state) for s in rest} - {(old[0].goal, rw_control_pb2.RW_HOVER)}, set())
        time.sleep(0.05)
        self.assertEqual(self.node.state, rw_control_pb2.RW_MOVETO)
        self.assertNotEqual(self.torques_after(0.05)[-1], (0.0, 0.0, 0.0, 0.0))
        self.assertEqual({s.goal for s in statuses}, {statuses[0].goal})
        second.cancel()

    def test_moveto_at_the_current_attitude_ends_holding(self):
        self.vn.rates = [0.0, 0.0, 9.9]
        self.rs.yaw_rate_deg = 0.0
        here = rw_control_pb2.RWGoal(state=rw_control_pb2.RW_MOVETO, roll=0.1, pitch=0.2, yaw=math.pi / 4)
        with mock.patch.object(rw_control_node, "SETTLE_TIME", 0.05):
            stream, statuses = self.execute(here, 40)
        stream.cancel()
        self.assertFalse(statuses[0].holding)
        self.assertTrue(statuses[-1].holding)

    def test_stop_and_nan_goals_are_refused(self):
        for goal in (rw_control_pb2.RWGoal(state=rw_control_pb2.RW_STOP),
                     rw_control_pb2.RWGoal(state=rw_control_pb2.RW_MOVETO, roll=math.nan)):
            with self.assertRaises(grpc.RpcError) as caught:
                self.execute(goal, 1)
            self.assertEqual(caught.exception.code(), grpc.StatusCode.INVALID_ARGUMENT)
        self.assertEqual(self.rw.torques, [])

    def test_manual_sends_the_4_torques_as_they_are(self):
        manual = rw_control_pb2.RWGoal(state=rw_control_pb2.RW_MANUAL, torque_motor1=MAX_TORQUE_NM,
                                       torque_motor2=-0.02, torque_motor3=0.0, torque_motor4=0.01)
        stream, statuses = self.execute(manual, 10)
        stream.cancel()
        self.assertEqual({s.state for s in statuses}, {rw_control_pb2.RW_MANUAL})
        self.assertIn((MAX_TORQUE_NM, -0.02, 0.0, 0.01), self.rw.torques)
        self.assertNotEqual(statuses[-1].torque_x, 0.0)

    def test_manual_over_the_limit_or_nan_is_refused(self):
        for torque in (MAX_TORQUE_NM + 0.001, math.nan):
            with self.assertRaises(grpc.RpcError) as caught:
                self.execute(rw_control_pb2.RWGoal(state=rw_control_pb2.RW_MANUAL, torque_motor3=torque), 1)
            self.assertEqual(caught.exception.code(), grpc.StatusCode.INVALID_ARGUMENT)
        self.assertEqual(self.rw.torques, [])

    def test_pd_gains_must_be_above_zero(self):
        gains = rw_control_pb2.PDGains(wn_x=1, wn_y=1, wn_z=1, zeta_x=1, zeta_y=1, zeta_z=0)
        with self.assertRaises(grpc.RpcError) as caught:
            self.stub.SetPDGains(gains, timeout=1.0)
        self.assertEqual(caught.exception.code(), grpc.StatusCode.INVALID_ARGUMENT)
        gains.zeta_z = 1
        self.assertEqual(self.stub.SetPDGains(gains, timeout=1.0), gains)

    def test_status_has_the_wheel_torques_sent(self):
        stream, statuses = self.execute(HOVER, 10)
        stream.cancel()
        sent = {tuple(torques) for torques in self.rw.torques}
        self.assertIn(tuple(statuses[-1].wheel_torques), sent)
        self.assertTrue(any(abs(t) > 0 for t in statuses[-1].wheel_torques))
        status = self.stub.Stop(rw_control_pb2.RWStopRequest(), timeout=1.0)
        self.assertEqual(list(status.wheel_torques), [0.0] * 4)

    def test_status_has_the_body_torque_of_the_measured_wheel_torques(self):
        stream = self.stub.SubscribeStatus(rw_control_pb2.RWStatusRequest(), timeout=3.0)
        self.addCleanup(stream.cancel)
        status = next(s for s in stream if len(s.measured_torque) == 3)
        wheels = [0.01, 0.02, 0.03, 0.04]  # FakeRW: Km x motor current of wheels 1-4
        np.testing.assert_allclose(status.measured_torque, -self.node.control._map_matrix @ wheels)

    def test_goal_without_a_controller_runs_the_pd(self):
        stream, statuses = self.execute(HOVER, 5)
        stream.cancel()
        self.assertEqual({s.controller for s in statuses}, {rw_control_pb2.RW_PD})

    def test_lqr_hover_turns_the_body_toward_the_goal(self):
        # the fake rig is at yaw 45 deg, the goal is 0: the body torque about z is negative
        lqr = rw_control_pb2.RWGoal(state=rw_control_pb2.RW_HOVER, controller=rw_control_pb2.RW_LQR)
        stream, statuses = self.execute(lqr, 20)
        stream.cancel()
        self.assertEqual({s.controller for s in statuses}, {rw_control_pb2.RW_LQR})
        self.assertLess(statuses[-1].torque_z, 0)
        wheel = [abs(t) for torques in self.rw.torques for t in torques]
        self.assertLessEqual(max(wheel), MAX_TORQUE_NM)
        # the same direction as the PD
        pd_u = self.node.control.PD_controller(*self._state(), [0.0] * 3)
        lqr_u = self.node.control.LQR_controller(*self._state(), [0.0] * 3, self.node.lqr_gain)
        pd_body, lqr_body = -self.node.control._map_matrix @ pd_u, -self.node.control._map_matrix @ lqr_u
        self.assertGreater(pd_body @ lqr_body, 0)

    def _state(self):
        """(q_c, w_c, q_d) of the fake rig now, goal 0"""
        att = self.node.newest["attitude"][0]
        return (quaternion.quaternion(att.q_w, att.q_x, att.q_y, att.q_z), [att.x_rate, att.y_rate, att.z_rate],
                euler_to_quaternion(0.0, 0.0, 0.0))

    def test_lqr_weights_must_be_above_zero(self):
        weights = rw_control_pb2.LQRWeights(q_att_x=1, q_att_y=1, q_att_z=1, q_rate_x=1, q_rate_y=1, q_rate_z=1, r=0)
        with self.assertRaises(grpc.RpcError) as caught:
            self.stub.SetLQRWeights(weights, timeout=1.0)
        self.assertEqual(caught.exception.code(), grpc.StatusCode.INVALID_ARGUMENT)
        self.assertEqual(self.node.lqr_weights, LQR_WEIGHTS)

    def test_new_lqr_weights_change_the_gain(self):
        before = self.node.lqr_gain.copy()
        weights = rw_control_pb2.LQRWeights(q_att_x=1000, q_att_y=1000, q_att_z=1000,
                                            q_rate_x=10, q_rate_y=10, q_rate_z=10, r=100)
        self.assertEqual(self.stub.SetLQRWeights(weights, timeout=1.0), weights)
        self.assertEqual(self.node.lqr_weights, (1000, 1000, 1000, 10, 10, 10, 100))
        self.assertGreater(np.abs(self.node.lqr_gain).max(), np.abs(before).max())  # more Q, larger gain


class TestFaults(RWNodeTestBase):
    def assert_fault_stops(self, make_fault, reason, goal=HOVER):
        stream, _ = self.execute(goal, 5)
        make_fault()
        last = list(stream)[-1]
        self.assertEqual(last.state, rw_control_pb2.RW_STOP)
        self.assertIn(reason, last.reason)
        self.assertEqual(self.rw.torques[-1], (0.0, 0.0, 0.0, 0.0))

    def test_wheel_at_7000_rpm(self):
        self.assert_fault_stops(lambda: self.rw.feedback_values[1].update(rpm=-7000.0), "wheel 2 at -7000 rpm")

    def test_wheel_at_7000_rpm_stops_manual_too(self):
        manual = rw_control_pb2.RWGoal(state=rw_control_pb2.RW_MANUAL, torque_motor2=MAX_TORQUE_NM)
        self.assert_fault_stops(lambda: self.rw.feedback_values[1].update(rpm=7000.0), "wheel 2 at 7000 rpm", manual)

    def test_vesc_not_answering(self):
        self.assert_fault_stops(lambda: self.rw.feedback_values.__setitem__(2, None), "wheel 3: VESC did not answer")

    def test_tilt_past_the_limit(self):
        self.assert_fault_stops(lambda: self.vn.angles.__setitem__(1, math.radians(31)), "tilt")

    def test_frozen_client_stops_the_wheels(self):
        """A client that stops answering without closing, like a lost WiFi
        link: SIGSTOP freezes it, the kernel still keeps its TCP connection"""
        client = subprocess.Popen([sys.executable, "-c", f"""
import grpc
from hil_interface.grpc_gen import rw_control_pb2, rw_control_pb2_grpc
stub = rw_control_pb2_grpc.RWControlServiceStub(grpc.insecure_channel("{self.host}"))
for status in stub.Execute(rw_control_pb2.RWGoal(state=rw_control_pb2.RW_HOVER)):
    pass
"""], env={**os.environ, "PYTHONPATH": os.pathsep.join(sys.path)})
        self.addCleanup(client.wait)
        self.addCleanup(client.kill)
        deadline = time.time() + 5.0
        while self.node.state != rw_control_pb2.RW_HOVER:
            self.assertLess(time.time(), deadline, "the client did not start its goal")
            time.sleep(0.05)
        os.kill(client.pid, signal.SIGSTOP)
        frozen = time.time()
        while self.node.state != rw_control_pb2.RW_STOP:
            self.assertLess(time.time() - frozen, 4.0, "the goal kept running for a frozen client")
            time.sleep(0.05)
        with self.node.lock:  # _stop sets STOP, then sends 0 Nm under the lock: wait for it
            pass
        self.assertEqual(self.node.reason, "goal stream closed")
        self.assertEqual(self.rw.torques[-1], (0.0, 0.0, 0.0, 0.0))

    def test_goal_refused_while_a_fault_is_there(self):
        self.vn.angles[0] = math.radians(40)
        time.sleep(0.05)
        with self.assertRaises(grpc.RpcError) as caught:
            self.execute(HOVER, 1)
        self.assertEqual(caught.exception.code(), grpc.StatusCode.FAILED_PRECONDITION)
        self.assertEqual(self.rw.torques, [])


class FakeSolver:
    """Stands in for NonlinearSolver: a set torque, its measurement time and solve timing"""

    def __init__(self):
        self.wheel_inertia = 3e-3
        self.u = np.full(4, 0.01)
        self.measured = time.monotonic()
        self.timing_value = (0.05, False, 0)

    def reset(self):
        self.started = time.monotonic()

    def submit(self, *args):
        pass

    def latest(self):
        return (self.u, self.measured), "", self.started

    def timing(self):
        return self.timing_value


class TestNonlinearSolverTiming(RWNodeTestBase):
    """A late SDRE / NMPC solve is a warning in the status, only
    SOLVER_SAFETY_TIMEOUT without a converged torque stops the goal"""

    def setUp(self):
        super().setUp()
        self.solver = FakeSolver()
        self.node.prepared[rw_control_node.NMPC] = self.solver
        self.goal = rw_control_pb2.RWGoal(state=rw_control_pb2.RW_HOVER, controller=rw_control_pb2.RW_NMPC)

    def test_late_solve_holds_the_last_torque_and_reports_the_overrun(self):
        self.solver.timing_value = (0.25, True, 3)
        self.solver.measured = time.monotonic() - 1.0  # past the old 0.35 s stop, under the 2 s safety stop
        stream, statuses = self.execute(self.goal, 10)
        stream.cancel()
        last = statuses[-1]
        self.assertEqual(last.state, rw_control_pb2.RW_HOVER)
        self.assertAlmostEqual(last.solve_time, 0.25)
        self.assertTrue(last.solver_overrun)
        self.assertEqual(last.solver_overruns, 3)
        np.testing.assert_allclose(last.wheel_torques, self.solver.u)

    def test_no_converged_torque_for_2_s_is_a_safety_stop(self):
        stream, _ = self.execute(self.goal, 5)
        self.solver.measured = time.monotonic() - rw_control_node.SOLVER_SAFETY_TIMEOUT - 0.1
        last = list(stream)[-1]
        self.assertEqual(last.state, rw_control_pb2.RW_STOP)
        self.assertIn("safety stop", last.reason)
        self.assertEqual(self.rw.torques[-1], (0.0, 0.0, 0.0, 0.0))

    def test_other_controllers_report_no_solve_time(self):
        stream, statuses = self.execute(HOVER, 3)
        stream.cancel()
        self.assertEqual(statuses[-1].solve_time, 0.0)
        self.assertFalse(statuses[-1].solver_overrun)


class TestNonlinearSolverThread(unittest.TestCase):
    """The solver thread times every solve, no solver process: _exchange is faked"""

    def make_solver(self, solve_seconds):
        solver = object.__new__(rw_control_node.NonlinearSolver)
        solver.kind = rw_control_node.NMPC
        solver.lock, solver.wake = rw_control_node.threading.Lock(), rw_control_node.threading.Event()
        solver.job = solver.pending = solver.result = None
        solver.error = solver.failure = ""
        solver.generation, solver.started = 0, time.monotonic()
        solver.solve_time, solver.solving_since, solver.overruns = 0.0, None, 0
        solver.running = True

        def exchange(request):
            time.sleep(solve_seconds)
            return ("ok", np.full(4, 0.02))
        solver._exchange = exchange
        solver._end_process = lambda: None
        solver.thread = rw_control_node.threading.Thread(target=solver._run, daemon=True)
        solver.thread.start()
        self.addCleanup(solver.close)
        return solver

    def solve_once(self, solver):
        solver.submit(quaternion.one, [0.0] * 3, quaternion.one, np.zeros(4))
        deadline = time.time() + 2.0
        while solver.latest()[0] is None:
            self.assertLess(time.time(), deadline, "no solve")
            time.sleep(0.01)

    def test_slow_solve_is_an_overrun_and_its_torque_is_kept(self):
        solver = self.make_solver(rw_control_node.SOLVER_PERIOD + 0.05)
        solver.submit(quaternion.one, [0.0] * 3, quaternion.one, np.zeros(4))
        time.sleep(rw_control_node.SOLVER_PERIOD + 0.03)
        self.assertTrue(solver.timing()[1], "a solve in progress past the period is an overrun already")
        self.solve_once(solver)
        solve_time, overrun, overruns = solver.timing()
        self.assertGreater(solve_time, rw_control_node.SOLVER_PERIOD)
        self.assertTrue(overrun)
        self.assertEqual(overruns, 1)
        np.testing.assert_allclose(solver.latest()[0][0], 0.02)

    def test_fast_solve_is_no_overrun_and_a_new_goal_clears_the_count(self):
        solver = self.make_solver(0.01)
        self.solve_once(solver)
        solve_time, overrun, overruns = solver.timing()
        self.assertLess(solve_time, rw_control_node.SOLVER_PERIOD)
        self.assertFalse(overrun)
        self.assertEqual(overruns, 0)
        solver.overruns = 4
        solver.reset()
        self.assertEqual(solver.timing(), (0.0, False, 0))


class TestStartupCancellationAndSourceAge(unittest.TestCase):
    def test_cancellation_during_start_does_not_leave_a_goal_running(self):
        node = mock.Mock()
        node.start_goal.return_value = 7
        context = mock.Mock()
        context.add_callback.return_value = False
        context.is_active.return_value = False
        self.assertEqual(list(RWControlServicer(node).Execute(rw_control_pb2.RWGoal(state=rw_control_pb2.RW_MANUAL), context)), [])
        node.end_goal.assert_called_once_with(7)

    def test_fresh_arrival_cannot_hide_an_old_or_future_device_read(self):
        node = RWControlNode.__new__(RWControlNode)
        messages = {"attitude": hardware_pb2.Attitude(q_w=1),
                    "rwtele": hardware_pb2.RWTele(motors=[
                        hardware_pb2.RWMotor(motor_id=k, rpm=1000) for k in range(1, 5)])}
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
