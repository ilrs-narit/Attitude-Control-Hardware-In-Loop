"""Tests for hil_interface/ui/app.py: RWClient and AMBClient, the parts of
the window that talk to the control nodes, against the real control nodes and
hardware node on the fake drivers of test_hardware.py. The window needs a display,
see --mock.

    python -m unittest tests/test_ui.py -v

The window on the real hardware node and control nodes, all in this process
on the fake drivers, no hardware and no running node needed. The fake rig
sways by itself, Hover, Moveto and Balance run the real controllers on it:
    python tests/test_ui.py --mock
"""

import math
import queue
import sys
import tempfile
import threading
import time
import unittest
from unittest import mock
from concurrent import futures

import grpc

from tests.test_hardware import start_mock_node  # isort: skip
from tests.test_rw_control import HOVER, RWNodeTestBase  # isort: skip
from tests.test_amb_control import AMBNodeTestBase  # isort: skip

from hil_interface.nodes import amb_control as amb_control_node

from hil_interface.nodes import rw_control as rw_control_node
from hil_interface.grpc_gen import amb_control_pb2, amb_control_pb2_grpc, hardware_pb2, rw_control_pb2, rw_control_pb2_grpc
from hil_interface.ui.app import AMBClient, RWClient, UINode
from hil_interface.ui.recorder import Recorder


class TestManualMassCommands(unittest.TestCase):
    def setUp(self):
        self.ui = UINode.__new__(UINode)
        self.ui.stub, self.ui.amb = mock.Mock(), mock.Mock()
        self.ui.amb.snapshot.return_value = (amb_control_pb2.AMBStatus(), 0, None)
        self.results = []
        self.ui._in_thread = lambda text, run: self.results.append(run())

    def test_every_manual_command_waits_for_amb_stop(self):
        for method in ("SetMassPosition", "SetMassRelative", "MassGoHome", "MassStop"):
            with self.subTest(method=method):
                calls = []
                self.ui.amb.stop.side_effect = lambda **kwargs: calls.append("AMB Stop")
                getattr(self.ui.stub, method).side_effect = lambda *args, **kwargs: calls.append("hardware")
                self.ui._command("manual", method, object())
                self.assertEqual(calls, ["AMB Stop", "hardware"])

    def test_moves_are_refused_if_amb_stop_failed_but_stop_is_still_attempted(self):
        error = grpc.RpcError()
        error.code = lambda: grpc.StatusCode.UNAVAILABLE
        self.ui.amb.stop.side_effect = error
        for method in ("SetMassPosition", "SetMassRelative", "MassGoHome"):
            self.ui._command("manual", method, object())
            getattr(self.ui.stub, method).assert_not_called()
            self.assertIn("refused", self.results[-1])
        self.ui._command("stop", "MassStop", object())
        self.ui.stub.MassStop.assert_called_once()
        self.assertIn("AMB Stop: UNAVAILABLE", self.results[-1])

    def test_moves_are_refused_if_amb_could_not_stop_the_hardware(self):
        self.ui.amb.snapshot.return_value = (amb_control_pb2.AMBStatus(reason="Stop command, MassStop failed"), 0, None)
        self.ui._command("move", "SetMassPosition", object())
        self.ui.stub.SetMassPosition.assert_not_called()
        self.assertIn("refused", self.results[-1])

    def test_stop_all_sends_hardware_stop_without_waiting_for_amb(self):
        self.ui._command("STOP ALL", "MassStop", object(), stop_amb=False)
        self.ui.stub.MassStop.assert_called_once()
        self.ui.amb.stop.assert_not_called()

    def test_checked_stop_propagates_failure_after_cancelling_goal(self):
        client = AMBClient.__new__(AMBClient)
        client.stub, client.stop_request, client.cancel = mock.Mock(), object(), mock.Mock()
        client.stub.Stop.side_effect = grpc.RpcError()
        with self.assertRaises(grpc.RpcError):
            client.stop(raise_on_error=True)
        client.cancel.assert_called_once()

    def test_shutdown_stops_manual_mass_moves_and_cleans_up_after_errors(self):
        for stop_fails in (False, True):
            with self.subTest(stop_fails=stop_fails):
                ui = UINode.__new__(UINode)
                ui.running, ui.streams = True, {}
                ui.timer, ui.recorder, ui.rw, ui.amb, ui.stub, ui.channel = [mock.Mock() for _ in range(6)]
                ui.recorder.stop.side_effect = OSError(28, "No space left on device")
                if stop_fails:
                    error = grpc.RpcError()
                    error.code = lambda: grpc.StatusCode.UNAVAILABLE
                    ui.stub.MassStop.side_effect = error
                with mock.patch("builtins.print"):
                    ui._shutdown()
                ui.stub.MassStop.assert_called_once_with(hardware_pb2.MassStopCommand(), timeout=2.0)
                ui.rw.close.assert_called_once()
                ui.amb.close.assert_called_once()
                ui.channel.close.assert_called_once()


class TestTopBarBalance(unittest.TestCase):
    def test_balance_from_the_top_bar_switches_amb_on_and_sends_the_goal(self):
        ui = UINode.__new__(UINode)
        ui.active, ui.amb, ui.status = {"RW"}, mock.Mock(), mock.Mock()
        ui._show_mode = mock.Mock()
        ui.amb_spins = [mock.Mock(**{"value.return_value": 1.0}), mock.Mock(**{"value.return_value": -2.0})]
        ui.amb_lqi = mock.Mock(**{"isChecked.return_value": False})
        ui.amb_post_balance = mock.Mock(**{"isChecked.return_value": False})
        ui.amb_q_spins = [mock.Mock(**{"value.return_value": float(k)}) for k in range(11, 21)]
        ui.amb_r_spins = [mock.Mock(**{"value.return_value": float(k)}) for k in range(51, 55)]
        ui.amb_du_max = mock.Mock(**{"value.return_value": 2.0})  # mm
        ui.amb_track_tol = mock.Mock(**{"value.return_value": 1.5})
        ui.on_balance_now()
        self.assertEqual(ui.active, {"RW", "AMB"})  # RW keeps running
        ui._show_mode.assert_called_once()
        goal = ui.amb.execute.call_args.args[0]
        self.assertAlmostEqual(goal.roll, math.radians(1.0))
        self.assertAlmostEqual(goal.pitch, math.radians(-2.0))
        self.assertEqual(goal.controller, amb_control_pb2.AMB_MPC)
        self.assertEqual(list(goal.weights.q), list(range(11, 21)))
        self.assertEqual(list(goal.weights.r), [51, 52, 53, 54])
        self.assertAlmostEqual(goal.weights.du_max, 0.002)  # m
        self.assertAlmostEqual(goal.weights.d_track_tol, 0.0015)

    def test_lqi_and_xy_pre_balanced_send_no_weights(self):
        for lqi, post in ((True, False), (False, True)):
            with self.subTest(lqi=lqi, post=post):
                ui = UINode.__new__(UINode)
                ui.amb, ui.status = mock.Mock(), mock.Mock()
                ui.amb_spins = [mock.Mock(**{"value.return_value": 0.0})] * 2
                ui.amb_lqi = mock.Mock(**{"isChecked.return_value": lqi})
                ui.amb_post_balance = mock.Mock(**{"isChecked.return_value": post})
                ui.on_balance()
                goal = ui.amb.execute.call_args.args[0]
                self.assertFalse(goal.HasField("weights"))
                self.assertEqual(goal.post_balance, post)


class TestRecordingFailure(unittest.TestCase):
    def test_disk_full_stops_recording_but_attitude_listener_keeps_receiving(self):
        ui = UINode.__new__(UINode)
        ui.running, ui.lock = True, threading.Lock()
        ui.streams, ui.latest, ui.counts, ui.errors = {}, {}, {"attitude": 0}, {}
        ui.results, ui.recorder, ui.stub = queue.Queue(), Recorder(), mock.Mock()
        with tempfile.TemporaryDirectory() as directory:
            ui.recorder.start([], directory)
            ui._record = mock.Mock(side_effect=OSError(28, "No space left on device"))

            def messages():
                yield hardware_pb2.Attitude(yaw=1)
                ui.running = False
                yield hardware_pb2.Attitude(yaw=2)

            ui.stub.SubscribeAttitude.return_value = messages()
            with mock.patch("hil_interface.ui.app.time.sleep"):
                ui._listen("attitude")
            self.assertFalse(ui.recorder.recording)
            self.assertEqual(ui.counts["attitude"], 2)
            self.assertEqual(ui.latest["attitude"][1].yaw, 2)
            self.assertIsNone(ui.errors["attitude"])
            self.assertIn("No space left on device", ui.results.get_nowait())
            ui._record.assert_called_once()


class TestRWClient(RWNodeTestBase):
    def setUp(self):
        super().setUp()
        self.client = RWClient(self.host)
        self.addCleanup(self.client.close)

    def wait_for(self, check, what):
        deadline = time.time() + 2.0
        while not check(*self.client.snapshot()):
            self.assertLess(time.time(), deadline, what)
            time.sleep(0.01)

    def test_hover_streams_its_status(self):
        self.client.execute(HOVER)
        self.wait_for(lambda status, age, error: status and status.state == rw_control_pb2.RW_HOVER, "no status")
        _, age, error = self.client.snapshot()
        self.assertLess(age, 0.1)
        self.assertIsNone(error)

    def test_stop_ends_the_goal(self):
        self.client.execute(HOVER)
        self.wait_for(lambda status, age, error: status, "no status")
        self.assertEqual(self.client.stop(), "RW Stop: wheel torques 0")
        status, _, error = self.client.snapshot()
        self.assertEqual((status.state, status.reason), (rw_control_pb2.RW_STOP, "Stop command"))
        self.assertIsNone(error)
        self.assertEqual(self.rw.torques[-1], (0.0, 0.0, 0.0, 0.0))

    def test_close_stops_the_wheels(self):
        self.client.execute(HOVER)
        self.wait_for(lambda status, age, error: status, "no status")
        self.client.close()
        # the node notices the closed stream asynchronously, sets Stop, then sends 0 Nm; CI can be slow
        deadline = time.monotonic() + 2
        while ((self.node.state, self.rw.torques[-1]) != (rw_control_pb2.RW_STOP, (0.0, 0.0, 0.0, 0.0))
               and time.monotonic() < deadline):
            time.sleep(0.01)
        self.assertEqual((self.node.state, self.node.reason), (rw_control_pb2.RW_STOP, "goal stream closed"))
        self.assertEqual(self.rw.torques[-1], (0.0, 0.0, 0.0, 0.0))

    def test_new_goal_takes_over_without_stopping_the_wheels(self):
        self.client.execute(HOVER)
        self.wait_for(lambda status, age, error: status, "no status")
        self.client.execute(rw_control_pb2.RWGoal(state=rw_control_pb2.RW_MOVETO, yaw=0.5))
        self.wait_for(lambda status, age, error: status.state == rw_control_pb2.RW_MOVETO, "no Moveto status")
        time.sleep(0.05)
        self.assertNotIn((0.0, 0.0, 0.0, 0.0), self.rw.torques)  # never stopped in between
        self.assertEqual(self.node.state, rw_control_pb2.RW_MOVETO)

    def test_refused_goal_shows_why(self):
        self.vn.angles[0] = math.radians(40)
        time.sleep(0.05)
        self.client.execute(HOVER)
        self.wait_for(lambda status, age, error: error, "no error")
        self.assertIn("FAILED_PRECONDITION", self.client.snapshot()[2])
        self.assertEqual(self.rw.torques, [])

    def test_bad_gains_are_refused(self):
        gains = rw_control_pb2.PDGains(wn_x=1, wn_y=1, wn_z=1, zeta_x=1, zeta_y=1, zeta_z=0)
        self.assertIn("refused, INVALID_ARGUMENT", self.client.set_gains(gains))
        gains.zeta_z = 1
        self.assertEqual(self.client.set_gains(gains), "PD gains set")

    def test_bad_lqr_weights_are_refused(self):
        weights = rw_control_pb2.LQRWeights(q_att_x=1, q_att_y=1, q_att_z=1, q_rate_x=1, q_rate_y=1, q_rate_z=1)
        self.assertIn("refused, INVALID_ARGUMENT", self.client.set_lqr_weights(weights))  # r unset: 0
        weights.r = 1
        self.assertEqual(self.client.set_lqr_weights(weights), "LQR weights set")


class TestAMBClient(AMBNodeTestBase):
    def setUp(self):
        super().setUp()
        self.client = AMBClient(self.host)
        self.addCleanup(self.client.close)

    def wait_status(self, check, timeout=3.0):
        deadline = time.time() + timeout
        while time.time() < deadline:
            status = self.client.snapshot()[0]
            if status is not None and check(status):
                return status
            time.sleep(0.02)
        self.fail(f"no such status, last {self.client.snapshot()}")

    def test_balance_streams_its_status(self):
        self.client.execute(amb_control_pb2.AMBGoal())
        status = self.wait_status(lambda s: s.cycle >= 1)
        self.assertEqual(status.state, amb_control_pb2.AMB_BALANCE)
        self.assertEqual(len(status.targets), 4)

    def test_stop_stops_the_masses(self):
        self.client.execute(amb_control_pb2.AMBGoal())
        self.wait_status(lambda s: s.state == amb_control_pb2.AMB_BALANCE)
        self.assertEqual(self.client.stop(), "AMB Stop: masses stopped")
        self.assertEqual(self.client.snapshot()[0].state, amb_control_pb2.AMB_STOP)

    def test_refusal_shows_in_the_snapshot(self):
        self.vn.angles[0] = 0.9  # tilt past the limit
        time.sleep(0.1)
        self.client.execute(amb_control_pb2.AMBGoal())
        deadline = time.time() + 2.0
        while self.client.snapshot()[2] is None:
            self.assertLess(time.time(), deadline)
            time.sleep(0.02)
        self.assertIn("FAILED_PRECONDITION", self.client.snapshot()[2])


def serve(servicer_adder, servicer):
    """A gRPC server on any free port for one control node

    Returns:
        tuple: (server, host)
    """
    server = grpc.server(futures.ThreadPoolExecutor(max_workers=8), options=rw_control_node.SERVER_OPTIONS)
    servicer_adder(servicer, server)
    port = server.add_insecure_port("localhost:0")
    server.start()
    return server, f"localhost:{port}"


def run_mock():
    """The window on the hardware node and the control nodes, all on the fake drivers"""
    hw_node, hw_server, hw_host = start_mock_node()
    rw_node = rw_control_node.RWControlNode(hw_host)
    amb_node = amb_control_node.AMBControlNode(hw_host)
    rw_server, rw_host = serve(rw_control_pb2_grpc.add_RWControlServiceServicer_to_server,
                               rw_control_node.RWControlServicer(rw_node))
    amb_server, amb_host = serve(amb_control_pb2_grpc.add_AMBControlServiceServicer_to_server,
                                 amb_control_node.AMBControlServicer(amb_node))
    try:
        UINode(hw_host, rw_host, amb_host, "HIL rig (mock)").run()
    finally:
        for server, node in ((amb_server, amb_node), (rw_server, rw_node)):
            server.stop(0.5)
            node.close()
        hw_server.stop(0.5)
        hw_node.close()


if __name__ == "__main__":
    if "--mock" in sys.argv:
        run_mock()
    else:
        unittest.main(verbosity=2)
