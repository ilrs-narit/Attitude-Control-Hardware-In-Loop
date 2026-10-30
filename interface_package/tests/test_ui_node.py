"""Tests for hil_interface/ui_node.py: RWClient, the part of the window that
talks to the RW control node, against the real RW control node and hardware
node on the fake drivers of test_hardware_node.py. The window needs a display,
see --mock.

    python -m unittest tests/test_ui_node.py -v

The window on the real hardware node and RW control node, both in this
process on the fake drivers, no hardware and no running node needed. The fake
rig sways by itself, Hover and Moveto run the real controller on it:
    python tests/test_ui_node.py --mock
"""

import math
import sys
import time
import unittest
from concurrent import futures

import grpc

from tests.test_hardware_node import start_mock_node  # isort: skip
from tests.test_rw_control_node import HOVER, RWNodeTestBase  # isort: skip

from hil_interface import rw_control_node
from hil_interface.grpc_gen import rw_control_pb2, rw_control_pb2_grpc
from hil_interface.ui_node import RWClient, UINode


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
        time.sleep(0.1)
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


def run_mock():
    """The window on the hardware node and the RW control node, both on the fake drivers"""
    hw_node, hw_server, hw_host = start_mock_node()
    rw_node = rw_control_node.RWControlNode(hw_host)
    rw_server = grpc.server(futures.ThreadPoolExecutor(max_workers=8), options=rw_control_node.SERVER_OPTIONS)
    rw_control_pb2_grpc.add_RWControlServiceServicer_to_server(rw_control_node.RWControlServicer(rw_node), rw_server)
    rw_port = rw_server.add_insecure_port("localhost:0")  # any free port
    rw_server.start()
    try:
        UINode(hw_host, f"localhost:{rw_port}", "HIL rig (mock)").run()
    finally:
        rw_server.stop(0.5)
        rw_node.close()
        hw_server.stop(0.5)
        hw_node.close()


if __name__ == "__main__":
    if "--mock" in sys.argv:
        run_mock()
    else:
        unittest.main(verbosity=2)
