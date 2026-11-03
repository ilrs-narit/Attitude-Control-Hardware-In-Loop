"""Tests for hil_interface/common.py (Timer, Topic), no hardware:
    python -m unittest tests/test_common.py -v
"""

import math
import threading
import time
import unittest
from unittest import mock

from hil_interface.grpc_gen import hardware_pb2
from hil_interface.common import Timer, Topic, euler_to_quaternion


def make_msg(seq):
    """One Attitude message stamped now"""
    msg = hardware_pb2.Attitude()
    msg.header.stamp.FromNanoseconds(time.time_ns())
    msg.header.seq = seq
    return msg


class TestTopic(unittest.TestCase):
    def test_empty_topic_times_out(self):
        self.assertIsNone(Topic().wait_next(0, timeout=0.01))

    def test_gives_the_newest_message(self):
        topic = Topic()
        topic.publish(make_msg(1))
        topic.publish(make_msg(2))
        self.assertEqual(topic.wait_next(0).header.seq, 2)

    def test_same_message_is_not_given_twice(self):
        topic = Topic()
        topic.publish(make_msg(1))
        self.assertEqual(topic.wait_next(0).header.seq, 1)
        self.assertIsNone(topic.wait_next(1, timeout=0.01))

    def test_publish_wakes_a_waiting_subscriber(self):
        topic = Topic()
        result = {}

        def wait():
            start = time.perf_counter()
            result["msg"] = topic.wait_next(0, timeout=1.0)
            result["waited"] = time.perf_counter() - start

        thread = threading.Thread(target=wait)
        thread.start()
        time.sleep(0.05)
        topic.publish(make_msg(1))
        thread.join(1.0)
        self.assertEqual(result["msg"].header.seq, 1)
        self.assertLess(result["waited"], 0.5)  # woken by publish, not by the timeout


class TestTimer(unittest.TestCase):
    def test_runs_at_the_rate(self):
        calls = []
        timer = Timer(0.01, lambda: calls.append(1))
        timer.start()
        time.sleep(0.5)
        timer.cancel()
        self.assertAlmostEqual(len(calls), 50, delta=8)

    def test_period_zero_runs_again_at_once(self):
        calls = []

        def work():
            calls.append(1)
            time.sleep(0.01)  # like one bus transaction

        timer = Timer(0.0, work)
        timer.start()
        time.sleep(0.5)
        timer.cancel()
        self.assertGreater(len(calls), 35)  # about 50, no sleep between the calls

    def test_error_stops_the_timer_and_is_kept(self):
        def broken():
            raise TimeoutError("no data")

        timer = Timer(0.01, broken)
        with mock.patch("builtins.print"):
            timer.start()
            timer.thread.join(1.0)
        self.assertFalse(timer.is_alive())
        self.assertIsInstance(timer.error, TimeoutError)


class TestEulerToQuaternion(unittest.TestCase):
    def test_zyx_by_hand(self):
        q = euler_to_quaternion(0.1, 0.2, math.pi / 4)
        cr, sr = math.cos(0.05), math.sin(0.05)
        cp, sp = math.cos(0.1), math.sin(0.1)
        cy, sy = math.cos(math.pi / 8), math.sin(math.pi / 8)
        self.assertAlmostEqual(q.w, cr * cp * cy + sr * sp * sy)
        self.assertAlmostEqual(q.x, sr * cp * cy - cr * sp * sy)
        self.assertAlmostEqual(q.y, cr * sp * cy + sr * cp * sy)
        self.assertAlmostEqual(q.z, cr * cp * sy - sr * sp * cy)

    def test_w_stays_positive_past_yaw_180(self):
        q = euler_to_quaternion(0.0, 0.0, math.radians(270))  # w would be cos(135 deg) < 0
        self.assertGreaterEqual(q.w, 0)
        self.assertAlmostEqual(q.z, -math.sin(math.radians(45)))  # the same as yaw -90 deg


if __name__ == "__main__":
    unittest.main()
