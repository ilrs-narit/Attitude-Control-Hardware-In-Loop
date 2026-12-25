"""Tests for hil_interface/common.py (Timer, Topic, serve), no hardware:
    python -m unittest tests/test_common.py -v
"""

import math
import os
import shutil
import socket
import subprocess
import tempfile
import threading
import time
import unittest
from pathlib import Path
from unittest import mock

import grpc

from hil_interface.grpc_gen import hardware_pb2, rw_control_pb2
from hil_interface.common import (TLS_PORT_OFFSET, SlowLink, Timer, Topic, euler_to_quaternion, serve,
                                  thin)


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


class TestSlowLink(unittest.TestCase):
    def messages(self, states, period=0.01):
        try:
            for n, state in enumerate(states):
                time.sleep(period)
                yield rw_control_pb2.RWStatus(state=state, goal=n)
        finally:
            self.closed = True

    def test_thins_and_keeps_the_last_message(self):
        got = [m.goal for m in thin(self.messages([1] * 30), 0.1)]
        self.assertEqual((got[0], got[-1]), (0, 29))
        self.assertLessEqual(len(got), 6)

    def test_a_stop_is_not_held_back(self):
        stream = thin(self.messages([1, 1, 1, 0, 0]), 60)
        self.assertEqual([m.goal for m in stream], [0, 3, 4])

    def test_closing_ends_the_stream_of_the_node(self):
        stream = thin(self.messages([1] * 5), 0)
        next(stream)
        stream.close()
        self.assertTrue(self.closed)

    def test_only_streams_that_ask_for_it(self):
        def handler(count=20):
            return grpc.unary_stream_rpc_method_handler(lambda request, context: self.messages([1] * count))

        def got(method, metadata):
            details = mock.Mock(method=method, invocation_metadata=metadata)
            with mock.patch.multiple(SlowLink, SUBSCRIBE_PERIOD=60, GOAL_PERIOD=0):
                return len(list(SlowLink().intercept_service(lambda _: handler(), details).unary_stream(None, None)))
        slow = (("hil-slow-link", "1"),)
        self.assertEqual(got("/hil/SubscribeStatus", ()), 20)
        self.assertEqual(got("/hil/SubscribeStatus", slow), 2)  # the first and the last
        self.assertEqual(got("/hil/Execute", slow), 20)
        unary = grpc.unary_unary_rpc_method_handler(lambda request, context: None)
        details = mock.Mock(method="/hil/Stop", invocation_metadata=slow)
        self.assertIs(SlowLink().intercept_service(lambda _: unary, details), unary)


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


def echo_servicer(server):
    """A unary Ping and a streaming Count, raw bytes"""
    server.add_generic_rpc_handlers((grpc.method_handlers_generic_handler("test.Echo", {
        "Ping": grpc.unary_unary_rpc_method_handler(lambda request, context: b"pong"),
        "Count": grpc.unary_stream_rpc_method_handler(lambda request, context: iter([b"1", b"2"])),
    }),))


def free_port():
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


@unittest.skipUnless(shutil.which("openssl"), "needs openssl for tools/tls_setup.sh")
class TestServe(unittest.TestCase):
    """The phone-app TLS server needs the token, the plain loopback one does not"""

    def setUp(self):
        self.dir = tempfile.mkdtemp()
        setup = Path(__file__).parents[1] / "tools" / "tls_setup.sh"
        subprocess.run([str(setup), self.dir], check=True, capture_output=True)
        self.token = Path(self.dir, "token").read_text().strip()
        self.port = free_port()
        env = {"HIL_TLS_DIR": self.dir, "HIL_BIND_ADDRESS": "127.0.0.1", "HIL_TLS_ADDRESS": "127.0.0.1"}
        with mock.patch.dict(os.environ, env):
            self.servers = serve(echo_servicer, self.port)
        credentials = grpc.ssl_channel_credentials(Path(self.dir, "cert.pem").read_bytes())
        self.tls = grpc.secure_channel(f"127.0.0.1:{self.port + TLS_PORT_OFFSET}", credentials,
                                       options=[("grpc.ssl_target_name_override", "hil-rig")])

    def tearDown(self):
        self.tls.close()
        for server in self.servers:
            server.stop(None)
        shutil.rmtree(self.dir)

    def call(self, method, metadata=()):
        if method == "Count":
            return list(self.tls.unary_stream("/test.Echo/Count")(b"", metadata=metadata, timeout=5))
        return self.tls.unary_unary("/test.Echo/Ping")(b"", metadata=metadata, timeout=5)

    def test_the_token_lets_calls_through(self):
        bearer = (("authorization", f"Bearer {self.token}"),)
        self.assertEqual(self.call("Ping", bearer), b"pong")
        self.assertEqual(self.call("Count", bearer), [b"1", b"2"])

    def test_no_or_wrong_token_is_refused(self):
        for method in ("Ping", "Count"):
            for metadata in ((), (("authorization", "Bearer wrong"),), (("authorization", self.token),)):
                with self.subTest(method=method, metadata=metadata):
                    with self.assertRaises(grpc.RpcError) as caught:
                        self.call(method, metadata)
                    self.assertEqual(caught.exception.code(), grpc.StatusCode.UNAUTHENTICATED)

    def test_plain_loopback_port_needs_no_token(self):
        with grpc.insecure_channel(f"127.0.0.1:{self.port}") as plain:
            self.assertEqual(plain.unary_unary("/test.Echo/Ping")(b"", timeout=5), b"pong")

    def test_no_tls_dir_no_tls_server(self):
        with mock.patch.dict(os.environ, {"HIL_TLS_DIR": ""}):
            servers = serve(echo_servicer, free_port())
        self.assertEqual(len(servers), 1)
        servers[0].stop(None)


if __name__ == "__main__":
    unittest.main()
