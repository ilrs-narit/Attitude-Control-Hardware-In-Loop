"""Tests for hil_interface/Hardware_node.py (Timer, Topic, InterfaceNode, the gRPC streams).

The node reads the RS485 bus (HWT101 + 4 servos) in its own loop as fast as the
bus allows and the 4 VESCs in another loop, and publishes the attitude, the mass
distance and the reaction wheel telemetry at 200 Hz with the newest values,
which repeat until a reader brings new ones.

Unit tests (no hardware, the real InterfaceNode runs on fake drivers, the gRPC
server is real):
    python -m unittest tests/test_hardware_node.py -v

The modes below need the real node running in another terminal:
    python -m hil_interface.Hardware_node

Automated test of the running node (all topics: rate, no lost samples, data, latency):
    python tests/test_hardware_node.py --node

Watch a stream live, like ros2 topic echo + ros2 topic hz. Ctrl+C stops, or
give the seconds to run:
    python tests/test_hardware_node.py --echo           # attitude
    python tests/test_hardware_node.py --echo-mass 10   # mass distance, 10 s
    python tests/test_hardware_node.py --echo-rw        # reaction wheel telemetry

Everything the node publishes, all topics in one live view:
    python tests/test_hardware_node.py --echo-all
    python tests/test_hardware_node.py --echo-all 10

How many Hz the node publishes, all topics, like ros2 topic hz, once a second:
    python tests/test_hardware_node.py --hz
    python tests/test_hardware_node.py --hz 10

Another address than localhost:50051:
    python tests/test_hardware_node.py --echo --host 192.168.1.10:50051
"""

import math
import sys
import threading
import time
import types
import unittest
from unittest import mock

NODE_MODE = "--node" in sys.argv
ECHO_MODE = "--echo" in sys.argv
ECHO_MASS_MODE = "--echo-mass" in sys.argv
ECHO_RW_MODE = "--echo-rw" in sys.argv
ECHO_ALL_MODE = "--echo-all" in sys.argv
HZ_MODE = "--hz" in sys.argv
HOST = sys.argv[sys.argv.index("--host") + 1] if "--host" in sys.argv else "localhost:50051"

# Hardware_node imports every driver, fake the hardware libraries that are not
# installed on this machine, the tests never touch the real drivers
try:
    import vectornav  # noqa: F401
except ImportError:
    sys.modules["vectornav"] = types.SimpleNamespace(Sensor=mock.MagicMock(), Registers=mock.MagicMock())
try:
    from pyvesc import VESC  # noqa: F401
except Exception:
    sys.modules["pyvesc"] = types.SimpleNamespace(VESC=type("VESC", (), {}))
try:
    import minimalmodbus  # noqa: F401
    import serial  # noqa: F401
except ImportError:
    sys.modules["minimalmodbus"] = types.SimpleNamespace(
        MODE_RTU="rtu",
        NoResponseError=type("NoResponseError", (IOError,), {}),
        InvalidResponseError=type("InvalidResponseError", (IOError,), {}),
        Instrument=mock.MagicMock(),
        _latest_read_times={},
    )
    sys.modules["serial"] = types.SimpleNamespace(PARITY_NONE="N")

from concurrent import futures  # noqa: E402

import grpc  # noqa: E402

from hil_interface import Hardware_node  # noqa: E402
from hil_interface.Hardware_node import HardwareServicer, InterfaceNode, Timer, Topic  # noqa: E402
from hil_interface.drivers.rs_interface import MAX_DIST_M, MODBUS_ERRORS  # noqa: E402
from hil_interface.grpc_gen import hardware_pb2, hardware_pb2_grpc  # noqa: E402

# per topic: the stub method name and its request message
TOPICS = {
    "attitude": ("SubscribeAttitude", hardware_pb2.AttitudeSubscribeRequest),
    "massdist": ("SubscribeMassDist", hardware_pb2.MassDistSubscribeRequest),
    "rwtele": ("SubscribeRWTele", hardware_pb2.RWTeleSubscribeRequest),
}


def make_msg(seq, roll=0.0, pitch=0.0, yaw=0.0):
    """One Attitude message stamped now"""
    msg = hardware_pb2.Attitude(roll=roll, pitch=pitch, yaw=yaw)
    msg.header.stamp.FromNanoseconds(time.time_ns())
    msg.header.seq = seq
    return msg


def subscribe(host, seconds, topic="attitude"):
    """Collects one gRPC stream for seconds s

    Returns:
        list: (arrival time ns, message) per message
    """
    method, request = TOPICS[topic]
    channel = grpc.insecure_channel(host)
    stream = getattr(hardware_pb2_grpc.HardwareServiceStub(channel), method)(request())
    got = []
    end = time.time() + seconds
    try:
        for msg in stream:
            got.append((time.time_ns(), msg))
            if time.time() > end:
                break
    finally:
        stream.cancel()
        channel.close()
    return got


def collect(topic, seconds):
    """Collects the messages of a Topic for seconds s, like one subscriber does"""
    msgs, seq = [], 0
    end = time.time() + seconds
    while time.time() < end:
        msg = topic.wait_next(seq, timeout=0.1)
        if msg is not None:
            seq = msg.header.seq
            msgs.append(msg)
    return msgs


def skipped(msgs):
    """Number of seq numbers missing between the (arrival, message) pairs"""
    seqs = [msg.header.seq for _, msg in msgs]
    return sum(b - a - 1 for a, b in zip(seqs, seqs[1:]))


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


class FakeVN:
    """VNInterface without the VN-100, angles in rad and rates in rad/s"""

    def __init__(self):
        self.angles = [0.1, 0.2, 9.9]  # 9.9: the VN yaw, the node must not use it
        self.rates = [0.3, 0.4, 9.9]
        self.closed = False

    def vn_init(self):
        pass

    def vn_read(self):
        return list(self.angles)

    def vn_read_rate(self):
        return list(self.rates)

    def vn_close(self):
        self.closed = True


class FakeRS:
    """RSInterface without the bus. Each transaction takes `delay` s like the
    real bus, and every call is logged with the thread that made it."""

    def __init__(self):
        self.delay = 0.001  # s per transaction
        self.yaw_rate_deg = 90.0
        self.yaw_deg = 45.0
        self.yaw_step = 0.0  # deg added to the yaw on every read, to see new readings
        self.positions = [0.1, 0.2, 0.3, 0.4]  # m
        self.answers = [True, True, True, True]
        self.imu_fails = 0  # the next reads that fail
        self.imu_dead = False  # every read fails
        self.log = []  # "imu" or the servo number, per transaction
        self.threads = set()

    def _transaction(self, what):
        self.log.append(what)
        self.threads.add(threading.current_thread())
        time.sleep(self.delay)

    def yaw_imu_read(self):
        self._transaction("imu")
        if self.imu_dead or self.imu_fails > 0:
            self.imu_fails = max(0, self.imu_fails - 1)
            raise MODBUS_ERRORS[0]("no answer from the IMU")
        self.yaw_deg += self.yaw_step
        return [self.yaw_rate_deg, self.yaw_deg]

    def servo_position_read_axis(self, servo_num):
        self._transaction(servo_num)
        return self.positions[servo_num - 1] if self.answers[servo_num - 1] else None


class FakeRW:
    """VESCInterface without the VESCs. feedback takes `delay` s like the 4 USB
    reads, every call is logged with the thread that made it."""

    def __init__(self):
        self.delay = 0.002  # s for the 4 VESCs
        self.feedback_values = [
            {"rpm": 1000.0 * i, "watt": 1.5 * i, "v_in": 24.0} for i in (1, 2, 3, 4)
        ]  # None in a slot: that VESC did not answer
        self.feedback_error = None  # raised by feedback when set, like a pulled USB cable
        self.opened = False
        self.closed = False
        self.currents = []  # every current sent, the node must never send one
        self.threads = set()

    def RW_motor_init(self):
        self.opened = True

    def feedback(self):
        self.threads.add(threading.current_thread())
        time.sleep(self.delay)
        if self.feedback_error is not None:
            raise self.feedback_error
        return [None if f is None else dict(f) for f in self.feedback_values]

    def current_control(self, *currents):
        self.currents.append(currents)

    def torque_control(self, *torques):
        self.currents.append(torques)

    def motor_close(self):
        self.closed = True


class NodeTestBase(unittest.TestCase):
    """The real InterfaceNode on FakeVN and FakeRS"""

    def setUp(self):
        self.vn = FakeVN()
        self.rs = FakeRS()
        self.rw = FakeRW()
        for name, fake in (("VNInterface", self.vn), ("RSInterface", self.rs), ("VESCInterface", self.rw)):
            patcher = mock.patch.object(Hardware_node, name, return_value=fake)
            patcher.start()
            self.addCleanup(patcher.stop)
        self.print_patcher = mock.patch("builtins.print")  # the timer prints when it stops
        self.print_patcher.start()
        self.addCleanup(self.print_patcher.stop)

    def start_node(self):
        node = InterfaceNode()
        self.addCleanup(node.close)
        return node


class TestInterfaceNode(NodeTestBase):
    def test_attitude_has_vn_roll_pitch_and_hwt101_yaw_in_rad(self):
        node = self.start_node()
        msg = collect(node.attitude_topic, 0.05)[-1]
        self.assertAlmostEqual(msg.roll, 0.1)
        self.assertAlmostEqual(msg.pitch, 0.2)
        self.assertAlmostEqual(msg.yaw, math.pi / 4)  # 45 deg from the HWT101
        self.assertAlmostEqual(msg.x_rate, 0.3)
        self.assertAlmostEqual(msg.y_rate, 0.4)
        self.assertAlmostEqual(msg.z_rate, math.pi / 2)  # 90 deg/s from the HWT101

    def test_mass_distance_has_each_servo_position(self):
        node = self.start_node()
        time.sleep(0.05)  # a few bus rounds, every servo was read
        msg = collect(node.massdist_topic, 0.02)[-1]
        self.assertEqual(
            [msg.dist_one, msg.dist_two, msg.dist_three, msg.dist_four], [0.1, 0.2, 0.3, 0.4]
        )

    def test_bus_takes_turns_imu_and_one_servo(self):
        node = self.start_node()
        time.sleep(0.05)
        node.close()
        # the first "imu" is the reading in __init__, then the bus loop
        self.assertEqual(self.rs.log[:10], ["imu", "imu", 1, "imu", 2, "imu", 3, "imu", 4, "imu"])

    def test_only_the_bus_thread_uses_the_bus(self):
        node = self.start_node()
        time.sleep(0.05)
        node.close()
        # the main thread for the reading in __init__, the bus thread for the rest,
        # never the 200 Hz timer
        self.assertEqual(self.rs.threads, {threading.main_thread(), node.bus_timer.thread})

    def test_publishes_200_hz_even_with_a_slow_bus(self):
        self.rs.delay = 0.01  # one bus round 20 ms: new readings only at 50 Hz
        node = self.start_node()
        attitude = collect(node.attitude_topic, 1.0)
        self.assertAlmostEqual(len(attitude), 200, delta=25)

    def test_values_repeat_until_the_bus_brings_new_ones(self):
        self.rs.delay = 0.01
        self.rs.yaw_step = 1.0  # every HWT101 reading is new
        node = self.start_node()
        attitude = collect(node.attitude_topic, 1.0)
        new_yaws = len({msg.yaw for msg in attitude})
        self.assertLess(new_yaws, len(attitude) / 2)  # about 50 new ones in about 200 messages
        self.assertGreater(new_yaws, 25)

    def test_mass_stamp_is_the_time_of_the_servo_reading(self):
        self.rs.delay = 0.01
        node = self.start_node()
        mass = collect(node.massdist_topic, 0.5)
        stamps = [msg.header.stamp.ToNanoseconds() for msg in mass]
        self.assertLess(len(set(stamps)), len(mass) / 2)  # a repeated value keeps its old stamp
        self.assertEqual(stamps, sorted(stamps))

    def test_both_topics_share_the_seq(self):
        node = self.start_node()
        time.sleep(0.05)
        node.close()
        self.assertEqual(
            node.attitude_topic.wait_next(0).header.seq, node.massdist_topic.wait_next(0).header.seq
        )

    def test_servo_that_does_not_answer_is_nan(self):
        self.rs.answers[2] = False
        node = self.start_node()
        time.sleep(0.05)
        msg = collect(node.massdist_topic, 0.02)[-1]
        self.assertTrue(math.isnan(msg.dist_three))
        self.assertEqual([msg.dist_one, msg.dist_two, msg.dist_four], [0.1, 0.2, 0.4])

    def test_positions_are_nan_before_the_first_servo_reading(self):
        self.rs.delay = 0.05  # the first servo answers only after a while
        node = self.start_node()
        msg = node.massdist_topic.wait_next(0)
        self.assertTrue(all(math.isnan(d) for d in (msg.dist_one, msg.dist_two, msg.dist_three, msg.dist_four)))

    def test_one_bad_imu_reply_does_not_stop_the_node(self):
        node = self.start_node()
        self.rs.imu_fails = 1
        time.sleep(0.2)
        self.assertTrue(node.is_alive())

    def test_silent_imu_stops_the_node(self):
        node = self.start_node()
        self.rs.imu_dead = True
        deadline = time.time() + 1.0
        while node.is_alive() and time.time() < deadline:
            time.sleep(0.01)
        self.assertFalse(node.is_alive())
        self.assertIsInstance(node.timer.error, TimeoutError)

    def test_dead_bus_at_start_fails_at_once(self):
        self.rs.imu_dead = True
        with self.assertRaises(MODBUS_ERRORS):
            InterfaceNode()

    def test_dead_bus_at_start_closes_the_vescs(self):
        # the VESC heartbeat threads are not daemon threads, left open python never exits
        self.rs.imu_dead = True
        with self.assertRaises(MODBUS_ERRORS):
            InterfaceNode()
        self.assertTrue(self.rw.closed)
        self.assertTrue(self.vn.closed)

    def test_close_stops_all_threads_and_the_hardware(self):
        node = InterfaceNode()
        node.close()
        self.assertFalse(node.timer.is_alive())
        self.assertFalse(node.bus_timer.is_alive())
        self.assertFalse(node.rw_timer.is_alive())
        self.assertFalse(node.is_alive())
        self.assertTrue(self.vn.closed)
        self.assertTrue(self.rw.closed)


class TestRWTele(NodeTestBase):
    def test_opens_the_vescs(self):
        self.start_node()
        self.assertTrue(self.rw.opened)

    def test_four_motors_in_order_with_their_feedback(self):
        node = self.start_node()
        time.sleep(0.05)
        msg = collect(node.rwtele_topic, 0.02)[-1]
        self.assertEqual([m.motor_id for m in msg.motors], [1, 2, 3, 4])
        self.assertEqual([m.rpm for m in msg.motors], [1000.0, 2000.0, 3000.0, 4000.0])
        self.assertEqual([m.power for m in msg.motors], [1.5, 3.0, 4.5, 6.0])
        self.assertEqual([m.vin for m in msg.motors], [24.0] * 4)

    def test_vesc_that_does_not_answer_is_nan(self):
        self.rw.feedback_values[1] = None
        node = self.start_node()
        time.sleep(0.05)
        motor = collect(node.rwtele_topic, 0.02)[-1].motors[1]
        self.assertEqual(motor.motor_id, 2)
        self.assertTrue(math.isnan(motor.rpm))
        self.assertTrue(math.isnan(motor.power))
        self.assertTrue(math.isnan(motor.vin))

    def test_nan_before_the_first_reading(self):
        self.rw.delay = 0.05  # the first feedback arrives only after a while
        node = self.start_node()
        msg = node.rwtele_topic.wait_next(0)
        self.assertTrue(all(math.isnan(m.rpm) for m in msg.motors))

    def test_never_sends_a_current(self):
        node = self.start_node()
        time.sleep(0.1)
        node.close()
        self.assertEqual(self.rw.currents, [])

    def test_only_the_vesc_thread_uses_the_vescs(self):
        node = self.start_node()
        time.sleep(0.05)
        node.close()
        self.assertEqual(self.rw.threads, {node.rw_timer.thread})

    def test_stamp_is_the_time_of_the_vesc_reading(self):
        self.rw.delay = 0.02  # new feedback at about 50 Hz
        node = self.start_node()
        msgs = collect(node.rwtele_topic, 0.5)
        stamps = [msg.header.stamp.ToNanoseconds() for msg in msgs]
        self.assertLess(len(set(stamps)), len(msgs) / 2)  # a repeated value keeps its old stamp
        self.assertEqual(stamps, sorted(stamps))

    def test_publishes_200_hz_even_with_slow_vescs(self):
        self.rw.delay = 0.02
        node = self.start_node()
        self.assertAlmostEqual(len(collect(node.rwtele_topic, 1.0)), 200, delta=25)

    def test_vesc_error_stops_the_node(self):
        node = self.start_node()
        self.rw.feedback_error = OSError("USB cable pulled")
        deadline = time.time() + 1.0
        while node.is_alive() and time.time() < deadline:
            time.sleep(0.01)
        self.assertFalse(node.is_alive())
        self.assertIsInstance(node.rw_timer.error, OSError)

    def test_shares_the_seq_with_the_other_topics(self):
        node = self.start_node()
        time.sleep(0.05)
        node.close()
        self.assertEqual(
            node.rwtele_topic.wait_next(0).header.seq, node.attitude_topic.wait_next(0).header.seq
        )


class TestStream(NodeTestBase):
    """The real gRPC server and client on localhost, the real InterfaceNode on fake drivers"""

    def setUp(self):
        super().setUp()
        self.node = self.start_node()
        self.server = grpc.server(futures.ThreadPoolExecutor(max_workers=4))
        hardware_pb2_grpc.add_HardwareServiceServicer_to_server(HardwareServicer(self.node), self.server)
        self.host = f"localhost:{self.server.add_insecure_port('localhost:0')}"  # any free port
        self.server.start()
        self.addCleanup(self.server.stop, 0)

    def test_attitude_arrives_at_200_hz_without_gaps(self):
        msgs = subscribe(self.host, 1.0, "attitude")
        self.assertAlmostEqual(len(msgs), 200, delta=20)
        self.assertEqual(skipped(msgs), 0)

    def test_mass_distance_arrives_at_200_hz_without_gaps(self):
        msgs = subscribe(self.host, 1.0, "massdist")
        self.assertAlmostEqual(len(msgs), 200, delta=20)
        self.assertEqual(skipped(msgs), 0)
        _, msg = msgs[-1]
        self.assertEqual([msg.dist_one, msg.dist_two, msg.dist_three, msg.dist_four], [0.1, 0.2, 0.3, 0.4])

    def test_rw_telemetry_arrives_at_200_hz_without_gaps(self):
        msgs = subscribe(self.host, 1.0, "rwtele")
        self.assertAlmostEqual(len(msgs), 200, delta=20)
        self.assertEqual(skipped(msgs), 0)
        _, msg = msgs[-1]
        self.assertEqual([m.rpm for m in msg.motors], [1000.0, 2000.0, 3000.0, 4000.0])

    def test_all_topics_at_the_same_time(self):
        results = {}

        def run(topic):
            results[topic] = subscribe(self.host, 0.5, topic)

        threads = [threading.Thread(target=run, args=(topic,)) for topic in TOPICS]
        for thread in threads:
            thread.start()
        for thread in threads:
            thread.join(2.0)
        for topic, msgs in results.items():
            self.assertGreater(len(msgs), 80, topic)
            self.assertEqual(skipped(msgs), 0, topic)

    def test_a_leaving_client_frees_its_worker(self):
        # max_workers=4, so 6 short subscriptions in a row only work if each
        # stream ends when its client cancels
        for _ in range(6):
            self.assertGreater(len(subscribe(self.host, 0.05)), 0)


@unittest.skipUnless(NODE_MODE, "needs the running node, run with --node")
class TestRunningNode(unittest.TestCase):
    """Runs against the real node: python -m hil_interface.Hardware_node"""

    RATE_TIME = 3.0  # s of stream collected
    RATE = 200  # Hz the node publishes at
    RATE_TOLERANCE = 5  # Hz
    MAX_LATENCY_MS = 10  # p99 from vn_read to this client
    MAX_RATE = 35.0  # rad/s, about 2000 deg/s, the HWT101 range: more is broken data
    MIN_SERVO_READS = 40  # new servo readings per second at least, all 4 servos together
    MIN_RW_READS = 100  # new VESC readings per second at least
    VIN_RANGE = (5.0, 60.0)  # V, a powered VESC

    @classmethod
    def setUpClass(cls):
        cls.msgs = {}

        def run(topic):
            try:
                cls.msgs[topic] = subscribe(HOST, cls.RATE_TIME, topic)
            except grpc.RpcError as error:
                cls.msgs[topic] = error

        threads = [threading.Thread(target=run, args=(topic,)) for topic in TOPICS]
        for thread in threads:
            thread.start()
        for thread in threads:
            thread.join(cls.RATE_TIME + 5)
        for topic, msgs in cls.msgs.items():
            if isinstance(msgs, grpc.RpcError):
                raise unittest.SkipTest(f"no {topic} stream at {HOST} ({msgs.code().name}), start the node first")

    def test_1_rate(self):
        for topic, msgs in self.msgs.items():
            rate = len(msgs) / self.RATE_TIME
            self.assertAlmostEqual(rate, self.RATE, delta=self.RATE_TOLERANCE, msg=f"{topic} {rate:.1f} Hz")

    def test_2_no_lost_samples(self):
        for topic, msgs in self.msgs.items():
            self.assertEqual(skipped(msgs), 0, topic)

    def test_3_angles_are_in_range(self):
        # rad, a value like 41.7 here means a sensor still gives deg
        for _, msg in self.msgs["attitude"]:
            self.assertTrue(-math.pi <= msg.roll <= math.pi, msg.roll)
            self.assertTrue(-math.pi / 2 <= msg.pitch <= math.pi / 2, msg.pitch)
            self.assertTrue(-math.pi <= msg.yaw <= math.pi, msg.yaw)

    def test_4_rates_are_in_range(self):
        for _, msg in self.msgs["attitude"]:
            for name in ("x_rate", "y_rate", "z_rate"):
                value = getattr(msg, name)
                self.assertLess(abs(value), self.MAX_RATE, f"{name} {value}")

    def test_5_positions_are_in_range_or_nan(self):
        _, last = self.msgs["massdist"][-1]
        for name in ("dist_one", "dist_two", "dist_three", "dist_four"):
            value = getattr(last, name)
            self.assertFalse(math.isnan(value), f"{name}: servo did not answer")
        for _, msg in self.msgs["massdist"]:
            for name in ("dist_one", "dist_two", "dist_three", "dist_four"):
                value = getattr(msg, name)
                self.assertTrue(math.isnan(value) or abs(value) <= MAX_DIST_M + 0.01, f"{name} {value}")

    def test_6_servos_are_read_often_enough(self):
        stamps = {msg.header.stamp.ToNanoseconds() for _, msg in self.msgs["massdist"]}
        reads = len(stamps) / self.RATE_TIME
        self.assertGreater(reads, self.MIN_SERVO_READS, f"{reads:.1f} servo readings/s")

    def test_7_stamps_go_forward(self):
        for topic, msgs in self.msgs.items():
            stamps = [msg.header.stamp.ToNanoseconds() for _, msg in msgs]
            self.assertEqual(stamps, sorted(stamps), topic)

    def test_9_rw_all_vescs_answer(self):
        _, last = self.msgs["rwtele"][-1]
        self.assertEqual([m.motor_id for m in last.motors], [1, 2, 3, 4])
        for motor in last.motors:
            self.assertFalse(math.isnan(motor.vin), f"VESC {motor.motor_id} did not answer")
            low, high = self.VIN_RANGE
            self.assertTrue(low <= motor.vin <= high, f"VESC {motor.motor_id} vin {motor.vin} V")

    def test_9b_vescs_are_read_often_enough(self):
        stamps = {msg.header.stamp.ToNanoseconds() for _, msg in self.msgs["rwtele"]}
        reads = len(stamps) / self.RATE_TIME
        self.assertGreater(reads, self.MIN_RW_READS, f"{reads:.1f} VESC readings/s")

    def test_8_latency(self):
        latency = sorted((t - msg.header.stamp.ToNanoseconds()) / 1e6 for t, msg in self.msgs["attitude"])
        p99 = latency[int(len(latency) * 0.99)]
        self.assertLess(p99, self.MAX_LATENCY_MS, f"p99 {p99:.2f} ms")


def echo(host, topic="attitude", seconds=None, show_hz=20):
    """Live view of one stream: the newest values, and per second the rate,
    the lost samples, how often the values really changed, the age of the
    reading (now - stamp) and the longest gap between two messages.
    The display is refreshed show_hz times a second.
    """
    method, request = TOPICS[topic]
    channel = grpc.insecure_channel(host)
    stream = getattr(hardware_pb2_grpc.HardwareServiceStub(channel), method)(request())
    live = sys.stdout.isatty()
    print(f"{topic} from {host}, " + ("Ctrl+C to stop" if seconds is None else f"{seconds:g} s"))
    if topic == "attitude":
        print(f"{'seq':>8} {'roll':>8} {'pitch':>8} {'yaw':>8}  (rad)  "
              f"{'x_rate':>7} {'y_rate':>7} {'z_rate':>7}  (rad/s)")
    elif topic == "massdist":
        print(f"{'seq':>8} {'dist_one':>9} {'dist_two':>9} {'dist_three':>10} {'dist_four':>9}  (m)")
    else:
        print(f"{'seq':>8}  rpm per motor 1-4 (electrical)           power per motor (W)        vin (V)")
    start = last_show = window_start = time.time()
    last_arrival, last_seq, last_values = None, None, None
    count = lost = changes = 0
    worst_gap = worst_age = 0.0
    rate = lost_shown = changes_shown = gap_shown = age_shown = 0.0
    try:
        for msg in stream:
            now = time.time()
            count += 1
            age = (time.time_ns() - msg.header.stamp.ToNanoseconds()) / 1e6
            worst_age = max(worst_age, age)
            if topic == "attitude":
                values = (msg.roll, msg.pitch, msg.yaw, msg.x_rate, msg.y_rate, msg.z_rate)
            elif topic == "massdist":
                values = (msg.dist_one, msg.dist_two, msg.dist_three, msg.dist_four)
            else:
                values = tuple((m.rpm, m.power, m.vin) for m in msg.motors)
            if values != last_values:
                changes += 1
            last_values = values
            if last_seq is not None:
                lost += msg.header.seq - last_seq - 1
                worst_gap = max(worst_gap, (now - last_arrival) * 1000)
            last_arrival, last_seq = now, msg.header.seq
            if now - window_start >= 1.0:
                elapsed = now - window_start
                rate, lost_shown, changes_shown = count / elapsed, lost, changes / elapsed
                gap_shown, age_shown = worst_gap, worst_age
                count = lost = changes = 0
                worst_gap = worst_age = 0.0
                window_start = now
            if now - last_show >= (1.0 / show_hz if live else 0.25):
                last_show = now
                if topic == "attitude":
                    data = (f"{msg.roll:8.4f} {msg.pitch:8.4f} {msg.yaw:8.4f}        "
                            f"{msg.x_rate:7.3f} {msg.y_rate:7.3f} {msg.z_rate:7.3f}")
                elif topic == "massdist":
                    data = (f"{msg.dist_one:9.4f} {msg.dist_two:9.4f} "
                            f"{msg.dist_three:10.4f} {msg.dist_four:9.4f}")
                else:
                    data = (" ".join(f"{m.rpm:8.0f}" for m in msg.motors) + "   "
                            + " ".join(f"{m.power:6.2f}" for m in msg.motors) + "   "
                            + f"{msg.motors[0].vin:5.2f}")
                line = (
                    f"{msg.header.seq:8d} {data}"
                    f"   {rate:6.1f} Hz  lost {lost_shown:3.0f}  new values {changes_shown:5.1f}/s"
                    f"  age max {age_shown:5.1f} ms  worst gap {gap_shown:5.1f} ms"
                )
                print("\r" + line if live else line, end="" if live else "\n", flush=True)
            if seconds is not None and now - start >= seconds:
                break
    except KeyboardInterrupt:
        pass
    except grpc.RpcError as error:
        print(f"\nno stream from {host}: {error.code().name}, is the node running?")
        print("    python -m hil_interface.Hardware_node")
    finally:
        stream.cancel()
        channel.close()
        print("\nstopped")


def hz(host, seconds=None):
    """Publish rate of all topics, like ros2 topic hz, printed once a second.

    Per topic: the rate (Hz), the shortest and longest gap between two
    messages, how much the gaps vary (std) and the lost messages. Also how
    often the bus data behind the topic really changed, the rest are repeats:
      attitude: new HWT101 values (yaw, z_rate). A still HWT101 sits in its
          deadband and gives the same value, then this shows few new ones
      massdist: new servo readings (the stamp changes on every reading)
      rwtele: new VESC readings (the stamp changes on every reading)
    At the end the average over the whole run.
    """
    lock = threading.Lock()
    stop = threading.Event()
    window = {topic: [] for topic in TOPICS}  # (arrival s, seq, data) since the last print
    total = {topic: 0 for topic in TOPICS}
    last = {topic: (None, None) for topic in TOPICS}  # (seq, data) of the message before the window
    errors = {}
    streams = []

    def listen(topic):
        method, request = TOPICS[topic]
        channel = grpc.insecure_channel(host)
        stream = getattr(hardware_pb2_grpc.HardwareServiceStub(channel), method)(request())
        streams.append(stream)
        try:
            for msg in stream:
                if topic == "attitude":
                    data = (msg.yaw, msg.z_rate)  # the HWT101 part, the VN-100 part changes every tick
                else:
                    data = msg.header.stamp.ToNanoseconds()  # changes on every servo / VESC reading
                with lock:
                    window[topic].append((time.perf_counter(), msg.header.seq, data))
                    total[topic] += 1
        except grpc.RpcError as error:
            if not stop.is_set():
                errors[topic] = error
        finally:
            channel.close()

    threads = [threading.Thread(target=listen, args=(topic,), daemon=True) for topic in TOPICS]
    for thread in threads:
        thread.start()

    print(f"publish rate from {host}, " + ("Ctrl+C to stop" if seconds is None else f"{seconds:g} s"))
    print(f"{'':<9}{'rate':>10}{'min gap':>10}{'max gap':>10}{'std':>9}{'lost':>6}   data really new")
    start = window_start = time.perf_counter()
    try:
        while seconds is None or time.perf_counter() - start < seconds:
            time.sleep(1.0)
            if errors:
                topic, error = next(iter(errors.items()))
                print(f"no {topic} stream from {host}: {error.code().name}, is the node running?")
                print("    python -m hil_interface.Hardware_node")
                return
            now = time.perf_counter()
            elapsed, window_start = now - window_start, now
            with lock:
                got = {topic: window[topic] for topic in TOPICS}
                for topic in TOPICS:
                    window[topic] = []
            for topic, msgs in got.items():
                if not msgs:
                    print(f"{topic:<9}{'no messages':>10}")
                    continue
                prev_seq, prev_data = last[topic]
                times = [t for t, _, _ in msgs]
                gaps = [(b - a) * 1000 for a, b in zip(times, times[1:])] or [0.0]
                mean = sum(gaps) / len(gaps)
                std = (sum((g - mean) ** 2 for g in gaps) / len(gaps)) ** 0.5
                seqs = [seq for _, seq, _ in msgs] if prev_seq is None else [prev_seq] + [seq for _, seq, _ in msgs]
                lost = sum(b - a - 1 for a, b in zip(seqs, seqs[1:]))
                new = 0
                for _, _, data in msgs:
                    new += data != prev_data
                    prev_data = data
                last[topic] = (msgs[-1][1], prev_data)
                what = {"attitude": "new HWT101 values", "massdist": "new servo readings",
                        "rwtele": "new VESC readings"}[topic]
                print(f"{topic:<9}{len(msgs) / elapsed:>7.1f} Hz{min(gaps):>7.2f} ms{max(gaps):>7.2f} ms"
                      f"{std:>6.2f} ms{lost:>6}   {what} {new / elapsed:6.1f}/s")
            print()
    except KeyboardInterrupt:
        pass
    finally:
        stop.set()
        for stream in streams:
            stream.cancel()
        run_time = time.perf_counter() - start
        print("average over " + f"{run_time:.1f} s: "
              + ", ".join(f"{topic} {total[topic] / run_time:.1f} Hz" for topic in TOPICS))


def echo_all(host, seconds=None, show_hz=10):
    """Live view of everything the node publishes: all topics at once, every
    field of the newest message of each, and per topic the rate, the lost
    messages and the age of the data (now - stamp). Refreshed show_hz times a
    second in a terminal, once a second when the output goes to a file or pipe.
    """
    lock = threading.Lock()
    stop = threading.Event()
    newest = {topic: None for topic in TOPICS}
    count = {topic: 0 for topic in TOPICS}  # messages since the last rate update
    lost = {topic: 0 for topic in TOPICS}
    last_seq = {topic: None for topic in TOPICS}
    errors = {}
    streams = []

    def listen(topic):
        method, request = TOPICS[topic]
        channel = grpc.insecure_channel(host)
        stream = getattr(hardware_pb2_grpc.HardwareServiceStub(channel), method)(request())
        streams.append(stream)
        try:
            for msg in stream:
                with lock:
                    newest[topic] = msg
                    count[topic] += 1
                    if last_seq[topic] is not None:
                        lost[topic] += msg.header.seq - last_seq[topic] - 1
                    last_seq[topic] = msg.header.seq
        except grpc.RpcError as error:
            if not stop.is_set():
                errors[topic] = error
        finally:
            channel.close()

    for topic in TOPICS:
        threading.Thread(target=listen, args=(topic,), daemon=True).start()

    def block(rates):
        """The lines of one refresh, from the newest messages"""
        now_ns = time.time_ns()
        lines = []
        for topic in TOPICS:
            msg = newest[topic]
            if msg is None:
                lines.append(f"{topic:<9} waiting for the first message")
                continue
            age = (now_ns - msg.header.stamp.ToNanoseconds()) / 1e6
            lines.append(f"{topic:<9} seq {msg.header.seq:<8d} {rates[topic]:6.1f} Hz"
                         f"  lost {lost[topic]:<4d} age {age:6.1f} ms")
            if topic == "attitude":
                lines.append(f"    roll {msg.roll:9.4f}   pitch {msg.pitch:9.4f}   yaw {msg.yaw:9.4f}   rad")
                lines.append(f"    x_rate {msg.x_rate:7.4f}   y_rate {msg.y_rate:7.4f}   z_rate {msg.z_rate:7.4f}   rad/s")
            elif topic == "massdist":
                lines.append(f"    dist_one {msg.dist_one:8.4f}   dist_two {msg.dist_two:8.4f}   "
                             f"dist_three {msg.dist_three:8.4f}   dist_four {msg.dist_four:8.4f}   m")
            else:
                for motor in msg.motors:
                    lines.append(f"    motor {motor.motor_id}   rpm {motor.rpm:9.1f}   "
                                 f"power {motor.power:7.2f} W   vin {motor.vin:6.2f} V")
        return lines

    live = sys.stdout.isatty()
    print(f"everything from {host}, " + ("Ctrl+C to stop" if seconds is None else f"{seconds:g} s"))
    start = window_start = last_show = time.perf_counter()
    rates = {topic: 0.0 for topic in TOPICS}
    shown_lines = 0
    try:
        while seconds is None or time.perf_counter() - start < seconds:
            time.sleep(1.0 / show_hz)
            if errors:
                topic, error = next(iter(errors.items()))
                print(f"no {topic} stream from {host}: {error.code().name}, is the node running?")
                print("    python -m hil_interface.Hardware_node")
                return
            now = time.perf_counter()
            with lock:
                if now - window_start >= 1.0:
                    for topic in TOPICS:
                        rates[topic] = count[topic] / (now - window_start)
                        count[topic] = 0
                    window_start = now
                lines = block(rates)
            if live:
                if shown_lines:
                    print(f"\033[{shown_lines}A", end="")  # back up over the last block
                print("\n".join(line + "\033[K" for line in lines), flush=True)  # \033[K: clear the rest
                shown_lines = len(lines)
            elif now - last_show >= 1.0:
                last_show = now
                print("\n".join(lines) + "\n", flush=True)
    except KeyboardInterrupt:
        pass
    finally:
        stop.set()
        for stream in streams:
            stream.cancel()
        print("stopped")


def _seconds_after(flag):
    arg = sys.argv[sys.argv.index(flag) + 1 :][:1]
    return float(arg[0]) if arg and not arg[0].startswith("-") else None


if __name__ == "__main__":
    if ECHO_ALL_MODE:
        echo_all(HOST, _seconds_after("--echo-all"))
    elif HZ_MODE:
        hz(HOST, _seconds_after("--hz"))
    elif ECHO_MASS_MODE:
        echo(HOST, "massdist", _seconds_after("--echo-mass"))
    elif ECHO_RW_MODE:
        echo(HOST, "rwtele", _seconds_after("--echo-rw"))
    elif ECHO_MODE:
        echo(HOST, "attitude", _seconds_after("--echo"))
    elif NODE_MODE:
        unittest.main(argv=[sys.argv[0], "TestRunningNode", "-v"])
    else:
        unittest.main(verbosity=2)
