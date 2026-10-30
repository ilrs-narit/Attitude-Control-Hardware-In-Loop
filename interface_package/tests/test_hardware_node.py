"""Tests for hil_interface.hardware_node.py (InterfaceNode, the gRPC streams).

The node reads the RS485 bus (HWT101 + 4 servos) in its own loop as fast as the
bus allows and the 4 VESCs in another loop, and publishes the attitude, the mass
distance and the reaction wheel telemetry at 200 Hz with the newest values,
which repeat until a reader brings new ones.

Unit tests (no hardware, the real InterfaceNode runs on fake drivers, the gRPC
server is real):
    python -m unittest tests/test_hardware_node.py -v

The modes below need the real node running in another terminal:
    python -m hil_interface.hardware_node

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

Move one mass with the unary mass commands, motor 1-4, position or distance
in m, speed in rpm (optional, default 3000). THESE MOVE THE SERVO:
    python tests/test_hardware_node.py --set-mass 1 0.1        # SetMassPosition, to 0.1 m
    python tests/test_hardware_node.py --set-mass 1 0.1 300    # at 300 rpm
    python tests/test_hardware_node.py --mass-rel 1 -0.02      # SetMassRelative, 2 cm back
    python tests/test_hardware_node.py --mass-home             # MassGoHome, all 4
    python tests/test_hardware_node.py --mass-stop             # MassStop, all 4 at once
    python tests/test_hardware_node.py --mass-stop 2           # MassStop, servo 2

Reaction wheel torques (unary SetRWTorque), Nm per wheel, each within +-0.05.
THIS SPINS THE WHEELS. The node holds a torque only 0.2 s (its watchdog), so
it is sent again at 20 Hz until Ctrl+C, then 0. 0 0 0 0 stops:
    python tests/test_hardware_node.py --rw-torque 0.01 0 0 -0.01
    python tests/test_hardware_node.py --rw-torque 0 0 0 0

Window with every topic live, the mass commands (Go to, Move, Stop, Home all,
STOP ALL) and the wheel torques (Set torque, Zero torque),
needs python3-tk. THE BUTTONS MOVE THE SERVOS:
    python tests/test_hardware_node.py --ui
The same window on the real node and gRPC server in this process, running on
the fake drivers of the unit tests, no hardware and no running node needed:
    python tests/test_hardware_node.py --ui --mock

Another address than localhost:50051:
    python tests/test_hardware_node.py --echo --host 192.168.1.10:50051
"""

import math
import queue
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
SET_MASS_MODE = "--set-mass" in sys.argv
MASS_REL_MODE = "--mass-rel" in sys.argv
MASS_HOME_MODE = "--mass-home" in sys.argv
MASS_STOP_MODE = "--mass-stop" in sys.argv
RW_TORQUE_MODE = "--rw-torque" in sys.argv
UI_MODE = "--ui" in sys.argv
MOCK_MODE = "--mock" in sys.argv
HOST = sys.argv[sys.argv.index("--host") + 1] if "--host" in sys.argv else "localhost:50051"

# hardware_node imports every driver, fake the hardware libraries that are not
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

from hil_interface import hardware_node  # noqa: E402
from hil_interface.hardware_node import (  # noqa: E402
    DEFAULT_SPEED,
    MAX_TORQUE_NM,
    HardwareServicer,
    InterfaceNode,
)
from hil_interface.drivers.rs_interface import MAX_DIST_M, MODBUS_ERRORS  # noqa: E402
from hil_interface.grpc_gen import hardware_pb2, hardware_pb2_grpc  # noqa: E402

# per topic: the stub method name and its request message
TOPICS = {
    "attitude": ("SubscribeAttitude", hardware_pb2.AttitudeSubscribeRequest),
    "massdist": ("SubscribeMassDist", hardware_pb2.MassDistSubscribeRequest),
    "rwtele": ("SubscribeRWTele", hardware_pb2.RWTeleSubscribeRequest),
}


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


def publish_rate(msgs):
    """Hz the node published at while msgs came, from the seq: a test client
    that falls behind on a busy machine misses messages (the topic keeps only
    the newest), but the seq still counts every publish"""
    (first_ns, first), (last_ns, last) = msgs[0], msgs[-1]
    return (last.header.seq - first.header.seq) / ((last_ns - first_ns) / 1e9)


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
        self.move_fails = 0  # the next moves that get no answer
        # per command sent: ("abs" or "rel", servo_num, dist, speed, acc), ("home", servo_num)
        # or ("stop_rel" or "stop_abs", servo_num, acc)
        self.moves = []
        self.log = []  # "imu", the servo number or ("move", servo number), per transaction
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

    def _command(self, *move):
        self._transaction(("move", move[1]))
        if self.move_fails > 0:
            self.move_fails -= 1
            raise MODBUS_ERRORS[0]("no answer from the servo")
        self.moves.append(move)
        kind, index = move[0], move[1] - 1  # the mass gets there at once
        if kind == "abs":
            self.positions[index] = move[2]
        elif kind == "rel":
            self.positions[index] += move[2]
        elif kind == "home":
            self.positions[index] = 0.0

    def servo_move_abs_axis(self, servo_num, dist, speed=3000, acc=255):
        self._command("abs", servo_num, dist, speed, acc)

    def servo_move_relative_axis(self, servo_num, dist, speed=3000, acc=255):
        self._command("rel", servo_num, dist, speed, acc)

    def servo_go_home(self, servo_num):
        self._command("home", servo_num)

    def servo_stop_relative_axis(self, servo_num, acc=255):
        self._command("stop_rel", servo_num, acc)

    def servo_stop_abs_axis(self, servo_num, acc=255):
        self._command("stop_abs", servo_num, acc)


class FakeRW:
    """VESCInterface without the VESCs. feedback takes `delay` s like the 4 USB
    reads, every call is logged with the thread that made it."""

    def __init__(self):
        self.delay = 0.002  # s for the 4 VESCs
        self.feedback_values = [
            {"rpm": 1000.0 * i, "watt": 1.5 * i, "v_in": 24.0} for i in (1, 2, 3, 4)
        ]  # None in a slot: that VESC did not answer
        self.feedback_error = None  # raised by feedback when set, like a pulled USB cable
        self.torque_error = None  # raised by torque_control when set
        self.opened = False
        self.closed = False
        self.currents = []  # every current sent, the node must never send one on its own
        self.torques = []  # every torque_control, (Nm, Nm, Nm, Nm)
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
        self.threads.add(threading.current_thread())
        if self.torque_error is not None:
            raise self.torque_error
        self.torques.append(torques)

    def motor_close(self):
        self.closed = True


class NodeTestBase(unittest.TestCase):
    """The real InterfaceNode on FakeVN and FakeRS"""

    def setUp(self):
        self.vn = FakeVN()
        self.rs = FakeRS()
        self.rw = FakeRW()
        for name, fake in (("VNInterface", self.vn), ("RSInterface", self.rs), ("VESCInterface", self.rw)):
            patcher = mock.patch.object(hardware_node, name, return_value=fake)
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

    def test_attitude_quaternion_is_zyx_of_roll_pitch_yaw(self):
        node = self.start_node()
        msg = collect(node.attitude_topic, 0.05)[-1]
        # ZYX by hand for roll 0.1, pitch 0.2, yaw pi/4
        cr, sr = math.cos(0.05), math.sin(0.05)
        cp, sp = math.cos(0.1), math.sin(0.1)
        cy, sy = math.cos(math.pi / 8), math.sin(math.pi / 8)
        self.assertAlmostEqual(msg.q_w, cr * cp * cy + sr * sp * sy)
        self.assertAlmostEqual(msg.q_x, sr * cp * cy - cr * sp * sy)
        self.assertAlmostEqual(msg.q_y, cr * sp * cy + sr * cp * sy)
        self.assertAlmostEqual(msg.q_z, cr * cp * sy - sr * sp * cy)

    def test_quaternion_keeps_w_positive_past_yaw_180(self):
        q = InterfaceNode._euler_to_quaternion(0.0, 0.0, math.radians(270))  # w would be cos(135 deg) < 0
        self.assertGreaterEqual(q.w, 0)
        self.assertAlmostEqual(q.z, -math.sin(math.radians(45)))  # the same as yaw -90 deg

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


class ServerTestBase(NodeTestBase):
    """The real gRPC server and client on localhost, the real InterfaceNode on fake drivers"""

    def setUp(self):
        super().setUp()
        self.node = self.start_node()
        self.server = grpc.server(futures.ThreadPoolExecutor(max_workers=4))
        hardware_pb2_grpc.add_HardwareServiceServicer_to_server(HardwareServicer(self.node), self.server)
        self.host = f"localhost:{self.server.add_insecure_port('localhost:0')}"  # any free port
        self.server.start()
        self.addCleanup(self.server.stop, 0)


class TestStream(ServerTestBase):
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


class TestMassCommands(ServerTestBase):
    """The unary SetMassPosition, SetMassRelative and MassGoHome over the real gRPC server"""

    def setUp(self):
        super().setUp()
        self.channel = grpc.insecure_channel(self.host)
        self.addCleanup(self.channel.close)
        self.stub = hardware_pb2_grpc.HardwareServiceStub(self.channel)

    def set_mass(self, **fields):
        return self.stub.SetMassPosition(hardware_pb2.MassPositionCommand(**fields), timeout=2.0)

    def mass_rel(self, **fields):
        return self.stub.SetMassRelative(hardware_pb2.MassRelativeCommand(**fields), timeout=2.0)

    def mass_home(self, **fields):
        return self.stub.MassGoHome(hardware_pb2.MassGoHomeCommand(**fields), timeout=2.0)

    def mass_stop(self, **fields):
        return self.stub.MassStop(hardware_pb2.MassStopCommand(**fields), timeout=2.0)

    def assert_refused(self, code, call=None, **fields):
        with self.assertRaises(grpc.RpcError) as caught:
            (call or self.set_mass)(**fields)
        self.assertEqual(caught.exception.code(), code)

    def test_sends_the_move_to_the_servo(self):
        self.set_mass(motor_id=2, position=0.15, speed=300, acc=100)
        self.assertEqual(self.rs.moves, [("abs", 2, 0.15, 300, 100)])

    def test_unset_speed_and_acc_are_the_defaults(self):
        self.set_mass(motor_id=1, position=-0.1)
        self.assertEqual(self.rs.moves, [("abs", 1, -0.1, DEFAULT_SPEED, 255)])

    def test_relative_sends_the_move_to_the_servo(self):
        self.mass_rel(motor_id=3, distance=-0.02, speed=500, acc=50)
        self.assertEqual(self.rs.moves, [("rel", 3, -0.02, 500, 50)])

    def test_relative_unset_speed_and_acc_are_the_defaults(self):
        self.mass_rel(motor_id=4, distance=0.05)
        self.assertEqual(self.rs.moves, [("rel", 4, 0.05, DEFAULT_SPEED, 255)])

    def test_go_home_sends_all_4_home(self):
        self.mass_home()
        self.assertEqual(self.rs.moves, [("home", 1), ("home", 2), ("home", 3), ("home", 4)])

    def test_go_home_sends_the_4_in_one_bus_turn(self):
        self.mass_home()
        moves = [i for i, what in enumerate(self.rs.log) if isinstance(what, tuple)]
        self.assertEqual(moves, list(range(moves[0], moves[0] + 4)))  # no IMU or servo read between them

    def test_go_home_reply_stamp_is_the_last_of_the_4(self):
        before = time.time_ns()
        reply = self.mass_home()
        self.assertGreaterEqual(reply.stamp.ToNanoseconds(), before + 3 * int(self.rs.delay * 1e9))

    def test_stop_unset_stops_all_4_at_once_with_both_stops(self):
        self.mass_stop()
        expected = [(kind, motor_id, 0) for motor_id in (1, 2, 3, 4) for kind in ("stop_rel", "stop_abs")]
        self.assertEqual(self.rs.moves, expected)

    def test_stop_one_servo_with_its_acc(self):
        self.mass_stop(motor_id=3, acc=50)
        self.assertEqual(self.rs.moves, [("stop_rel", 3, 50), ("stop_abs", 3, 50)])

    def test_stop_all_goes_in_one_bus_turn(self):
        self.mass_stop()
        moves = [i for i, what in enumerate(self.rs.log) if isinstance(what, tuple)]
        self.assertEqual(moves, list(range(moves[0], moves[0] + 8)))

    def test_stop_out_of_range_is_refused(self):
        for fields in ({"motor_id": 5}, {"acc": 256}):
            with self.subTest(**fields):
                self.assert_refused(grpc.StatusCode.INVALID_ARGUMENT, self.mass_stop, **fields)
        self.assertEqual(self.rs.moves, [])

    def test_stop_servo_without_answer_is_unavailable_the_others_stop(self):
        self.rs.move_fails = 2  # both stops of servo 1
        with self.assertRaises(grpc.RpcError) as caught:
            self.mass_stop()
        self.assertEqual(caught.exception.code(), grpc.StatusCode.UNAVAILABLE)
        self.assertEqual(caught.exception.details(), "servo [1] did not answer, the others stopped")
        self.assertEqual([move[1] for move in self.rs.moves], [2, 2, 3, 3, 4, 4])

    def test_stop_one_servo_without_answer_names_only_it(self):
        self.rs.move_fails = 1
        with self.assertRaises(grpc.RpcError) as caught:
            self.mass_stop(motor_id=2)
        self.assertEqual(caught.exception.details(), "servo [2] did not answer")

    def test_stop_does_not_move_the_mass(self):
        self.set_mass(motor_id=1, position=0.2)
        self.mass_stop()
        self.assertEqual(self.rs.positions[0], 0.2)

    def test_commands_run_in_the_order_sent(self):
        self.mass_home()
        self.set_mass(motor_id=1, position=0.1)
        self.mass_rel(motor_id=1, distance=0.01)
        self.assertEqual([move[0] for move in self.rs.moves], ["home"] * 4 + ["abs", "rel"])

    def test_reply_stamp_is_when_the_move_was_sent(self):
        before = time.time_ns()
        reply = self.set_mass(motor_id=1, position=0.1)
        self.assertGreaterEqual(reply.stamp.ToNanoseconds(), before)
        self.assertLessEqual(reply.stamp.ToNanoseconds(), time.time_ns())

    def test_only_the_bus_thread_uses_the_bus(self):
        self.set_mass(motor_id=3, position=0.1)
        self.assertEqual(self.rs.threads, {threading.main_thread(), self.node.bus_timer.thread})

    def test_out_of_range_is_refused_and_nothing_moves(self):
        for fields in (
            {"motor_id": 0, "position": 0.1},
            {"motor_id": 5, "position": 0.1},
            {"motor_id": 1, "position": MAX_DIST_M + 0.01},
            {"motor_id": 1, "position": -MAX_DIST_M - 0.01},
            {"motor_id": 1, "position": math.nan},
            {"motor_id": 1, "position": 0.1, "speed": 3001},
            {"motor_id": 1, "position": 0.1, "acc": 256},
        ):
            with self.subTest(**fields):
                self.assert_refused(grpc.StatusCode.INVALID_ARGUMENT, **fields)
        self.assertEqual(self.rs.moves, [])

    def test_relative_out_of_range_is_refused_and_nothing_moves(self):
        for fields in (
            {"motor_id": 0, "distance": 0.1},
            {"motor_id": 1, "distance": MAX_DIST_M + 0.01},
            {"motor_id": 1, "distance": -MAX_DIST_M - 0.01},
            {"motor_id": 1, "distance": math.nan},
            {"motor_id": 1, "distance": 0.1, "speed": 3001},
            {"motor_id": 1, "distance": 0.1, "acc": 256},
        ):
            with self.subTest(**fields):
                self.assert_refused(grpc.StatusCode.INVALID_ARGUMENT, self.mass_rel, **fields)
        self.assertEqual(self.rs.moves, [])

    def test_servo_that_does_not_answer_is_unavailable_and_the_node_runs_on(self):
        self.rs.move_fails = 1
        self.assert_refused(grpc.StatusCode.UNAVAILABLE, motor_id=1, position=0.1)
        self.assertTrue(self.node.is_alive())
        self.set_mass(motor_id=1, position=0.1)  # the next one works
        self.assertEqual(self.rs.moves, [("abs", 1, 0.1, DEFAULT_SPEED, 255)])

    def test_relative_without_answer_is_unavailable(self):
        self.rs.move_fails = 1
        self.assert_refused(grpc.StatusCode.UNAVAILABLE, self.mass_rel, motor_id=1, distance=0.1)
        self.assertTrue(self.node.is_alive())

    def test_go_home_servo_without_answer_is_unavailable_the_others_go_home(self):
        self.rs.move_fails = 1  # servo 1 does not answer
        with self.assertRaises(grpc.RpcError) as caught:
            self.mass_home()
        self.assertEqual(caught.exception.code(), grpc.StatusCode.UNAVAILABLE)
        self.assertIn("[1]", caught.exception.details())
        self.assertEqual(self.rs.moves, [("home", 2), ("home", 3), ("home", 4)])
        self.assertTrue(self.node.is_alive())

    def test_go_home_dead_bus_thread_times_out_and_none_go_late(self):
        self.node.bus_timer.cancel()
        self.node.bus_timer.thread.join(1.0)
        started = time.time()
        self.assert_refused(grpc.StatusCode.UNAVAILABLE, self.mass_home)
        self.assertLess(time.time() - started, 1.0)  # one COMMAND_TIMEOUT, not one per servo
        self.node.bus_callback()
        self.assertEqual(self.rs.moves, [])

    def test_dead_bus_thread_times_out_and_never_moves_late(self):
        self.node.bus_timer.cancel()
        self.node.bus_timer.thread.join(1.0)
        self.assert_refused(grpc.StatusCode.UNAVAILABLE, motor_id=1, position=0.1)  # after COMMAND_TIMEOUT
        self.node.bus_callback()  # a bus turn after the timeout must not send it
        self.assertEqual(self.rs.moves, [])

    def test_streams_keep_running_during_moves(self):
        msgs = []
        thread = threading.Thread(target=lambda: msgs.extend(subscribe(self.host, 0.5, "massdist")))
        thread.start()
        for i in range(10):
            self.set_mass(motor_id=i % 4 + 1, position=0.01 * i)
        thread.join(2.0)
        self.assertFalse(thread.is_alive(), "the stream did not end, the node stopped publishing")
        self.assertEqual(len(self.rs.moves), 10)
        self.assertAlmostEqual(publish_rate(msgs), 200, delta=30)


class TestRWTorque(ServerTestBase):
    """The unary SetRWTorque over the real gRPC server"""

    def setUp(self):
        super().setUp()
        self.channel = grpc.insecure_channel(self.host)
        self.addCleanup(self.channel.close)
        self.stub = hardware_pb2_grpc.HardwareServiceStub(self.channel)

    def set_torque(self, *torques):
        fields = {f"torque_motor{i}": t for i, t in enumerate(torques, 1)}
        return self.stub.SetRWTorque(hardware_pb2.RWTorqueCommand(**fields), timeout=2.0)

    def assert_refused(self, code, *torques):
        with self.assertRaises(grpc.RpcError) as caught:
            self.set_torque(*torques)
        self.assertEqual(caught.exception.code(), code)
        return caught.exception

    def test_sends_the_4_torques_in_order(self):
        self.set_torque(0.01, -0.02, 0.03, -0.04)
        self.assertEqual(self.rw.torques, [(0.01, -0.02, 0.03, -0.04)])

    def test_unset_torques_are_0(self):
        self.set_torque(0.01)
        self.assertEqual(self.rw.torques, [(0.01, 0.0, 0.0, 0.0)])

    def test_the_limit_itself_is_allowed(self):
        self.set_torque(MAX_TORQUE_NM, -MAX_TORQUE_NM, 0, 0)
        self.assertEqual(self.rw.torques, [(MAX_TORQUE_NM, -MAX_TORQUE_NM, 0.0, 0.0)])

    def test_over_the_limit_refuses_all_4(self):
        for torques in ((0.051, 0, 0, 0), (0, 0, 0, -0.051), (0.01, math.nan, 0, 0), (0, 0, math.inf, 0)):
            with self.subTest(torques=torques):
                self.assert_refused(grpc.StatusCode.INVALID_ARGUMENT, *torques)
        self.assertEqual(self.rw.torques, [])

    def test_refusal_names_the_wheel(self):
        error = self.assert_refused(grpc.StatusCode.INVALID_ARGUMENT, 0, 0, 0.2, 0)
        self.assertIn("torque_motor3", error.details())

    def test_reply_stamp_is_when_the_torques_were_sent(self):
        before = time.time_ns()
        reply = self.set_torque(0.01, 0, 0, 0)
        self.assertGreaterEqual(reply.stamp.ToNanoseconds(), before)
        self.assertLessEqual(reply.stamp.ToNanoseconds(), time.time_ns())

    def test_only_the_vesc_thread_uses_the_vescs(self):
        self.set_torque(0.01, 0, 0, 0)
        self.assertEqual(self.rw.threads, {self.node.rw_timer.thread})

    def test_never_uses_the_rs485_bus(self):
        self.set_torque(0.01, 0, 0, 0)
        self.assertEqual([what for what in self.rs.log if isinstance(what, tuple)], [])

    def test_dead_vesc_thread_times_out_and_never_sends_late(self):
        self.node.rw_timer.cancel()
        self.node.rw_timer.thread.join(1.0)
        self.assert_refused(grpc.StatusCode.UNAVAILABLE, 0.01, 0, 0, 0)  # after COMMAND_TIMEOUT
        self.node.rw_callback()  # a VESC tick after the timeout must not send it
        self.assertEqual(self.rw.torques, [])

    def test_vesc_error_is_unavailable_and_stops_the_node(self):
        self.rw.torque_error = OSError("USB cable pulled")
        error = self.assert_refused(grpc.StatusCode.UNAVAILABLE, 0.01, 0, 0, 0)
        self.assertIn("USB cable pulled", error.details())
        time.sleep(1.1)
        self.assertFalse(self.node.is_alive())  # like a failed VESC read

    def test_rw_telemetry_keeps_200_hz_during_commands(self):
        msgs = []
        thread = threading.Thread(target=lambda: msgs.extend(subscribe(self.host, 0.5, "rwtele")))
        thread.start()
        for i in range(20):
            self.set_torque(0.001 * i, 0, 0, 0)
        thread.join(2.0)
        self.assertFalse(thread.is_alive(), "the stream did not end, the node stopped publishing")
        # then the watchdog's 0 Nm, nothing sends 0.019 Nm again
        self.assertEqual(self.rw.torques[:20], [(0.001 * i, 0.0, 0.0, 0.0) for i in range(20)])
        self.assertAlmostEqual(publish_rate(msgs), 200, delta=30)

    def test_watchdog_zeroes_a_torque_not_sent_again(self):
        with mock.patch.object(hardware_node, "TORQUE_WATCHDOG", 0.05):
            self.set_torque(0.01, 0, 0, 0)
            time.sleep(0.15)
        self.assertEqual(self.rw.torques, [(0.01, 0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 0.0)])  # 0 Nm once

    def test_torque_sent_again_in_time_is_kept(self):
        with mock.patch.object(hardware_node, "TORQUE_WATCHDOG", 0.05):
            for _ in range(10):
                self.set_torque(0.01, 0, 0, 0)
                time.sleep(0.02)
        self.assertEqual(set(self.rw.torques), {(0.01, 0.0, 0.0, 0.0)})

    def test_watchdog_sends_nothing_after_a_zero_torque(self):
        with mock.patch.object(hardware_node, "TORQUE_WATCHDOG", 0.05):
            self.set_torque(0.01, 0, 0, 0)
            self.set_torque(0, 0, 0, 0)
            time.sleep(0.15)
        self.assertEqual(self.rw.torques, [(0.01, 0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 0.0)])


@unittest.skipUnless(NODE_MODE, "needs the running node, run with --node")
class TestRunningNode(unittest.TestCase):
    """Runs against the real node: python -m hil_interface.hardware_node"""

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
        print("    python -m hil_interface.hardware_node")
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
                print("    python -m hil_interface.hardware_node")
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
                print("    python -m hil_interface.hardware_node")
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


def mass_command(host, method, command):
    """Sends one unary mass command and prints the reply or the error

    Args:
        method (str): stub method, like "SetMassPosition"
        command: its request message
    """
    with grpc.insecure_channel(host) as channel:
        stub = hardware_pb2_grpc.HardwareServiceStub(channel)
        try:
            reply = getattr(stub, method)(command, timeout=2.0)
        except grpc.RpcError as error:
            print(f"refused: {error.code().name}: {error.details()}")
            return
    has_motor = hasattr(command, "motor_id") and command.motor_id
    target = f"servo {command.motor_id}" if has_motor else "all servos"
    print(f"{method} {target}, sent at {reply.stamp.ToDatetime()}")


def _mass_args(flag, count):
    """The count values after flag, plus the optional speed, as strings"""
    args = sys.argv[sys.argv.index(flag) + 1 :]
    if len(args) > count and not args[count].startswith("-"):
        return args[: count + 1]
    return args[:count] + ["0"]  # speed 0: the node's default


class NodeUI:
    """Tkinter window for the node: every topic live and the mass commands.

    One thread per stream keeps the newest message, the window shows it every
    PERIOD_MS. A stream that drops (node stopped) retries once a second. The
    mass commands run in their own thread, so a slow reply never freezes the
    window. The node checks the values, a refused command shows its reason.
    """

    PERIOD_MS = 50  # window refresh, 20 Hz

    def __init__(self, host, title="Hardware node"):
        import tkinter as tk
        from tkinter import messagebox, ttk

        self.messagebox = messagebox
        self.host = host
        self.channel = grpc.insecure_channel(host)
        self.stub = hardware_pb2_grpc.HardwareServiceStub(self.channel)
        self.running = True
        self.lock = threading.Lock()
        self.latest = {topic: None for topic in TOPICS}  # (arrival ns, message)
        self.counts = {topic: 0 for topic in TOPICS}
        self.errors = {topic: "connecting" for topic in TOPICS}  # None: streaming
        self.streams = {}
        self.rates = {topic: 0.0 for topic in TOPICS}
        self.rate_counts = dict(self.counts)
        self.rate_time = time.monotonic()
        self.results = queue.Queue()  # command results for the Tk thread
        self.torque_command = None  # sent again every tick, the node holds a torque only 0.2 s

        self.root = tk.Tk()
        self.root.title(f"{title} - {host}")
        self.root.protocol("WM_DELETE_WINDOW", self.close)
        bold = ("TkDefaultFont", 9, "bold")
        mono = ("TkFixedFont", 10)

        def value_label(parent, row, column, width=10):
            var = tk.StringVar(value="---")
            ttk.Label(parent, textvariable=var, font=mono, width=width, anchor="e").grid(
                row=row, column=column, padx=6, pady=2)
            return var

        def stream_label(frame, row, columnspan):
            var = tk.StringVar(value="connecting")
            ttk.Label(frame, textvariable=var, foreground="gray").grid(
                row=row, column=0, columnspan=columnspan, sticky="w", padx=6, pady=(4, 0))
            return var

        # attitude
        att = ttk.LabelFrame(self.root, text="Attitude (SubscribeAttitude)", padding=6)
        att.grid(row=0, column=0, sticky="nsew", padx=8, pady=4)
        self.att_vars = {}
        for row, (name, field, unit) in enumerate((
            ("Roll", "roll", "deg"), ("Pitch", "pitch", "deg"), ("Yaw", "yaw", "deg"),
            ("X rate", "x_rate", "deg/s"), ("Y rate", "y_rate", "deg/s"), ("Z rate", "z_rate", "deg/s"),
        )):
            ttk.Label(att, text=name, font=bold).grid(row=row, column=0, sticky="w", padx=6)
            self.att_vars[field] = value_label(att, row, 1)
            ttk.Label(att, text=unit).grid(row=row, column=2, sticky="w")
        self.att_stream = stream_label(att, 6, 3)

        # reaction wheels
        rw = ttk.LabelFrame(self.root, text="Reaction wheels (SubscribeRWTele, SetRWTorque)", padding=6)
        rw.grid(row=0, column=1, sticky="nsew", padx=8, pady=4)
        for column, head in enumerate(("Motor", "RPM", "Power (W)", "Vin (V)", f"Torque (Nm, +-{MAX_TORQUE_NM})")):
            ttk.Label(rw, text=head, font=bold).grid(row=0, column=column, padx=6)
        self.rw_vars, self.torque_vars = [], []
        for k in range(4):
            ttk.Label(rw, text=f"RW{k + 1}").grid(row=k + 1, column=0, padx=6)
            self.rw_vars.append([value_label(rw, k + 1, column) for column in (1, 2, 3)])
            torque = tk.StringVar(value="0.0")
            ttk.Entry(rw, textvariable=torque, width=8).grid(row=k + 1, column=4, padx=4, pady=2)
            self.torque_vars.append(torque)
        torque_buttons = ttk.Frame(rw)
        torque_buttons.grid(row=5, column=0, columnspan=5, sticky="e", pady=(4, 0))
        ttk.Button(torque_buttons, text="Set torque", command=self.on_set_torque).pack(side="left", padx=2)
        ttk.Button(torque_buttons, text="Zero torque", command=self.on_zero_torque).pack(side="left", padx=2)
        self.rw_stream = stream_label(rw, 6, 5)

        # masses: positions and the commands
        mass = ttk.LabelFrame(self.root, text="Masses (SubscribeMassDist, SetMassPosition, SetMassRelative, MassGoHome)",
                              padding=6)
        mass.grid(row=1, column=0, columnspan=2, sticky="nsew", padx=8, pady=4)
        heads = ("Servo", "Position (m)", "Speed (RPM)", "Acc", "Absolute (m)", "", "Relative (m)", "", "")
        for column, head in enumerate(heads):
            ttk.Label(mass, text=head, font=bold).grid(row=0, column=column, padx=6)
        self.mass_vars, self.speed_vars, self.acc_vars, self.abs_vars, self.rel_vars = [], [], [], [], []
        for k in range(4):
            row = k + 1
            ttk.Label(mass, text=f"M{k + 1}").grid(row=row, column=0, padx=6)
            self.mass_vars.append(value_label(mass, row, 1))
            entries = [tk.StringVar(value=v) for v in (str(DEFAULT_SPEED), "255", "0.0", "0.01")]
            for column, var in zip((2, 3, 4, 6), entries):
                ttk.Entry(mass, textvariable=var, width=8).grid(row=row, column=column, padx=4, pady=2)
            ttk.Button(mass, text="Go to", command=lambda i=k: self.on_abs(i)).grid(row=row, column=5, padx=2)
            ttk.Button(mass, text="Move", command=lambda i=k: self.on_rel(i)).grid(row=row, column=7, padx=2)
            ttk.Button(mass, text="Stop", command=lambda i=k: self.on_stop(i)).grid(row=row, column=8, padx=2)
            for store, var in zip((self.speed_vars, self.acc_vars, self.abs_vars, self.rel_vars), entries):
                store.append(var)
        bottom = ttk.Frame(mass)
        bottom.grid(row=5, column=0, columnspan=len(heads), sticky="ew", pady=(6, 0))
        tk.Button(bottom, text="STOP ALL (Esc)", bg="#c62828", fg="white", activebackground="#b71c1c",
                  activeforeground="white", command=self.on_stop_all).pack(side="left", padx=6)
        ttk.Button(bottom, text="Home all", command=self.on_home_all).pack(side="left", padx=6)
        self.root.bind("<Escape>", lambda event: self.on_stop_all())
        self.mass_stream = tk.StringVar(value="connecting")
        ttk.Label(bottom, textvariable=self.mass_stream, foreground="gray").pack(side="left", padx=6)

        self.status = tk.StringVar(value=f"Node at {host}")
        ttk.Label(self.root, textvariable=self.status, padding=8).grid(row=2, column=0, columnspan=2, sticky="w")

        for topic in TOPICS:
            threading.Thread(target=self._listen, args=(topic,), daemon=True).start()
        self.root.after(self.PERIOD_MS, self.tick)

    # streams, one thread each

    def _listen(self, topic):
        method, request = TOPICS[topic]
        while self.running:
            stream = getattr(self.stub, method)(request())
            self.streams[topic] = stream
            try:
                for msg in stream:
                    with self.lock:
                        self.latest[topic] = (time.time_ns(), msg)
                        self.counts[topic] += 1
                        self.errors[topic] = None
            except grpc.RpcError as error:
                if not self.running:
                    return
                with self.lock:
                    self.errors[topic] = error.code().name
            time.sleep(1.0)  # the node is gone or restarting, try again

    # commands, one thread each

    def _command(self, text, method, request):
        def run():
            try:
                getattr(self.stub, method)(request, timeout=2.0)
            except grpc.RpcError as error:
                self.results.put(f"{text}: refused, {error.code().name}: {error.details()}")
            else:
                self.results.put(f"{text}: sent")

        self.status.set(f"{text} ...")
        threading.Thread(target=run, daemon=True).start()

    def _move_values(self, k, dist_var, what):
        """(dist, speed, acc) from row k, None and a status message if one is not a number"""
        try:
            dist = float(dist_var.get())
            speed = int(self.speed_vars[k].get())
            acc = int(self.acc_vars[k].get())
        except ValueError:
            self.status.set(f"M{k + 1}: {what}, speed and acc must be numbers (speed and acc whole)")
            return None
        if speed < 0 or acc < 0:
            self.status.set(f"M{k + 1}: speed and acc must not be negative")
            return None
        return dist, speed, acc

    def on_abs(self, k):
        values = self._move_values(k, self.abs_vars[k], "absolute position")
        if values:
            dist, speed, acc = values
            self._command(f"M{k + 1} go to {dist:g} m at {speed} RPM", "SetMassPosition",
                          hardware_pb2.MassPositionCommand(motor_id=k + 1, position=dist, speed=speed, acc=acc))

    def on_rel(self, k):
        values = self._move_values(k, self.rel_vars[k], "relative distance")
        if values:
            dist, speed, acc = values
            self._command(f"M{k + 1} move {dist:+g} m at {speed} RPM", "SetMassRelative",
                          hardware_pb2.MassRelativeCommand(motor_id=k + 1, distance=dist, speed=speed, acc=acc))

    def on_stop(self, k):
        try:
            acc = int(self.acc_vars[k].get())
        except ValueError:
            acc = 0  # a stop is never refused for a bad entry, 0 stops at once
        acc = acc if 0 <= acc <= 255 else 0
        self._command(f"M{k + 1} stop (acc {acc})", "MassStop",
                      hardware_pb2.MassStopCommand(motor_id=k + 1, acc=acc))

    def on_stop_all(self):
        """No question first, all 4 stop at once"""
        self._command("STOP ALL", "MassStop", hardware_pb2.MassStopCommand())

    def on_set_torque(self):
        try:
            torques = [float(var.get()) for var in self.torque_vars]
        except ValueError:
            self.status.set("Torques must be numbers (Nm)")
            return
        fields = {f"torque_motor{i}": t for i, t in enumerate(torques, 1)}
        command = hardware_pb2.RWTorqueCommand(**fields)
        self.torque_command = command if any(torques) else None
        self._command("Torque " + " ".join(f"{t:+g}" for t in torques) + " Nm", "SetRWTorque", command)

    def on_zero_torque(self):
        for var in self.torque_vars:
            var.set("0.0")
        # ponytail: a resend already on the way can land after this 0, the
        # node's watchdog zeroes it 0.2 s later
        self.torque_command = None
        self._command("Zero torque", "SetRWTorque", hardware_pb2.RWTorqueCommand())

    def _resend_torque(self):
        """The torque of Set torque again, once per tick, stops at the first refusal"""
        command = self.torque_command
        if command is None:
            return

        def done(future):
            if future.exception() is not None and self.torque_command is command:
                self.torque_command = None
                self.results.put(f"Torque not sent again, {future.exception().code().name}: "
                                 "the node sets 0 Nm after 0.2 s")

        self.stub.SetRWTorque.future(command, timeout=1.0).add_done_callback(done)

    def on_home_all(self):
        if self.messagebox.askyesno("Home all", "Send all 4 masses home?", parent=self.root):
            self._command("Home all", "MassGoHome", hardware_pb2.MassGoHomeCommand())

    # window

    @staticmethod
    def _fmt(value, spec):
        return "---" if math.isnan(value) else format(value, spec)

    def _stream_text(self, topic, entry, error, age_name):
        if error is not None:
            return f"{error}, retrying" if error != "connecting" else "connecting"
        arrival_ns, msg = entry
        age_ms = (arrival_ns - msg.header.stamp.ToNanoseconds()) / 1e6
        return f"{self.rates[topic]:5.0f} Hz   seq {msg.header.seq}   {age_name} {age_ms:6.1f} ms"

    def tick(self):
        self._resend_torque()
        with self.lock:
            latest, counts, errors = dict(self.latest), dict(self.counts), dict(self.errors)
        now = time.monotonic()
        if now - self.rate_time >= 1.0:
            for topic in TOPICS:
                self.rates[topic] = (counts[topic] - self.rate_counts[topic]) / (now - self.rate_time)
            self.rate_counts, self.rate_time = counts, now

        if latest["attitude"] is not None:
            msg = latest["attitude"][1]
            for field, var in self.att_vars.items():
                var.set(self._fmt(math.degrees(getattr(msg, field)), "10.3f"))
            self.att_stream.set(self._stream_text("attitude", latest["attitude"], errors["attitude"], "latency"))
        else:
            self.att_stream.set(errors["attitude"] or "connecting")

        if latest["rwtele"] is not None:
            msg = latest["rwtele"][1]
            for motor, row in zip(msg.motors, self.rw_vars):
                for var, value, spec in zip(row, (motor.rpm, motor.power, motor.vin), ("10.1f", "9.2f", "8.2f")):
                    var.set(self._fmt(value, spec))
            self.rw_stream.set(self._stream_text("rwtele", latest["rwtele"], errors["rwtele"], "age"))
        else:
            self.rw_stream.set(errors["rwtele"] or "connecting")

        if latest["massdist"] is not None:
            msg = latest["massdist"][1]
            positions = (msg.dist_one, msg.dist_two, msg.dist_three, msg.dist_four)
            for var, position in zip(self.mass_vars, positions):
                var.set(self._fmt(position, "10.4f"))
            self.mass_stream.set(self._stream_text("massdist", latest["massdist"], errors["massdist"], "age"))
        else:
            self.mass_stream.set(errors["massdist"] or "connecting")

        while True:
            try:
                self.status.set(self.results.get_nowait())
            except queue.Empty:
                break
        self.root.after(self.PERIOD_MS, self.tick)

    def run(self):
        self.root.mainloop()

    def close(self):
        self.running = False
        for stream in list(self.streams.values()):
            stream.cancel()
        self.channel.close()
        self.root.destroy()


def start_mock_node():
    """The real InterfaceNode and gRPC server in this process, on the fake
    drivers of the unit tests, with moving values. For --ui --mock.

    Returns:
        tuple: (node, server, host)
    """
    vn, rs, rw = FakeVN(), FakeRS(), FakeRW()
    vn.vn_read = lambda: [0.2 * math.sin(time.time()), 0.1 * math.cos(time.time()), 0.0]
    vn.vn_read_rate = lambda: [0.2 * math.cos(time.time()), -0.1 * math.sin(time.time()), 0.0]
    rs.yaw_step = 0.05  # deg per HWT101 read
    for name, fake in (("VNInterface", vn), ("RSInterface", rs), ("VESCInterface", rw)):
        mock.patch.object(hardware_node, name, return_value=fake).start()
    node = InterfaceNode()
    server = grpc.server(futures.ThreadPoolExecutor(max_workers=8))
    hardware_pb2_grpc.add_HardwareServiceServicer_to_server(HardwareServicer(node), server)
    port = server.add_insecure_port("localhost:0")  # any free port
    server.start()
    return node, server, f"localhost:{port}"


def _seconds_after(flag):
    arg = sys.argv[sys.argv.index(flag) + 1 :][:1]
    return float(arg[0]) if arg and not arg[0].startswith("-") else None


if __name__ == "__main__":
    if UI_MODE and MOCK_MODE:
        mock_node, mock_server, mock_host = start_mock_node()
        try:
            NodeUI(mock_host, "Hardware node (mock)").run()
        finally:
            mock_server.stop(0.5)
            mock_node.close()
    elif UI_MODE:
        NodeUI(HOST).run()
    elif SET_MASS_MODE:
        motor, position, speed = _mass_args("--set-mass", 2)
        mass_command(HOST, "SetMassPosition", hardware_pb2.MassPositionCommand(
            motor_id=int(motor), position=float(position), speed=int(speed)))
    elif MASS_REL_MODE:
        motor, distance, speed = _mass_args("--mass-rel", 2)
        mass_command(HOST, "SetMassRelative", hardware_pb2.MassRelativeCommand(
            motor_id=int(motor), distance=float(distance), speed=int(speed)))
    elif RW_TORQUE_MODE:
        args = sys.argv[sys.argv.index("--rw-torque") + 1 :][:4]
        torques = [float(arg) for arg in args] + [0.0] * (4 - len(args))
        command = hardware_pb2.RWTorqueCommand(**{f"torque_motor{i}": t for i, t in enumerate(torques, 1)})
        with grpc.insecure_channel(HOST) as channel:
            stub = hardware_pb2_grpc.HardwareServiceStub(channel)
            try:
                reply = stub.SetRWTorque(command, timeout=2.0)
                print(f"torques {torques} Nm, sent at {reply.stamp.ToDatetime()}")
                if any(torques):
                    print("sent again at 20 Hz (the node holds a torque 0.2 s), Ctrl+C stops the wheels")
                    try:
                        while True:
                            time.sleep(0.05)
                            stub.SetRWTorque(command, timeout=2.0)
                    finally:
                        stub.SetRWTorque(hardware_pb2.RWTorqueCommand(), timeout=2.0)
                        print("0 Nm sent")
            except grpc.RpcError as error:
                print(f"refused: {error.code().name}: {error.details()}")
            except KeyboardInterrupt:
                pass
    elif MASS_STOP_MODE:
        args = sys.argv[sys.argv.index("--mass-stop") + 1 :]
        motor = int(args[0]) if args and not args[0].startswith("-") else 0
        mass_command(HOST, "MassStop", hardware_pb2.MassStopCommand(motor_id=motor))
    elif MASS_HOME_MODE:
        mass_command(HOST, "MassGoHome", hardware_pb2.MassGoHomeCommand())
    elif ECHO_ALL_MODE:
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
