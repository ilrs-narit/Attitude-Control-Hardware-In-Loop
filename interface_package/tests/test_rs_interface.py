"""Unit tests and a manual test UI for RSInterface in hil_interface/drivers/rs_interface.py
(MKS servos over the MKS serial protocol + WITMOTION HWT101 over Modbus RTU,
both on one RS485 port).

Unit tests (the bus is simulated, no hardware needed):
    python -m unittest tests/test_rs_interface.py -v

Print encoders and IMU yaw in a loop:
    python tests/test_rs_interface.py

Test UI on the real motors:
    python tests/test_rs_interface.py --ui

Test UI with simulated motors (no hardware):
    python tests/test_rs_interface.py --ui --mock
"""

import sys
import time
import types
import unittest
from unittest import mock

UI_MODE = "--ui" in sys.argv
MOCK_MODE = "--mock" in sys.argv

try:
    import serial
except ImportError:
    # the unit tests simulate the bus, pyserial is only needed to import the
    # module under test
    serial = types.ModuleType("serial")
    serial.Serial = mock.MagicMock()
    serial.SerialException = type("SerialException", (IOError,), {})
    sys.modules["serial"] = serial

from hil_interface.drivers import rs_interface  # noqa: E402
from hil_interface.drivers.rs_interface import (  # noqa: E402
    AXIS_SIGN,
    BUS_ERRORS,
    BUS_SILENT_S,
    COUNTS_PER_REV,
    IMU_GUARD,
    MAX_ACC,
    MAX_DIST_M,
    MAX_SPEED,
    PITCH_M,
    RSInterface,
    _crc16,
    _sum8,
)


class FakeServo:
    """Simulated MKS servo: position moves toward the target at the commanded speed."""

    def __init__(self):
        self.answers = True  # False: behaves like an unplugged motor
        self.refuses = False  # True: answers status 0 to every command
        self.commands = []  # (function, data) per command
        self._pos = 0.0  # counts
        self._target = 0.0
        self._rpm = 0
        self._last = time.time()

    def _update(self):
        now = time.time()
        step = self._rpm / 60 * COUNTS_PER_REV * (now - self._last)
        self._last = now
        error = self._target - self._pos
        self._pos = self._target if abs(error) <= step else self._pos + step * (1 if error > 0 else -1)

    def answer(self, function, data):
        """The reply data for one request, None for no answer"""
        if not self.answers:
            return None
        self._update()
        if function == 0x31:
            return round(self._pos).to_bytes(6, "big", signed=True)
        self.commands.append((function, data))
        if self.refuses:
            return b"\x00"
        moving = self._pos != self._target
        if function == 0x91:
            self._rpm, self._target = 300, 0.0
        elif function in (0xF4, 0xF5):
            speed, acc = int.from_bytes(data[0:2], "big"), data[2]
            counts = int.from_bytes(data[3:7], "big", signed=True)
            if speed == 0:  # stop: status 0 when it was not moving, like the real servo
                self._target = self._pos
                return b"\x02" if moving else b"\x00"
            self._rpm = speed
            self._target = self._pos + counts if function == 0xF4 else float(counts)
        return b"\x01"


class FakeBus:
    """Simulated RS485 port with the HWT101 at 0x60 (Modbus RTU) and 4 MKS
    servos at 1-4. Stands in for serial.Serial."""

    def __init__(self, port, baudrate, timeout=None, exclusive=None):
        self.port, self.baudrate, self.timeout, self.exclusive = port, baudrate, timeout, exclusive
        self.imu_words = [0] * 7  # 0x39 GZ ... 0x3F yaw
        self.imu_answers = True
        self.corrupt = False  # True: flips a bit of the next replies
        self.late = b""  # bytes of a frame a servo sent by itself, they come before the next reply
        self.servos = {addr: FakeServo() for addr in (1, 2, 3, 4)}
        self.requests = []
        self._reply = b""
        # like the real HWT101: after an 0xFF on the bus it swallows the next frame
        self.imu_swallows_next = False

    def reset_input_buffer(self):
        self._reply = b""

    def flush(self):
        pass

    def write(self, request):
        self.requests.append(request)
        if self.imu_swallows_next and request[0] == 0x60:
            self._reply = b""
        else:
            self._reply = self._answer(request) or b""
        self.imu_swallows_next = 0xFF in request + self._reply
        if self.late and len(request) > len(IMU_GUARD):  # the guard gets no reply
            self._reply, self.late = self.late + self._reply, b""
        if self.corrupt and self._reply:
            self._reply = bytes([self._reply[0] ^ 1]) + self._reply[1:]

    def _answer(self, request):
        if request[0] == 0xFA:  # MKS
            servo = self.servos.get(request[1])
            if servo is None or _sum8(request[:-1]) != request[-1:]:
                return None
            data = servo.answer(request[2], request[3:-1])
            if data is None:
                return None
            reply = bytes([0xFB, request[1], request[2]]) + data
            return reply + _sum8(reply)
        if request[0] == 0x60 and request[1] == 3 and self.imu_answers and _crc16(request[:-2]) == request[-2:]:
            register = int.from_bytes(request[2:4], "big")
            count = int.from_bytes(request[4:6], "big")
            words = self.imu_words[register - 0x39:][:count] if register == 0x39 else [0] * count
            data = bytes([0x60, 3, 2 * count]) + b"".join(w.to_bytes(2, "big") for w in words)
            return data + _crc16(data)
        return None

    def read(self, n):
        reply, self._reply = self._reply[:n], self._reply[n:]
        return reply


def connect():
    """RSInterface on the real bus, or on a simulated bus with --mock"""
    if MOCK_MODE:
        rs_interface.serial.Serial = FakeBus
    return RSInterface()


class RSInterfaceTestBase(unittest.TestCase):
    def setUp(self):
        # create: another test file may have put a serial stand-in without Serial
        patcher = mock.patch.object(rs_interface.serial, "Serial", side_effect=FakeBus, create=True)
        self.serial_class = patcher.start()
        self.addCleanup(patcher.stop)
        self.rs = RSInterface()
        self.bus = self.rs._port
        self.servos = [self.bus.servos[addr] for addr in (1, 2, 3, 4)]

    @staticmethod
    def last_move(servo):
        """(function, acc, speed, counts) of the last move command sent"""
        function, data = servo.commands[-1]
        return function, data[2], int.from_bytes(data[0:2], "big"), int.from_bytes(data[3:7], "big", signed=True)


class TestInit(RSInterfaceTestBase):
    def test_opens_one_locked_port(self):
        self.serial_class.assert_called_once_with("/dev/rs485", 115200, timeout=0.05, exclusive=True)


class TestFrames(unittest.TestCase):
    def test_crc_matches_the_modbus_reference_frame(self):
        # 01 03 00 00 00 0A C5 CD is the usual Modbus RTU example frame
        self.assertEqual(_crc16(bytes.fromhex("01030000000A")), bytes.fromhex("C5CD"))

    def test_sum8_matches_the_mks_frames_seen_on_the_rig(self):
        self.assertEqual(_sum8(bytes.fromhex("FA0130")), bytes.fromhex("2B"))
        self.assertEqual(_sum8(bytes.fromhex("FB013000000000201E")), bytes.fromhex("6A"))


class TestImu(RSInterfaceTestBase):
    def test_rate_and_yaw_are_scaled(self):
        self.bus.imu_words = [16384, 0, 0, 0, 0, 0, 8192]
        self.assertEqual(self.rs.yaw_imu_read(), [1000.0, 45.0])

    def test_negative_values(self):
        self.bus.imu_words = [65536 - 16384, 0, 0, 0, 0, 0, 65536 - 8192]
        self.assertEqual(self.rs.yaw_imu_read(), [-1000.0, -45.0])

    def test_one_request_for_gz_to_yaw(self):
        self.rs.yaw_imu_read()
        request = bytes.fromhex("600300390007")
        self.assertEqual(self.bus.requests, [IMU_GUARD, request + _crc16(request)])

    def test_answers_after_an_ff_on_the_bus(self):
        # servo 1 at a positive position: its encoder reply is full of 0xFF
        self.servos[0]._pos = AXIS_SIGN * 10 * COUNTS_PER_REV
        for _ in range(3):
            self.rs.servo_position_read_axis(1)
            self.assertEqual(self.rs.yaw_imu_read(), [0.0, 0.0])

    def test_without_the_guard_the_fake_hwt101_does_not_answer(self):
        # the check of the simulation itself, so the test above means something
        self.servos[0]._pos = AXIS_SIGN * 10 * COUNTS_PER_REV
        self.rs.servo_position_read_axis(1)
        with mock.patch.object(rs_interface, "IMU_GUARD", b""), self.assertRaises(rs_interface.NoResponseError):
            self.rs.yaw_imu_read()

    def test_no_answer_raises_a_bus_error(self):
        self.bus.imu_answers = False
        with self.assertRaises(rs_interface.NoResponseError):
            self.rs.yaw_imu_read()

    def test_broken_reply_raises_a_bus_error(self):
        self.bus.corrupt = True
        with self.assertRaises(rs_interface.InvalidResponseError):
            self.rs.yaw_imu_read()

    def test_reply_shifted_by_a_late_servo_frame_is_found(self):
        # on the rig: fb 01 f3 60 03 0e ..., a servo frame came first
        self.bus.late = bytes.fromhex("fb01f3")
        self.bus.imu_words = [0, 0, 0, 0, 0, 0, 8192]
        self.assertEqual(self.rs.yaw_imu_read(), [0.0, 45.0])

    def test_late_frame_in_the_buffer_is_dropped(self):
        # an MKS servo sends "move complete" by itself, it must not be taken
        # as the start of the IMU reply
        self.bus._reply = bytes.fromhex("FB01F502F1")
        self.bus.imu_words = [0, 0, 0, 0, 0, 0, 8192]
        self.assertEqual(self.rs.yaw_imu_read(), [0.0, 45.0])


class TestSilence(RSInterfaceTestBase):
    def test_waits_the_silence_after_the_last_reply(self):
        self.rs._last_reply = 100.0
        # the clock stands still 0.1 ms after the last reply, so the wait does
        # not depend on how fast this machine runs the test
        with mock.patch.object(rs_interface.time, "monotonic", return_value=100.0001), \
                mock.patch.object(rs_interface.time, "sleep") as sleep:
            self.rs.servo_position_read_axis(1)  # no IMU_GUARD and its own silence
        sleep.assert_called_once()
        self.assertAlmostEqual(sleep.call_args.args[0], BUS_SILENT_S - 0.0001)

    def test_no_wait_when_the_bus_was_quiet_long_enough(self):
        self.rs._last_reply = time.monotonic() - 1
        with mock.patch.object(rs_interface.time, "sleep") as sleep:
            self.rs.servo_position_read_axis(1)
        sleep.assert_not_called()

    def test_servo_and_imu_share_the_reply_time(self):
        self.rs._last_reply = 0
        self.rs.servo_position_read_axis(1)
        self.assertGreater(self.rs._last_reply, 0)


class TestEncoder(RSInterfaceTestBase):
    def test_one_turn_each_way(self):
        # the encoder counts the other way than the axis, see AXIS_SIGN
        self.servos[0]._pos = AXIS_SIGN * COUNTS_PER_REV
        self.servos[1]._pos = AXIS_SIGN * -COUNTS_PER_REV
        self.assertEqual(self.rs.servo_encoder_read(), [360.0, -360.0, 0.0, 0.0])
        self.assertEqual(self.rs.servo_position_read(), [PITCH_M, -PITCH_M, 0.0, 0.0])

    def test_reply_seen_on_the_rig(self):
        # servo 1 on the rig: FB 01 31 00 00 00 00 20 1E 6B, 0x201E counts
        self.servos[0]._pos = 0x201E
        self.assertAlmostEqual(self.rs.servo_position_read_axis(1), AXIS_SIGN * 0x201E / COUNTS_PER_REV * PITCH_M)

    def test_int48_beyond_32_bits(self):
        self.servos[0]._pos = -(1 << 40)
        self.assertEqual(self.rs.servo_encoder_read()[0], AXIS_SIGN * -(1 << 40) * 360.0 / COUNTS_PER_REV)

    def test_one_request_per_axis(self):
        self.rs.servo_position_read_axis(2)
        self.assertEqual(self.bus.requests, [bytes.fromhex("FA02312D")])

    def test_motor_that_does_not_answer_gives_none(self):
        self.servos[2].answers = False
        self.assertEqual(self.rs.servo_encoder_read(), [0.0, 0.0, None, 0.0])
        self.assertEqual(self.rs.servo_position_read(), [0.0, 0.0, None, 0.0])

    def test_broken_reply_gives_none(self):
        self.bus.corrupt = True
        self.assertIsNone(self.rs.servo_position_read_axis(1))

    def test_one_axis_that_does_not_answer_gives_none(self):
        self.servos[3].answers = False
        self.assertIsNone(self.rs.servo_position_read_axis(4))

    def test_one_axis_invalid_number_raises(self):
        with self.assertRaises(ValueError):
            self.rs.servo_position_read_axis(5)


class TestMove(RSInterfaceTestBase):
    def test_relative_move_frame(self):
        self.rs.servo_move_relative_axis(2, -PITCH_M, speed=600, acc=10)
        # FA 02 F4, speed 0x0258, acc 0x0A, +16384 counts (AXIS_SIGN), sum8
        frame = bytes.fromhex("FA02F402580A00004000")
        self.assertEqual(self.bus.requests[-1], frame + _sum8(frame))

    def test_absolute_move_in_metres(self):
        self.rs.servo_move_abs_axis(3, 2 * PITCH_M, speed=300, acc=2)
        self.assertEqual(self.last_move(self.servos[2]), (0xF5, 2, 300, AXIS_SIGN * 2 * COUNTS_PER_REV))

    def test_only_the_chosen_servo_moves(self):
        self.rs.servo_move_relative_axis(4, 0.01)
        self.assertEqual([len(servo.commands) for servo in self.servos], [0, 0, 0, 1])

    def test_dist_speed_and_acc_are_clamped(self):
        max_counts = AXIS_SIGN * round(MAX_DIST_M / PITCH_M * COUNTS_PER_REV)
        cases = [
            ((2.0, 9999, 999), (MAX_ACC, MAX_SPEED, max_counts)),
            ((-2.0, 5, -1), (0, 5, -max_counts)),
        ]
        for move, function in ((self.rs.servo_move_relative_axis, 0xF4), (self.rs.servo_move_abs_axis, 0xF5)):
            for (dist, speed, acc), expected in cases:
                with self.subTest(move=move.__name__, dist=dist):
                    move(1, dist, speed=speed, acc=acc)
                    self.assertEqual(self.last_move(self.servos[0]), (function, *expected))

    def test_invalid_servo_num_is_refused_and_nothing_is_sent(self):
        for servo_num in (0, 5, -1):
            with self.subTest(servo_num=servo_num):
                with self.assertRaises(ValueError):
                    self.rs.servo_move_relative_axis(servo_num, 0.01)
        self.assertEqual(self.bus.requests, [])

    def test_no_answer_raises(self):
        self.servos[0].answers = False
        with self.assertRaises(rs_interface.NoResponseError):
            self.rs.servo_move_abs_axis(1, 0.01)

    def test_refused_move_raises(self):
        self.servos[0].refuses = True
        with self.assertRaisesRegex(rs_interface.InvalidResponseError, "refused"):
            self.rs.servo_move_relative_axis(1, 0.01)

    def test_simulated_servo_reaches_the_target(self):
        self.rs.servo_move_relative_axis(1, PITCH_M / 4, speed=MAX_SPEED, acc=255)
        time.sleep(0.02)  # a quarter turn at 3000 RPM takes 5 ms
        self.assertEqual(self.rs.servo_encoder_read()[0], 90.0)  # read back with the sign it was moved

    def test_position_reads_back_with_the_commanded_sign(self):
        for target in (0.002, -0.002):
            with self.subTest(target=target):
                self.rs.servo_move_abs_axis(1, target, speed=MAX_SPEED, acc=255)
                time.sleep(0.05)  # half a turn at 3000 RPM takes 10 ms
                self.assertAlmostEqual(self.rs.servo_position_read_axis(1), target, delta=1e-6)

    def test_relative_move_adds_with_its_sign(self):
        self.rs.servo_move_abs_axis(1, 0.002, speed=MAX_SPEED, acc=255)
        time.sleep(0.05)
        self.rs.servo_move_relative_axis(1, -0.003, speed=MAX_SPEED, acc=255)
        time.sleep(0.05)
        self.assertAlmostEqual(self.rs.servo_position_read_axis(1), -0.001, delta=1e-6)


class TestStopAndHome(RSInterfaceTestBase):
    def test_stop_sends_speed_zero_with_the_given_acc(self):
        self.rs.servo_stop_relative_axis(1, acc=0)
        self.rs.servo_stop_abs_axis(2)
        self.assertEqual(self.last_move(self.servos[0]), (0xF4, 0, 0, 0))
        self.assertEqual(self.last_move(self.servos[1]), (0xF5, 255, 0, 0))

    def test_stop_of_a_motor_that_is_not_moving_is_ok(self):
        # the real servo answers status 0 then, FB 01 F5 00 F1 on the rig
        self.rs.servo_stop_abs_axis(1, acc=0)
        self.rs.servo_stop_relative_axis(1, acc=0)

    def test_reply_shifted_by_a_late_frame_is_found(self):
        # on the rig: the tail of a "stop complete" frame of servo 4 came
        # first, the reply read 04 f4 00 f3 fb
        self.bus.late = bytes.fromhex("04f400f3")
        self.rs.servo_stop_relative_axis(4, acc=0)
        self.bus.late = bytes.fromhex("04f400f3")
        self.servos[3]._pos = 0x201E
        self.assertAlmostEqual(self.rs.servo_position_read_axis(4), AXIS_SIGN * 0x201E / COUNTS_PER_REV * PITCH_M)

    def test_reply_after_a_whole_frame_of_another_servo_is_found(self):
        # on the rig: fb 03 f5 02 f5, the "move complete" of servo 3, read as
        # the reply of servo 4
        self.bus.late = bytes.fromhex("fb03f502f5")
        self.rs.servo_move_abs_axis(4, 0.01)
        self.assertEqual(self.servos[3].commands[-1][0], 0xF5)

    def test_garbage_without_the_reply_raises(self):
        self.servos[3].answers = False
        self.bus.late = bytes.fromhex("04f400f3fb")
        with self.assertRaisesRegex(rs_interface.InvalidResponseError, "bad reply from servo 4"):
            self.rs.servo_stop_relative_axis(4, acc=0)

    def test_stop_without_answer_raises(self):
        self.servos[0].answers = False
        with self.assertRaises(rs_interface.NoResponseError):
            self.rs.servo_stop_abs_axis(1)

    def test_go_home(self):
        self.rs.servo_go_home(3)
        self.assertEqual(self.bus.requests[-1], bytes.fromhex("FA03918E"))
        self.assertEqual(self.servos[2].commands, [(0x91, b"")])

    def test_refused_home_raises(self):
        self.servos[2].refuses = True
        with self.assertRaises(rs_interface.InvalidResponseError):
            self.rs.servo_go_home(3)


class ServoTestUI:
    """Tkinter panel to move each MKS servo on its own.

    Each row: set speed (RPM) and acc, then move by a relative angle (deg) or to
    an absolute position (m on the lead screw). Stop sends speed 0 for the last
    mode used. Encoders and IMU are read every PERIOD_MS.
    """

    PERIOD_MS = 200
    MAX_RPM = MAX_SPEED

    def __init__(self, rs):
        import tkinter as tk
        from tkinter import ttk

        self.rs = rs
        self.servo_addrs = rs._servo_addr
        self.last_mode = ["rel"] * len(self.servo_addrs)

        self.root = tk.Tk()
        self.root.title("MKS servo test" + (" (mock)" if MOCK_MODE else ""))

        top = ttk.Frame(self.root, padding=8)
        top.grid(row=0, column=0, sticky="ew")
        ttk.Button(top, text="Home all", command=self.on_home_all).grid(row=0, column=0, padx=2)
        tk.Button(top, text="STOP ALL", bg="#c62828", fg="white",
                  command=self.on_stop_all).grid(row=0, column=1, padx=8)
        self.imu_label = ttk.Label(top, text="IMU -")
        self.imu_label.grid(row=0, column=2, padx=8)

        grid = ttk.Frame(self.root, padding=8)
        grid.grid(row=1, column=0, sticky="ew")
        heads = ["Motor", "Speed (RPM)", "Acc", "Relative (deg)", "", "Absolute (m)", "",
                 "", "", "Angle (deg)", "Position (m)"]
        for col, head in enumerate(heads):
            ttk.Label(grid, text=head, font=("TkDefaultFont", 9, "bold")).grid(row=0, column=col, padx=6)

        self.speed_vars, self.acc_vars, self.rel_vars, self.abs_vars = [], [], [], []
        self.angle_labels, self.pos_labels = [], []
        for k, addr in enumerate(self.servo_addrs):
            row = k + 1
            ttk.Label(grid, text=f"M{k + 1} (0x{addr:02X})").grid(row=row, column=0, padx=6, pady=4)
            speed, acc = tk.StringVar(value="300"), tk.StringVar(value="2")
            rel, absolute = tk.StringVar(value="90"), tk.StringVar(value="0.0")
            for col, var in ((1, speed), (2, acc), (3, rel), (5, absolute)):
                ttk.Entry(grid, textvariable=var, width=8).grid(row=row, column=col, padx=4)
            ttk.Button(grid, text="Move rel", command=lambda i=k: self.on_move_rel(i)).grid(row=row, column=4, padx=2)
            ttk.Button(grid, text="Move abs", command=lambda i=k: self.on_move_abs(i)).grid(row=row, column=6, padx=2)
            ttk.Button(grid, text="Home", width=6, command=lambda i=k: self.on_home(i)).grid(row=row, column=7, padx=2)
            ttk.Button(grid, text="Stop", width=6, command=lambda i=k: self.on_stop(i)).grid(row=row, column=8, padx=2)
            labels = [ttk.Label(grid, text="-", width=11) for _ in range(2)]
            labels[0].grid(row=row, column=9, padx=6)
            labels[1].grid(row=row, column=10, padx=6)
            self.speed_vars.append(speed)
            self.acc_vars.append(acc)
            self.rel_vars.append(rel)
            self.abs_vars.append(absolute)
            self.angle_labels.append(labels[0])
            self.pos_labels.append(labels[1])

        port = "mock motors" if MOCK_MODE else rs.rs_portname
        self.status = tk.StringVar(value=f"Connected to {port}")
        ttk.Label(self.root, textvariable=self.status, padding=8).grid(row=2, column=0, sticky="w")

        self.root.after(self.PERIOD_MS, self.tick)

    @staticmethod
    def _number(text):
        try:
            return float(text)
        except ValueError:
            return None

    def _speed_acc(self, k):
        speed, acc = self._number(self.speed_vars[k].get()), self._number(self.acc_vars[k].get())
        if speed is None or acc is None:
            self.status.set(f"M{k + 1}: speed and acc must be numbers")
        elif not 0 < speed <= self.MAX_RPM:
            self.status.set(f"M{k + 1}: speed must be above 0 and at most {self.MAX_RPM} RPM")
        elif not 0 <= acc <= MAX_ACC:
            self.status.set(f"M{k + 1}: acc must be 0 to {MAX_ACC}")
        else:
            return int(speed), int(acc)
        return None

    def _send(self, k, text, command, *args):
        try:
            command(k + 1, *args)
        except (*BUS_ERRORS, serial.SerialException) as exc:
            self.status.set(f"M{k + 1}: {text} failed: {exc}")
        else:
            self.status.set(f"M{k + 1}: {text}")

    def on_move_rel(self, k):
        degrees, limits = self._number(self.rel_vars[k].get()), self._speed_acc(k)
        if degrees is None:
            self.status.set(f"M{k + 1}: relative angle must be a number")
        elif abs(degrees / 360 * PITCH_M) > MAX_DIST_M:
            max_degrees = MAX_DIST_M / PITCH_M * 360
            self.status.set(f"M{k + 1}: relative angle must be at most {max_degrees:g} deg")
        elif limits:
            speed, acc = limits
            self.last_mode[k] = "rel"
            dist = degrees / 360 * PITCH_M
            self._send(k, f"move {degrees:+g} deg at {speed} RPM",
                       self.rs.servo_move_relative_axis, dist, speed, acc)

    def on_move_abs(self, k):
        dist, limits = self._number(self.abs_vars[k].get()), self._speed_acc(k)
        if dist is None:
            self.status.set(f"M{k + 1}: absolute position must be a number")
        elif abs(dist) > MAX_DIST_M:
            self.status.set(f"M{k + 1}: absolute position must be at most {MAX_DIST_M} m")
        elif limits:
            speed, acc = limits
            self.last_mode[k] = "abs"
            self._send(k, f"go to {dist:g} m at {speed} RPM",
                       self.rs.servo_move_abs_axis, dist, speed, acc)

    def on_home(self, k):
        self._send(k, "go home", self.rs.servo_go_home)

    def on_home_all(self):
        for k in range(len(self.servo_addrs)):
            self.on_home(k)

    def on_stop(self, k):
        acc = self._number(self.acc_vars[k].get())
        acc = int(acc) if acc is not None and 0 <= acc <= MAX_ACC else 2
        if self.last_mode[k] == "rel":
            stop = self.rs.servo_stop_relative_axis
        else:
            stop = self.rs.servo_stop_abs_axis
        self._send(k, "stop", stop, acc)

    def on_stop_all(self):
        for k in range(len(self.servo_addrs)):
            self.on_stop(k)
        self.status.set("Stop sent to all motors")

    def tick(self):
        try:
            angles = self.rs.servo_encoder_read()
        except serial.SerialException as exc:
            self.status.set(f"Serial error: {exc}")
            angles = [None] * len(self.servo_addrs)
        for k, angle in enumerate(angles):
            self.angle_labels[k].config(text="---" if angle is None else f"{angle:10.2f}")
            self.pos_labels[k].config(text="---" if angle is None else f"{angle / 360 * PITCH_M:10.5f}")
        try:
            rate, yaw = self.rs.yaw_imu_read()
            self.imu_label.config(text=f"IMU yaw {yaw:8.2f} deg  rate {rate:8.2f} deg/s")
        except (*BUS_ERRORS, serial.SerialException):
            self.imu_label.config(text="IMU ---")
        self.root.after(self.PERIOD_MS, self.tick)

    def run(self):
        self.root.mainloop()


if __name__ == "__main__":
    rs = connect()
    if UI_MODE:
        ServoTestUI(rs).run()
    else:
        while True:
            rate, yaw = rs.yaw_imu_read()
            angles = rs.servo_encoder_read()
            print(f"yaw {yaw:8.2f} deg | " + "  ".join(
                f"M{i + 1} {a:10.2f}" if a is not None else f"M{i + 1} {'---':>10}"
                for i, a in enumerate(angles)))
