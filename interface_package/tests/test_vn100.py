"""Tests for VNInterface in hil_interface/drivers/vn_interface.py (vn_init, vn_read, vn_close).

The VN-100 streams roll, pitch, yaw at 200 Hz (binary output 1, divisor 800 / 200)
and vn_read returns the newest sample without waiting.

Unit tests (the VectorNav Sensor is mocked, no hardware needed):
    python -m unittest tests/test_vn100.py -v

Automated hardware test on the real VN-100 (keep it still on the table). It sets
the sensor's output to the 200 Hz stream, but nothing is saved in the sensor:
    python tests/test_vn100.py --hardware

Watch the real VN-100 stream live (tilt it and see the angles move), Ctrl+C stops,
or give the seconds to run:
    python tests/test_vn100.py --stream
    python tests/test_vn100.py --stream 10
"""

import itertools
import math
import os
import subprocess
import sys
import time
import types
import unittest
from unittest import mock

HARDWARE_MODE = "--hardware" in sys.argv
STREAM_MODE = "--stream" in sys.argv


def _vectornav_installed():
    try:
        import vectornav  # noqa: F401
        return True
    except Exception:
        return False


REAL_LIBS = _vectornav_installed()  # decided before any fake is put in

# vn_interface only needs vectornav, fake it if it is not installed on this machine
if not (HARDWARE_MODE or STREAM_MODE) and not REAL_LIBS:
    _fake_vectornav = types.ModuleType("vectornav")
    _fake_vectornav.Sensor = mock.MagicMock()
    _fake_vectornav.Registers = mock.MagicMock()
    sys.modules["vectornav"] = _fake_vectornav

from hil_interface.drivers import vn_interface  # noqa: E402
from hil_interface.drivers.vn_interface import VNInterface  # noqa: E402


def rad(*deg):
    """The angles vn_read gives for a sample of these angles in deg"""
    return [math.radians(d) for d in deg]


def sample(roll, pitch, yaw, ours=True, rate=(0.0, 0.0, 0.0)):
    """One measurement from the sensor. ours=False is some other message.
    roll, pitch, yaw in deg and rate about body x, y, z in rad/s, as the sensor sends them."""
    data = mock.MagicMock(name="measurement")
    data.matchesMessage.return_value = ours
    data.attitude.ypr = types.SimpleNamespace(roll=roll, pitch=pitch, yaw=yaw)
    data.imu.angularRate = list(rate)
    return data


class VN100TestBase(unittest.TestCase):
    def setUp(self):
        # vn_interface.Sensor() returns the same mock sensor every time
        self.sensor = mock.MagicMock(name="sensor")
        sensor_class = mock.MagicMock(name="Sensor", return_value=self.sensor)
        patcher = mock.patch.object(vn_interface, "Sensor", sensor_class)
        patcher.start()
        self.addCleanup(patcher.stop)

        # the registers the code builds: keep them to look at what was written
        self.registers = mock.MagicMock(name="Registers")
        self.ador_registers = []
        self.output = mock.MagicMock(name="BinaryOutput1")

        def new_ador():
            register = types.SimpleNamespace(ador=None, serialPort=None)
            self.ador_registers.append(register)
            return register

        self.registers.System.AsyncOutputType.side_effect = new_ador
        self.registers.System.BinaryOutput1.return_value = self.output
        patcher = mock.patch.object(vn_interface, "Registers", self.registers)
        patcher.start()
        self.addCleanup(patcher.stop)

        self.vn = VNInterface()
        self.vn.vn_timeout = 0.05  # keep the timeout tests quick

    def stream(self, *samples):
        """The sensor hands out these samples one per call, then nothing new."""
        self.sensor.getMostRecentMeasurement.side_effect = itertools.chain(
            samples, itertools.repeat(None)
        )

    def start(self, *samples):
        """Stream these samples and init. vn_init takes the first one."""
        self.stream(*samples)
        self.vn.vn_init()


class TestInit(VN100TestBase):
    def test_not_connected_by_default(self):
        self.assertIsNone(self.vn.vn_sensor)

    def test_defaults(self):
        self.assertEqual(self.vn.vn_portname, "/dev/vn100")
        self.assertEqual(self.vn.vn_rate, 200)

    def test_port_and_rate_from_the_constructor(self):
        vn = VNInterface(portname="/dev/ttyUSB5", rate=100)
        self.assertEqual(vn.vn_portname, "/dev/ttyUSB5")
        self.assertEqual(vn.vn_rate, 100)
        self.assertIsNone(vn.vn_sensor)

    def test_init_connects_to_the_resolved_port(self):
        self.vn.vn_portname = "/dev/does/not/exist"
        with mock.patch.object(
            vn_interface.os.path, "realpath", return_value="/dev/ttyUSB2"
        ) as realpath:
            self.vn.vn_init()
        realpath.assert_called_once_with("/dev/does/not/exist")
        # the SDK rejects symlinks, so it must get the real /dev/ttyUSBn
        self.sensor.autoConnect.assert_called_once_with("/dev/ttyUSB2")
        self.assertIs(self.vn.vn_sensor, self.sensor)

    def test_streams_ypr_at_200_hz_on_both_serial_ports(self):
        self.vn.vn_init()
        self.assertEqual(self.output.rateDivisor, 4)  # 800 Hz / 4
        self.assertEqual(self.output.attitude.ypr, 1)
        self.assertEqual(self.output.imu.angularRate, 1)
        self.assertEqual(self.output.asyncMode.serial1, 1)
        self.assertEqual(self.output.asyncMode.serial2, 1)
        self.sensor.writeRegister.assert_any_call(self.output)

    def test_other_rate_changes_the_divisor(self):
        self.vn.vn_rate = 100
        self.vn.vn_init()
        self.assertEqual(self.output.rateDivisor, 8)

    def test_rate_that_does_not_divide_800_is_refused_before_connecting(self):
        self.vn.vn_rate = 300
        with self.assertRaises(ValueError):
            self.vn.vn_init()
        self.sensor.autoConnect.assert_not_called()
        self.assertIsNone(self.vn.vn_sensor)

    def test_zero_negative_or_float_rate_is_refused_before_connecting(self):
        for rate in (0, -200, 200.0):
            with self.subTest(rate=rate):
                self.vn.vn_rate = rate
                with self.assertRaises(ValueError):
                    self.vn.vn_init()
                self.sensor.autoConnect.assert_not_called()

    def test_init_again_closes_the_old_connection_first(self):
        self.start(sample(1, 2, 3))
        old_sensor = self.vn.vn_sensor
        self.stream(sample(4, 5, 6))
        self.vn.vn_init()
        old_sensor.disconnect.assert_called_once_with()
        self.assertEqual(self.vn.vn_read(), rad(4, 5, 6))

    def test_ascii_output_is_turned_off_on_both_serial_ports(self):
        self.vn.vn_init()
        off = self.registers.System.AsyncOutputType.Ador.OFF
        ports = self.registers.System.AsyncOutputType.SerialPort
        self.assertEqual(len(self.ador_registers), 2)
        for register in self.ador_registers:
            self.assertIs(register.ador, off)
            self.sensor.writeRegister.assert_any_call(register)
        self.assertEqual(
            [r.serialPort for r in self.ador_registers], [ports.Serial1, ports.Serial2]
        )

    def test_init_waits_for_the_first_sample(self):
        self.stream(None, None, sample(1, 2, 3))
        self.vn.vn_init()
        # the sample is already there, so the first vn_read has nothing to wait for
        self.assertEqual(self.vn.vn_read(), rad(1, 2, 3))

    def test_init_ignores_other_messages_while_waiting(self):
        self.stream(sample(9, 9, 9, ours=False), sample(1, 2, 3))
        self.vn.vn_init()
        self.assertEqual(self.vn.vn_read(), rad(1, 2, 3))

    def test_init_times_out_disconnects_and_leaves_vn_not_connected(self):
        self.stream()
        with self.assertRaises(TimeoutError):
            self.vn.vn_init()
        self.sensor.disconnect.assert_called_once_with()
        self.assertIsNone(self.vn.vn_sensor)

    def test_failed_connect_leaves_vn_not_connected(self):
        self.sensor.autoConnect.side_effect = RuntimeError("InvalidPortName")
        with self.assertRaises(RuntimeError):
            self.vn.vn_init()
        self.assertIsNone(self.vn.vn_sensor)
        with self.assertRaises(RuntimeError):
            self.vn.vn_read()

    def test_failed_configuration_disconnects_and_leaves_vn_not_connected(self):
        self.sensor.writeRegister.side_effect = RuntimeError("write failed")
        with self.assertRaises(RuntimeError):
            self.vn.vn_init()
        self.sensor.disconnect.assert_called_once_with()
        self.assertIsNone(self.vn.vn_sensor)


class TestRead(VN100TestBase):
    def test_before_init_raises(self):
        with self.assertRaises(RuntimeError) as ctx:
            self.vn.vn_read()
        self.assertIn("vn_init", str(ctx.exception))

    def test_angles_are_converted_to_rad(self):
        self.start(sample(roll=180, pitch=-90, yaw=45))
        roll, pitch, yaw = self.vn.vn_read()
        self.assertAlmostEqual(roll, math.pi)
        self.assertAlmostEqual(pitch, -math.pi / 2)
        self.assertAlmostEqual(yaw, math.pi / 4)

    def test_returns_roll_pitch_yaw_in_that_order(self):
        self.start(sample(roll=1.5, pitch=-2.5, yaw=37.7))
        self.assertEqual(self.vn.vn_read(), rad(1.5, -2.5, 37.7))

    def test_looks_at_the_sensor_once_and_does_not_block(self):
        self.start(sample(1, 2, 3))
        self.sensor.getMostRecentMeasurement.reset_mock()
        self.vn.vn_read()
        # one call, False: the latest sample or None, never wait for the next one
        self.sensor.getMostRecentMeasurement.assert_called_once_with(False)

    def test_returns_at_once_when_there_is_no_new_sample(self):
        self.start(sample(1, 2, 3))
        self.sensor.getMostRecentMeasurement.reset_mock()
        with mock.patch.object(vn_interface.time, "sleep") as sleep:
            self.vn.vn_read()
        sleep.assert_not_called()  # no waiting loop inside
        self.assertEqual(self.sensor.getMostRecentMeasurement.call_count, 1)

    def test_asks_whether_the_sample_is_our_output_message(self):
        data = sample(1, 2, 3)
        self.start(sample(0, 0, 0), data)
        self.vn.vn_read()
        data.matchesMessage.assert_called_once_with(self.output)

    def test_without_a_new_sample_the_last_value_is_returned(self):
        self.start(sample(1, 2, 3))
        self.assertEqual(self.vn.vn_read(), rad(1, 2, 3))
        self.assertEqual(self.vn.vn_read(), rad(1, 2, 3))
        self.assertEqual(self.vn.vn_read(), rad(1, 2, 3))

    def test_a_new_sample_replaces_the_old_one(self):
        self.start(sample(1, 2, 3), None, sample(4, 5, 6))
        self.assertEqual(self.vn.vn_read(), rad(1, 2, 3))
        self.assertEqual(self.vn.vn_read(), rad(4, 5, 6))
        self.assertEqual(self.vn.vn_read(), rad(4, 5, 6))

    def test_other_messages_are_ignored(self):
        self.start(sample(1, 2, 3), sample(9, 9, 9, ours=False))
        self.assertEqual(self.vn.vn_read(), rad(1, 2, 3))
        self.assertEqual(self.vn.vn_read(), rad(1, 2, 3))

    def test_result_is_a_copy(self):
        self.start(sample(1, 2, 3))
        angles = self.vn.vn_read()
        angles[0] = 99
        self.assertEqual(self.vn.vn_read(), rad(1, 2, 3))

    def test_old_value_is_not_returned_after_the_stream_stops(self):
        self.start(sample(1, 2, 3))
        self.assertEqual(self.vn.vn_read(), rad(1, 2, 3))
        time.sleep(self.vn.vn_timeout + 0.02)
        with self.assertRaises(TimeoutError):
            self.vn.vn_read()

    def test_stale_read_raises_at_once_without_waiting(self):
        self.start(sample(1, 2, 3))
        time.sleep(self.vn.vn_timeout + 0.02)
        started = time.time()
        with self.assertRaises(TimeoutError):
            self.vn.vn_read()
        self.assertLess(time.time() - started, self.vn.vn_timeout)

    def test_a_pause_in_the_caller_is_not_a_timeout_while_the_sensor_streams(self):
        self.start(sample(1, 2, 3), sample(4, 5, 6))
        time.sleep(self.vn.vn_timeout + 0.02)  # the caller did not read for a while
        # the sensor kept streaming, so a newer sample is waiting
        self.assertEqual(self.vn.vn_read(), rad(4, 5, 6))

    def test_sensor_error_is_not_swallowed(self):
        self.start(sample(1, 2, 3))
        self.sensor.getMostRecentMeasurement.side_effect = RuntimeError("serial error")
        with self.assertRaises(RuntimeError):
            self.vn.vn_read()


class TestReadRate(VN100TestBase):
    def test_before_init_raises(self):
        with self.assertRaises(RuntimeError):
            self.vn.vn_read_rate()

    def test_x_y_z_rate_in_rad_per_s(self):
        self.start(sample(0, 0, 0, rate=(0.1, -0.2, 0.3)))
        self.assertEqual(self.vn.vn_read_rate(), [0.1, -0.2, 0.3])

    def test_gives_the_newest_sample_like_vn_read(self):
        self.start(sample(1, 2, 3, rate=(0.1, 0.2, 0.3)), None, sample(4, 5, 6, rate=(0.4, 0.5, 0.6)))
        self.assertEqual(self.vn.vn_read_rate(), [0.1, 0.2, 0.3])
        self.assertEqual(self.vn.vn_read_rate(), [0.4, 0.5, 0.6])

    def test_matches_the_angles_when_no_newer_sample_came_in_between(self):
        self.start(sample(1, 2, 3), sample(4, 5, 6, rate=(0.4, 0.5, 0.6)))
        self.assertEqual(self.vn.vn_read(), rad(4, 5, 6))
        self.assertEqual(self.vn.vn_read_rate(), [0.4, 0.5, 0.6])

    def test_other_messages_are_ignored(self):
        self.start(sample(0, 0, 0, rate=(0.1, 0.1, 0.1)), sample(0, 0, 0, ours=False, rate=(9, 9, 9)))
        self.vn.vn_read_rate()
        self.assertEqual(self.vn.vn_read_rate(), [0.1, 0.1, 0.1])

    def test_result_is_a_copy(self):
        self.start(sample(0, 0, 0, rate=(0.1, 0.2, 0.3)))
        rates = self.vn.vn_read_rate()
        rates[0] = 99
        self.assertEqual(self.vn.vn_read_rate(), [0.1, 0.2, 0.3])

    def test_stale_read_raises(self):
        self.start(sample(0, 0, 0))
        time.sleep(self.vn.vn_timeout + 0.02)
        with self.assertRaises(TimeoutError):
            self.vn.vn_read_rate()


class TestClose(VN100TestBase):
    def test_close_disconnects_and_forgets_the_sensor(self):
        self.vn.vn_init()
        self.vn.vn_close()
        self.sensor.disconnect.assert_called_once_with()
        self.assertIsNone(self.vn.vn_sensor)

    def test_read_after_close_raises(self):
        self.vn.vn_init()
        self.vn.vn_close()
        with self.assertRaises(RuntimeError):
            self.vn.vn_read()

    def test_close_before_init_does_nothing(self):
        self.vn.vn_close()
        self.sensor.disconnect.assert_not_called()

    def test_close_twice_disconnects_once(self):
        self.vn.vn_init()
        self.vn.vn_close()
        self.vn.vn_close()
        self.sensor.disconnect.assert_called_once_with()

    def test_can_init_again_after_close(self):
        self.vn.vn_init()
        self.vn.vn_close()
        self.vn.vn_init()
        self.assertEqual(self.sensor.autoConnect.call_count, 2)
        self.assertIs(self.vn.vn_sensor, self.sensor)

    def test_value_from_before_close_is_not_returned_after_reinit(self):
        self.start(sample(1, 2, 3))
        self.vn.vn_close()
        self.start(sample(4, 5, 6))
        self.assertEqual(self.vn.vn_read(), rad(4, 5, 6))


class TestLibraryUsage(VN100TestBase):
    """The library can be imported and used the way a user's script uses it."""

    PUBLIC_FUNCTIONS = ("vn_init", "vn_read", "vn_read_rate", "vn_close")

    @unittest.skipUnless(REAL_LIBS, "needs the real vectornav package")
    def test_imports_in_a_fresh_interpreter(self):
        # no fakes from this file, just what a user's script would get
        code = (
            "from hil_interface.drivers.vn_interface import VNInterface; VNInterface()"
        )
        result = subprocess.run(
            [sys.executable, "-I", "-c", code], capture_output=True, text=True, timeout=60
        )
        self.assertEqual(result.returncode, 0, result.stderr)

    def test_public_functions_exist(self):
        for name in self.PUBLIC_FUNCTIONS:
            with self.subTest(function=name):
                self.assertTrue(callable(getattr(VNInterface, name, None)))

    def test_creating_the_object_does_not_touch_the_hardware(self):
        self.sensor_class = vn_interface.Sensor
        self.sensor_class.assert_not_called()
        self.assertIsNone(self.vn.vn_sensor)

    def test_usage_in_a_control_loop(self):
        # init, then a control loop of reads, then close
        self.stream(sample(1, 2, 3), None, sample(4, 5, 6), None, sample(7, 8, 9))
        self.vn.vn_init()
        seen = [self.vn.vn_read() for _ in range(5)]
        self.assertEqual(seen[0], rad(1, 2, 3))
        self.assertEqual(seen[-1], rad(7, 8, 9))
        for roll, pitch, yaw in seen:
            self.assertIsInstance(roll + pitch + yaw, (int, float))
        self.vn.vn_close()
        self.sensor.disconnect.assert_called_once_with()


@unittest.skipUnless(HARDWARE_MODE, "real hardware test, run with --hardware")
class TestHardwareVN100(unittest.TestCase):
    """Runs against the real VN-100. Keep it still on the table while this runs."""

    STILL_TIME = 1.0  # s, how long the VN-100 is watched for the stability test
    MAX_DRIFT = math.radians(2.0)  # rad, allowed change of any angle while still
    RATE_TIME = 3.0  # s, how long the stream rate is measured
    RATE_TOLERANCE = 5  # Hz around 200
    READS = 1000  # reads timed in the speed test
    MAX_SECONDS_PER_READ = 0.001  # s, vn_read must not wait for the sensor

    @classmethod
    def setUpClass(cls):
        cls.vn = VNInterface()
        cls.vn.vn_init()

    @classmethod
    def tearDownClass(cls):
        vn = getattr(cls, "vn", None)
        if vn is not None:
            vn.vn_close()

    def test_1_returns_three_floats(self):
        angles = self.vn.vn_read()
        self.assertEqual(len(angles), 3)
        for value in angles:
            self.assertIsInstance(value, float)

    def test_2_angles_are_in_range(self):
        roll, pitch, yaw = self.vn.vn_read()
        self.assertGreaterEqual(roll, -math.pi)
        self.assertLessEqual(roll, math.pi)
        self.assertGreaterEqual(pitch, -math.pi / 2)
        self.assertLessEqual(pitch, math.pi / 2)
        self.assertGreaterEqual(yaw, -math.pi)
        self.assertLessEqual(yaw, math.pi)

    def test_3_readings_are_stable_while_still(self):
        first = self.vn.vn_read()
        end = time.time() + self.STILL_TIME
        while time.time() < end:
            now = self.vn.vn_read()
            for name, a, b in zip(("roll", "pitch", "yaw"), first, now):
                # yaw wraps at +-pi, compare on the circle
                diff = abs((b - a + math.pi) % (2 * math.pi) - math.pi)
                self.assertLess(diff, self.MAX_DRIFT, f"{name} moved {diff:.4f} rad, keep the VN-100 still")
            time.sleep(0.02)

    def test_4_sensor_streams_at_200_hz(self):
        sensor = self.vn.vn_sensor
        sensor.getMostRecentMeasurement(False)  # drop anything old
        samples = 0
        end = time.time() + self.RATE_TIME
        while time.time() < end:
            data = sensor.getMostRecentMeasurement(False)
            if data is not None and data.matchesMessage(self.vn._vn_output):
                samples += 1
        rate = samples / self.RATE_TIME
        self.assertAlmostEqual(rate, 200, delta=self.RATE_TOLERANCE, msg=f"{rate:.1f} Hz")

    def test_5_read_does_not_wait_for_the_sensor(self):
        time.sleep(0.02)  # test 4 took the samples straight from the sensor, let a new one arrive
        start = time.time()
        for _ in range(self.READS):
            self.vn.vn_read()
        per_read = (time.time() - start) / self.READS
        self.assertLess(per_read, self.MAX_SECONDS_PER_READ, f"{per_read * 1000:.3f} ms per read")

    def test_6_reconnect_after_close(self):
        self.vn.vn_close()
        with self.assertRaises(RuntimeError):
            self.vn.vn_read()
        self.vn.vn_init()
        self.assertEqual(len(self.vn.vn_read()), 3)

    def test_7_error_when_the_stream_stops(self):
        self.vn.vn_timeout = 0.1
        self.vn.vn_read()
        self.vn.vn_sensor.disconnect()  # the stream stops, like a pulled cable
        time.sleep(self.vn.vn_timeout + 0.05)
        with self.assertRaises(TimeoutError):
            self.vn.vn_read()
        self.vn.vn_sensor = None  # already disconnected, nothing left to close


def stream(seconds=None, show_hz=20):
    """Live view of vn_read in a 200 Hz loop, like a control loop would call it.

    Shows the angles, how many reads per second the loop really did and the
    longest gap between two reads in the last second. The display is refreshed
    show_hz times a second, every read is still done at vn_rate.
    """
    vn = VNInterface()
    vn.vn_init()
    period = 1.0 / vn.vn_rate
    live = sys.stdout.isatty()
    print(f"VN-100 streaming at {vn.vn_rate} Hz, " + ("Ctrl+C to stop" if seconds is None else f"{seconds:g} s"))
    print(f"{'roll':>9} {'pitch':>9} {'yaw':>9}   (rad)")
    start = next_read = last_show = window_start = time.time()
    last_read = start
    reads = 0
    worst_gap = 0.0
    rate = 0.0
    worst_ms = 0.0
    try:
        while seconds is None or time.time() - start < seconds:
            roll, pitch, yaw = vn.vn_read()
            now = time.time()
            reads += 1
            worst_gap = max(worst_gap, now - last_read)
            last_read = now
            if now - window_start >= 1.0:
                rate, worst_ms = reads / (now - window_start), worst_gap * 1000
                reads, worst_gap, window_start = 0, 0.0, now
            if now - last_show >= (1.0 / show_hz if live else 0.25):
                last_show = now
                line = f"{roll:9.4f} {pitch:9.4f} {yaw:9.4f}   {rate:6.1f} reads/s  worst gap {worst_ms:5.1f} ms"
                print("\r" + line if live else line, end="" if live else "\n", flush=True)
            next_read += period
            time.sleep(max(0.0, next_read - time.time()))
    except KeyboardInterrupt:
        pass
    finally:
        vn.vn_close()
        print("\nstopped")


if __name__ == "__main__":
    if STREAM_MODE:
        arg = sys.argv[sys.argv.index("--stream") + 1 :][:1]
        stream(float(arg[0]) if arg and not arg[0].startswith("-") else None)
    elif HARDWARE_MODE:
        unittest.main(argv=[sys.argv[0], "TestHardwareVN100", "-v"])
    else:
        unittest.main(verbosity=2)
