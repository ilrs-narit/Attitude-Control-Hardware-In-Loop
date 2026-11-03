"""Unit tests and a manual test UI for VESCInterface in hil_interface/drivers/vesc.py.

Unit tests (VESC is mocked, no hardware or PyVESC git version needed):
    python -m unittest tests/test_vesc.py -v

Automated hardware test on the real VESCs (spins each wheel, max 0.3 A):
    python tests/test_vesc.py --hardware

Test UI on the real VESCs (needs the PyVESC git version and the 4 ports):
    python tests/test_vesc.py --ui

Test UI with simulated motors (no hardware):
    python tests/test_vesc.py --ui --mock

Watch the real feedback live (rpm, power, input voltage per wheel). Read only,
no current is sent. Ctrl+C stops, or give the seconds to run. --wheels picks
the VESCs to open, for when not all 4 are plugged in, --mock simulates them:
    python tests/test_vesc.py --stream
    python tests/test_vesc.py --stream 10
    python tests/test_vesc.py --stream --wheels 1,3
    python tests/test_vesc.py --stream --mock
"""

import random
import subprocess
import sys
import time
import types
import unittest
from unittest import mock

UI_MODE = "--ui" in sys.argv
MOCK_MODE = "--mock" in sys.argv
HARDWARE_MODE = "--hardware" in sys.argv
STREAM_MODE = "--stream" in sys.argv


class SimulatedVESC:
    """Fake motor for the UI --mock mode: rpm follows the commanded current."""

    def __init__(self, serial_port=None, **kwargs):
        self.serial_port = serial_port
        self._current = 0.0
        self._rpm = 0.0
        self._last = time.time()

    def set_current(self, current):
        self._current = current

    def get_measurements(self):
        now = time.time()
        dt, self._last = now - self._last, now
        self._rpm += (self._current * 500 - self._rpm) * min(1.0, dt * 2)
        v_in = 24.0 + random.uniform(-0.05, 0.05)
        return types.SimpleNamespace(
            rpm=self._rpm,
            v_in=v_in,
            avg_input_current=abs(self._current),
            avg_motor_current=self._current,
        )

    def __exit__(self, *args):
        pass


def _real_pyvesc_available():
    try:
        from pyvesc import VESC  # noqa: F401
        return True
    except Exception:
        return False


USING_FAKES = MOCK_MODE or (
    not UI_MODE and not HARDWARE_MODE and not STREAM_MODE and not _real_pyvesc_available()
)

if USING_FAKES:
    # Replace pyvesc/serial before importing the module under test. The PyPI
    # pyvesc 1.0.5 has no VESC class and the real import fails.
    _fake_pyvesc = types.ModuleType("pyvesc")
    _fake_pyvesc.VESC = SimulatedVESC
    sys.modules["pyvesc"] = _fake_pyvesc
    sys.modules.setdefault("serial", types.ModuleType("serial"))

from hil_interface.drivers import vesc as vesc_interface  # noqa: E402
from hil_interface.drivers.vesc import VESCInterface  # noqa: E402

RealVESC = vesc_interface.VESC  # vesc_interface.VESC gets patched by the tests


POLE_PAIRS = 7  # VESCInterface.pole_pairs


def make_measurements(rpm, v_in, current_in=0.0, current_motor=0.0):
    """VESC measurements of a motor turning at rpm: the VESC reports electrical
    rpm, rpm * pole pairs, like the real one"""
    return types.SimpleNamespace(rpm=rpm * POLE_PAIRS, v_in=v_in, avg_input_current=current_in,
                                 avg_motor_current=current_motor)


class VESCInterfaceTestBase(unittest.TestCase):
    def setUp(self):
        original_vesc = vesc_interface.VESC
        self.addCleanup(setattr, vesc_interface, "VESC", original_vesc)
        # every VESC(...) call returns a fresh mock motor
        vesc_interface.VESC = mock.MagicMock(
            side_effect=lambda **kwargs: mock.MagicMock(name=kwargs["serial_port"])
        )
        self.hil = VESCInterface()

    def init_motors(self):
        self.hil.RW_motor_init()
        return [
            self.hil.RW_motor_one,
            self.hil.RW_motor_two,
            self.hil.RW_motor_three,
            self.hil.RW_motor_four,
        ]


class TestInit(VESCInterfaceTestBase):
    def test_ports(self):
        self.assertEqual(self.hil.vesc_one_port, "/dev/vesc_motor1")
        self.assertEqual(self.hil.vesc_two_port, "/dev/vesc_motor2")
        self.assertEqual(self.hil.vesc_three_port, "/dev/vesc_motor3")
        self.assertEqual(self.hil.vesc_four_port, "/dev/vesc_motor4")

    def test_motor_init_opens_each_port_once(self):
        motors = self.init_motors()
        ports = [c.kwargs["serial_port"] for c in vesc_interface.VESC.call_args_list]
        self.assertEqual(
            ports,
            [
                "/dev/vesc_motor1",
                "/dev/vesc_motor2",
                "/dev/vesc_motor3",
                "/dev/vesc_motor4",
            ],
        )
        self.assertEqual(len({id(m) for m in motors}), 4)


# Real reply of a VESC on firmware 6.06 to a GetVersion request (48 bytes)
VERSION_REPLY = bytes.fromhex(
    "022b00060636300044004100175135333835373700000000000000006e6f5f68775f6c696d69747300000000002ab903"
)


class FakeSerial:
    """Serial port that hands the reply out in small chunks, like USB does."""

    port = "/dev/fake"
    is_open = True
    timeout = 0.05

    def __init__(self, reply, chunk=5):
        self.reply, self.chunk, self.sent = reply, chunk, []
        self._pending = b""

    def reset_input_buffer(self):
        self._pending = b""

    def write(self, data):
        self.sent.append(data)
        self._pending = self.reply

    @property
    def in_waiting(self):
        return min(self.chunk, len(self._pending))

    def read(self, n=1):
        data, self._pending = self._pending[: min(n, self.chunk)], self._pending[min(n, self.chunk):]
        if not data:
            time.sleep(0.01)
        return data

    def close(self):
        self.is_open = False


@unittest.skipIf(USING_FAKES, "needs the real pyvesc (GitHub version)")
class TestReliableRead(unittest.TestCase):
    def make_vesc(self, reply):
        vesc = object.__new__(RealVESC)  # skip __init__, no serial port needed
        vesc._io_lock = __import__("threading").Lock()
        vesc.serial_port = FakeSerial(reply)
        vesc.REPLY_TIMEOUT = 0.2
        return vesc

    def request(self):
        from pyvesc.protocol.interface import encode_request
        from pyvesc.VESC.messages import GetVersion

        return encode_request(GetVersion())

    def test_reply_arriving_in_chunks_is_fully_decoded(self):
        # pyvesc's own write() returns None here (half a packet)
        vesc = self.make_vesc(VERSION_REPLY)
        response = vesc.write(self.request(), num_read_bytes=3)
        self.assertIsNotNone(response)
        self.assertEqual(response.fw_version_major, 6)

    def test_firmware_version_works(self):
        vesc = self.make_vesc(VERSION_REPLY)
        self.assertTrue(vesc.get_firmware_version().startswith("6."))

    def test_no_reply_raises_clear_error(self):
        vesc = self.make_vesc(b"")
        self.assertIsNone(vesc.write(self.request(), num_read_bytes=3))
        with self.assertRaises(TimeoutError):
            vesc.get_firmware_version()

    def test_owner_deadline_bounds_a_missing_reply_and_restores_port_timeout(self):
        vesc = self.make_vesc(b"")
        vesc.read_deadline = time.monotonic() + 0.025
        previous = vesc.serial_port.timeout
        started = time.monotonic()
        self.assertIsNone(vesc.write(self.request(), num_read_bytes=3))
        self.assertLess(time.monotonic() - started, 0.1)
        self.assertEqual(vesc.serial_port.timeout, previous)

    def test_write_without_read_only_sends(self):
        vesc = self.make_vesc(VERSION_REPLY)
        self.assertIsNone(vesc.write(b"abc"))
        self.assertEqual(vesc.serial_port.sent, [b"abc"])


class TestInitFailure(VESCInterfaceTestBase):
    def test_already_opened_motors_are_closed_if_a_later_one_fails(self):
        opened = []

        def fake_vesc(serial_port):
            if serial_port == "/dev/vesc_motor3":
                raise TimeoutError("no reply")
            motor = mock.MagicMock(name=serial_port)
            opened.append(motor)
            return motor

        vesc_interface.VESC = mock.MagicMock(side_effect=fake_vesc)
        with self.assertRaises(TimeoutError):
            self.hil.RW_motor_init()
        self.assertEqual(len(opened), 2)
        for motor in opened:
            motor.__exit__.assert_called_once_with(None, None, None)


class TestCurrentControl(VESCInterfaceTestBase):
    def test_each_motor_gets_its_own_current(self):
        motors = self.init_motors()
        self.hil.current_control(1.0, 2.0, 3.0, 4.0)
        for motor, expected in zip(motors, [1.0, 2.0, 3.0, 4.0]):
            motor.set_current.assert_called_once_with(expected)

    def test_before_init_raises(self):
        with self.assertRaises(AttributeError):
            self.hil.current_control(0, 0, 0, 0)


class TestTorqueControl(VESCInterfaceTestBase):
    def test_runs_and_reaches_every_motor(self):
        # Fails with NameError if current_control is called without self.
        motors = self.init_motors()
        self.hil.torque_control(0.1, 0.2, 0.3, 0.4)
        for motor in motors:
            motor.set_current.assert_called_once()

    def test_zero_torque_gives_zero_current(self):
        motors = self.init_motors()
        self.hil.torque_control(0, 0, 0, 0)
        for motor in motors:
            motor.set_current.assert_called_once_with(0)

    def test_torque_to_current_uses_torque_constant(self):
        # Km = 0.00925 is the torque constant (Nm/A), so current = torque / Km
        motors = self.init_motors()
        torque = 0.0925
        self.hil.torque_control(torque, torque, torque, torque)
        expected = torque / self.hil.Km
        for motor in motors:
            self.assertAlmostEqual(motor.set_current.call_args.args[0], expected)


class TestDisabledMotors(VESCInterfaceTestBase):
    def test_only_enabled_motors_are_opened(self):
        self.hil.RW_motor_init([False, True, False, True])
        ports = [c.kwargs["serial_port"] for c in vesc_interface.VESC.call_args_list]
        self.assertEqual(ports, ["/dev/vesc_motor2", "/dev/vesc_motor4"])
        self.assertIsNone(self.hil.RW_motor_one)
        self.assertIsNone(self.hil.RW_motor_three)

    def test_control_feedback_and_close_skip_disabled(self):
        self.hil.RW_motor_init([False, True, False, False])
        two = self.hil.RW_motor_two
        two.get_measurements.return_value = make_measurements(5, 6, 7, 2)
        self.hil.current_control(1, 2, 3, 4)
        two.set_current.assert_called_once_with(2)
        self.assertEqual(
            self.hil.feedback(),
            [None, {"rpm": 5, "watt": 42, "v_in": 6, "I_in": 7, "torque": 2 * self.hil.Km}, None, None],
        )
        self.hil.motor_close()
        two.__exit__.assert_called_once_with(None, None, None)


class TestFeedback(VESCInterfaceTestBase):
    def test_pole_pairs(self):
        self.assertEqual(self.hil.pole_pairs, POLE_PAIRS)

    def test_rpm_is_the_electrical_rpm_divided_by_the_pole_pairs(self):
        motors = self.init_motors()
        for motor in motors:
            motor.get_measurements.return_value = types.SimpleNamespace(
                rpm=7000, v_in=24.0, avg_input_current=0.0, avg_motor_current=0.0
            )  # electrical rpm straight from the VESC
        self.assertEqual([f["rpm"] for f in self.hil.feedback()], [1000.0] * 4)

    def test_returns_rpm_watt_v_in_current_torque_per_motor(self):
        motors = self.init_motors()
        for i, motor in enumerate(motors):
            motor.get_measurements.return_value = make_measurements(
                1000 * (i + 1), 24.0 + i, 0.5 * (i + 1), -2.0 * (i + 1)
            )
        feedback = self.hil.feedback()
        self.assertEqual(len(feedback), 4)
        for i, entry in enumerate(feedback):
            self.assertEqual(
                entry,
                {
                    "rpm": 1000 * (i + 1),
                    "watt": (24.0 + i) * 0.5 * (i + 1),
                    "v_in": 24.0 + i,
                    "I_in": 0.5 * (i + 1),
                    "torque": self.hil.Km * -2.0 * (i + 1),  # signed, from the motor current
                },
            )

    def test_unresponsive_motor_gives_none(self):
        motors = self.init_motors()
        for motor in motors:
            motor.get_measurements.return_value = make_measurements(1, 2, 3)
        motors[2].get_measurements.return_value = None
        feedback = self.hil.feedback()
        self.assertIsNone(feedback[2])
        self.assertIsNotNone(feedback[0])
        self.assertIsNotNone(feedback[3])


class TestClose(VESCInterfaceTestBase):
    def test_zero_current_then_close_for_all(self):
        motors = self.init_motors()
        self.hil.motor_close()
        for motor in motors:
            motor.set_current.assert_called_once_with(0)
            motor.__exit__.assert_called_once_with(None, None, None)

    def test_a_failing_motor_does_not_stop_the_others_from_closing(self):
        motors = self.init_motors()
        motors[1].set_current.side_effect = OSError("port gone")
        with self.assertRaises(OSError):
            self.hil.motor_close()
        for motor in motors:
            motor.set_current.assert_called_once_with(0)
            motor.__exit__.assert_called_once_with(None, None, None)

    def test_close_twice_and_commands_after_close_do_not_touch_the_motors(self):
        motors = self.init_motors()
        self.hil.motor_close()
        self.hil.motor_close()
        self.hil.current_control(1, 1, 1, 1)
        self.assertEqual(self.hil.feedback(), [None] * 4)
        for motor in motors:
            motor.set_current.assert_called_once_with(0)
            motor.__exit__.assert_called_once_with(None, None, None)


class TestLibraryUsage(VESCInterfaceTestBase):
    """The library can be imported and used the way a user's script uses it."""

    PUBLIC_FUNCTIONS = (
        "RW_motor_init",
        "motor_close",
        "current_control",
        "torque_control",
        "feedback",
    )

    @unittest.skipIf(USING_FAKES, "needs the real serial and pyvesc packages")
    def test_imports_in_a_fresh_interpreter(self):
        # no fakes from this file, just what a user's script would get
        code = (
            "from hil_interface.drivers.vesc import VESCInterface; VESCInterface()"
        )
        result = subprocess.run(
            [sys.executable, "-I", "-c", code], capture_output=True, text=True, timeout=60
        )
        self.assertEqual(result.returncode, 0, result.stderr)

    def test_public_functions_exist(self):
        for name in self.PUBLIC_FUNCTIONS:
            with self.subTest(function=name):
                self.assertTrue(callable(getattr(VESCInterface, name, None)))

    def test_creating_the_object_does_not_touch_the_hardware(self):
        vesc_interface.VESC.assert_not_called()

    def test_usage_like_the_example_script(self):
        # init, then a few loops of feedback + command, then close
        self.hil.RW_motor_init()
        motors = [
            self.hil.RW_motor_one,
            self.hil.RW_motor_two,
            self.hil.RW_motor_three,
            self.hil.RW_motor_four,
        ]
        for i, motor in enumerate(motors):
            motor.get_measurements.return_value = make_measurements(100 * i, 24.0, 0.5)
        for _ in range(3):
            feedback = self.hil.feedback()
            self.assertEqual([f["rpm"] for f in feedback], [0, 100, 200, 300])
            self.assertEqual([f["watt"] for f in feedback], [12.0] * 4)
            self.hil.current_control(0.1, 0, 0, 0)
            self.hil.torque_control(0, 0, 0, self.hil.Km)
        motors[0].set_current.assert_any_call(0.1)
        motors[3].set_current.assert_any_call(1.0)  # torque Km -> 1 A
        self.hil.motor_close()
        for motor in motors:
            motor.set_current.assert_called_with(0)  # the last command is always 0 A
            motor.__exit__.assert_called_once_with(None, None, None)


@unittest.skipUnless(HARDWARE_MODE, "real hardware test, run with --hardware")
class TestHardware(unittest.TestCase):
    """Runs against the four real VESCs. Wheels WILL spin, at most MAX_CURRENT.

    Every command goes through a guard that refuses anything above
    MAX_CURRENT, including the current computed by torque_control.
    The sign check assumes positive current gives positive rpm; if a motor's
    direction is inverted in VESC Tool that motor's check will fail.
    """

    MAX_CURRENT = 0.3  # A, hard limit for every command
    TEST_CURRENT = 0.3  # A, used for the spin tests
    SPIN_TIME = 1.5  # s
    STEP = 0.1  # s, command resend and sample period
    MIN_RPM_CHANGE = 1.5  # rpm the wheel must gain in the commanded direction (about 10 electrical rpm)
    MAX_IDLE_RPM = 7  # rpm a wheel at rest may show (about 50 electrical rpm)

    @classmethod
    def setUpClass(cls):
        if not sys.stdin.isatty():
            raise unittest.SkipTest("hardware test needs an interactive terminal")
        answer = input(
            f"\nThis spins the reaction wheels at up to {cls.MAX_CURRENT} A, one at a "
            "time. Make sure they are free to turn.\nType 'yes' to continue: "
        )
        if answer.strip().lower() != "yes":
            raise unittest.SkipTest("not confirmed by the user")

        cls.hil = VESCInterface()
        cls._send_raw = cls.hil.current_control

        def guarded_current_control(*list_current):
            for current in list_current:
                if abs(current) > cls.MAX_CURRENT + 1e-9:
                    raise AssertionError(
                        f"refusing {current} A, limit is {cls.MAX_CURRENT} A"
                    )
            cls._send_raw(*list_current)

        # torque_control calls self.current_control, so it is guarded too
        cls.hil.current_control = guarded_current_control
        cls.hil.RW_motor_init()

    @classmethod
    def tearDownClass(cls):
        hil = getattr(cls, "hil", None)
        if hil is not None and hasattr(hil, "RW_motor_four"):
            try:
                cls._send_raw(0, 0, 0, 0)
            finally:
                hil.motor_close()

    def tearDown(self):
        self._send_raw(0, 0, 0, 0)

    def _rpm(self, i):
        return self.hil.feedback()[i]["rpm"]

    def _run(self, command, seconds):
        """Resend `command` every STEP for `seconds`, return the last feedback."""
        feedback = None
        end = time.time() + seconds
        while time.time() < end:
            self.hil.current_control(*command)
            feedback = self.hil.feedback()
            time.sleep(self.STEP)
        return feedback

    def test_1_all_motors_respond(self):
        feedback = self.hil.feedback()
        self.assertEqual(len(feedback), 4)
        for i, entry in enumerate(feedback):
            self.assertIsNotNone(entry, f"motor {i + 1} did not respond")
            self.assertEqual(set(entry), {"rpm", "watt", "v_in"})

    def test_2_idle_readings_are_plausible(self):
        for i, entry in enumerate(self.hil.feedback()):
            self.assertIsNotNone(entry, f"motor {i + 1} did not respond")
            self.assertGreater(entry["v_in"], 5, f"motor {i + 1} v_in too low")
            self.assertLess(entry["v_in"], 100, f"motor {i + 1} v_in too high")
            self.assertLess(abs(entry["rpm"]), self.MAX_IDLE_RPM, f"motor {i + 1} not at rest")

    def test_3_current_command_spins_each_motor(self):
        for i in range(4):
            for sign in (+1, -1):
                with self.subTest(motor=i + 1, sign=sign):
                    command = [0, 0, 0, 0]
                    command[i] = sign * self.TEST_CURRENT
                    before = self._rpm(i)
                    after = self._run(command, self.SPIN_TIME)[i]
                    self._send_raw(0, 0, 0, 0)

                    change = sign * (after["rpm"] - before)
                    self.assertGreater(
                        change,
                        self.MIN_RPM_CHANGE,
                        f"motor {i + 1} rpm {before:.0f} -> {after['rpm']:.0f}",
                    )
                    # let the wheel coast down before the next step
                    self._run([0, 0, 0, 0], 1.0)

    def test_4_zero_current_stops_accelerating(self):
        command = [self.TEST_CURRENT, 0, 0, 0]
        peak = self._run(command, self.SPIN_TIME)[0]["rpm"]
        self._send_raw(0, 0, 0, 0)
        later = self._run([0, 0, 0, 0], 1.0)[0]["rpm"]
        self.assertLessEqual(abs(later), abs(peak) + self.MIN_RPM_CHANGE)

    def test_5_torque_command_spins_motor(self):
        # torque for TEST_CURRENT amps, via torque_control (divides by Km)
        torque = self.TEST_CURRENT * self.hil.Km
        before = self._rpm(0)
        end = time.time() + self.SPIN_TIME
        while time.time() < end:
            self.hil.torque_control(torque, 0, 0, 0)
            time.sleep(self.STEP)
        after = self._rpm(0)
        self._send_raw(0, 0, 0, 0)
        self.assertGreater(after - before, self.MIN_RPM_CHANGE)

    def test_6_guard_blocks_over_limit(self):
        with self.assertRaises(AssertionError):
            self.hil.current_control(self.MAX_CURRENT + 0.1, 0, 0, 0)
        with self.assertRaises(AssertionError):
            self.hil.torque_control(1.0, 0, 0, 0)


class HILTestUI:
    """Tkinter panel to test each reaction wheel on its own.

    Tick "Use" for the wheels that are plugged in and press Connect. For each
    wheel type the current (A) and the time (s) and press Run: that wheel gets
    the current for that time, then goes back to 0 A. Wheels run independently.
    """

    PERIOD_MS = 50  # command + feedback rate (20 Hz)
    MAX_SECONDS = 60.0  # longest run accepted
    MOTOR_NAMES = ["Motor 1", "Motor 2", "Motor 3", "Motor 4"]

    def __init__(self):
        import tkinter as tk
        from tkinter import ttk

        self.tk = tk
        self.hil = VESCInterface()
        self.connected = False
        self.runs = [None] * 4  # (current, end_time) while a wheel is running
        self._last_active = False

        self.root = tk.Tk()
        self.root.title("HIL reaction wheel test")
        self.root.protocol("WM_DELETE_WINDOW", self.on_close)

        top = ttk.Frame(self.root, padding=8)
        top.grid(row=0, column=0, sticky="ew")
        ttk.Label(top, text="Max current allowed (A):").grid(row=0, column=0)
        self.limit = tk.StringVar(value="2.0")
        ttk.Entry(top, textvariable=self.limit, width=6).grid(row=0, column=1, padx=4)
        ttk.Label(top, text=f"Max time {self.MAX_SECONDS:.0f} s. "
                  "Any run above these limits is refused.").grid(row=0, column=2, padx=8)

        buttons = ttk.Frame(self.root, padding=(8, 0))
        buttons.grid(row=1, column=0, sticky="ew")
        self.connect_btn = ttk.Button(buttons, text="Connect selected", command=self.on_connect)
        self.connect_btn.grid(row=0, column=0, padx=2)
        self.disconnect_btn = ttk.Button(buttons, text="Disconnect",
                                         command=self.on_disconnect, state="disabled")
        self.disconnect_btn.grid(row=0, column=1, padx=2)
        tk.Button(buttons, text="STOP ALL", bg="#c62828", fg="white",
                  command=self.on_stop_all).grid(row=0, column=2, padx=8)

        grid = ttk.Frame(self.root, padding=8)
        grid.grid(row=2, column=0, sticky="ew")
        heads = ["Use", "Motor", "Current (A)", "Time (s)", "", "", "State", "rpm", "Power (W)", "V in"]
        for col, head in enumerate(heads):
            ttk.Label(grid, text=head, font=("TkDefaultFont", 9, "bold")).grid(row=0, column=col, padx=6)

        self.use, self.use_checks = [], []
        self.current_vars, self.time_vars, self.entries = [], [], []
        self.run_btns, self.stop_btns, self.state_labels, self.fb_labels = [], [], [], []
        for i, name in enumerate(self.MOTOR_NAMES):
            row = i + 1
            use = tk.BooleanVar(value=True)
            check = ttk.Checkbutton(grid, variable=use)
            check.grid(row=row, column=0, padx=6)
            ttk.Label(grid, text=name).grid(row=row, column=1, padx=6, pady=4)
            cur, sec = tk.StringVar(value="0.5"), tk.StringVar(value="2.0")
            cur_entry = ttk.Entry(grid, textvariable=cur, width=8, state="disabled")
            cur_entry.grid(row=row, column=2, padx=4)
            sec_entry = ttk.Entry(grid, textvariable=sec, width=8, state="disabled")
            sec_entry.grid(row=row, column=3, padx=4)
            run_btn = ttk.Button(grid, text="Run", width=6, state="disabled",
                                 command=lambda k=i: self.on_run(k))
            run_btn.grid(row=row, column=4, padx=2)
            stop_btn = ttk.Button(grid, text="Stop", width=6, state="disabled",
                                  command=lambda k=i: self.on_stop(k))
            stop_btn.grid(row=row, column=5, padx=2)
            state = ttk.Label(grid, text="-", width=14)
            state.grid(row=row, column=6, padx=6)
            labels = [ttk.Label(grid, text="-", width=9) for _ in range(3)]
            for j, label in enumerate(labels):
                label.grid(row=row, column=7 + j, padx=6)
            self.use.append(use)
            self.use_checks.append(check)
            self.current_vars.append(cur)
            self.time_vars.append(sec)
            self.entries.append((cur_entry, sec_entry))
            self.run_btns.append(run_btn)
            self.stop_btns.append(stop_btn)
            self.state_labels.append(state)
            self.fb_labels.append(labels)

        self.status = tk.StringVar(value="Not connected")
        ttk.Label(self.root, textvariable=self.status, padding=8).grid(row=3, column=0, sticky="w")

    @staticmethod
    def _number(text):
        try:
            return float(text)
        except ValueError:
            return None

    def _set_row_enabled(self, k, enabled):
        state = "normal" if enabled else "disabled"
        for entry in self.entries[k]:
            entry.config(state=state)
        self.run_btns[k].config(state=state)
        self.stop_btns[k].config(state=state)

    def on_connect(self):
        enabled = [var.get() for var in self.use]
        if not any(enabled):
            self.status.set("Tick at least one motor")
            return
        try:
            self.hil.RW_motor_init(enabled)
        except Exception as exc:  # serial errors, missing port, wrong pyvesc
            self.status.set(f"Connect failed: {exc}")
            return
        self.connected = True
        self.runs = [None] * 4
        self.connect_btn.config(state="disabled")
        self.disconnect_btn.config(state="normal")
        for k, use in enumerate(enabled):
            self.use_checks[k].config(state="disabled")
            self._set_row_enabled(k, use)
            self.state_labels[k].config(text="idle" if use else "-")
        used = ", ".join(str(k + 1) for k, use in enumerate(enabled) if use)
        self.status.set(f"Connected motor(s) {used}. Nothing is running.")
        self.root.after(self.PERIOD_MS, self.tick)

    def on_disconnect(self):
        if not self.connected:
            return
        self.connected = False
        self.runs = [None] * 4
        self._last_active = False
        try:
            self.hil.motor_close()
        except Exception as exc:
            self.status.set(f"Close error: {exc}")
        else:
            self.status.set("Disconnected")
        self.connect_btn.config(state="normal")
        self.disconnect_btn.config(state="disabled")
        for k in range(4):
            self.use_checks[k].config(state="normal")
            self._set_row_enabled(k, False)
            self.state_labels[k].config(text="-")
            for label in self.fb_labels[k]:
                label.config(text="-")

    def on_run(self, k):
        current = self._number(self.current_vars[k].get())
        seconds = self._number(self.time_vars[k].get())
        limit = self._number(self.limit.get())
        name = self.MOTOR_NAMES[k]
        if current is None or seconds is None or limit is None:
            self.status.set(f"{name}: current, time and the limit must be numbers")
        elif abs(current) > abs(limit):
            self.status.set(f"{name}: {current} A is above the {abs(limit)} A limit, not run")
        elif not 0 < seconds <= self.MAX_SECONDS:
            self.status.set(f"{name}: time must be above 0 and at most {self.MAX_SECONDS:.0f} s")
        else:
            self.runs[k] = (current, time.time() + seconds)
            self.status.set(f"{name}: {current} A for {seconds} s")

    def on_stop(self, k):
        self.runs[k] = None
        self.state_labels[k].config(text="stopped")

    def on_stop_all(self):
        for k in range(4):
            if self.runs[k] is not None:
                self.state_labels[k].config(text="stopped")
            self.runs[k] = None
        if self.connected:
            self.hil.current_control(0, 0, 0, 0)
            self._last_active = False
            self.status.set("Stopped all, 0 A sent")

    def tick(self):
        if not self.connected:
            return
        try:
            now = time.time()
            command = [0.0] * 4
            for k, run in enumerate(self.runs):
                if run is None:
                    continue
                current, end = run
                if now >= end:
                    self.runs[k] = None
                    self.state_labels[k].config(text="done")
                else:
                    command[k] = current
                    self.state_labels[k].config(text=f"{current:g} A, {end - now:.1f} s left")
            active = any(run is not None for run in self.runs)
            if active or self._last_active:  # one more 0 A after the last run ends
                self.hil.current_control(*command)
            self._last_active = active
            for labels, fb in zip(self.fb_labels, self.hil.feedback()):
                if fb is None:
                    texts = ["-"] * 3
                else:
                    texts = [f"{fb['rpm']:.0f}", f"{fb['watt']:.2f}", f"{fb['v_in']:.1f}"]
                for label, text in zip(labels, texts):
                    label.config(text=text)
        except Exception as exc:
            self.runs = [None] * 4
            try:
                self.hil.current_control(0, 0, 0, 0)
            except Exception:
                pass
            self.status.set(f"Error, all stopped: {exc}")
        self.root.after(self.PERIOD_MS, self.tick)

    def on_close(self):
        self.on_disconnect()
        self.root.destroy()

    def run(self):
        self.root.mainloop()


def stream(seconds=None, rate=50, enabled=(True, True, True, True), show_hz=20):
    """Live view of VESCInterface.feedback, one read of all opened wheels per
    loop at `rate` Hz. Read only: no current is sent (on exit motor_close sets
    0 A as always).

    Shows rpm (motor rpm, not electrical), power (W) and input voltage (V) per
    wheel, --- for a wheel that is not opened or did not answer, and per second
    how many reads the loop did and the slowest read. The display is refreshed
    show_hz times a second, every read is still done at rate.
    """
    hil = VESCInterface()
    hil.RW_motor_init(enabled)
    period = 1.0 / rate
    live = sys.stdout.isatty()
    opened = [str(i + 1) for i, use in enumerate(enabled) if use]
    print(f"VESC feedback of wheel {', '.join(opened)} at {rate} Hz, read only, "
          + ("Ctrl+C to stop" if seconds is None else f"{seconds:g} s"))
    print("".join(f"{'wheel ' + str(i):>21}" for i in (1, 2, 3, 4)))
    print("".join(f"{'rpm':>8}{'W':>7}{'V':>6}" for _ in range(4)))
    start = next_read = last_show = window_start = time.time()
    reads = 0
    slowest = 0.0
    reads_shown = slowest_shown = 0.0
    try:
        while seconds is None or time.time() - start < seconds:
            read_start = time.perf_counter()
            feedback = hil.feedback()
            slowest = max(slowest, time.perf_counter() - read_start)
            reads += 1
            now = time.time()
            if now - window_start >= 1.0:
                reads_shown, slowest_shown = reads / (now - window_start), slowest * 1000
                reads, slowest, window_start = 0, 0.0, now
            if now - last_show >= (1.0 / show_hz if live else 0.25):
                last_show = now
                cells = []
                for entry in feedback:
                    if entry is None:
                        cells.append(f"{'---':>8}{'---':>7}{'---':>6}")
                    else:
                        cells.append(f"{entry['rpm']:8.1f}{entry['watt']:7.2f}{entry['v_in']:6.2f}")
                line = "".join(cells) + f"   {reads_shown:5.1f} reads/s  slowest {slowest_shown:5.1f} ms"
                print("\r" + line if live else line, end="" if live else "\n", flush=True)
            next_read += period
            time.sleep(max(0.0, next_read - time.time()))
    except KeyboardInterrupt:
        pass
    finally:
        hil.motor_close()
        print("\nstopped")


def _stream_args():
    """(seconds, enabled) from the command line: --stream [s] [--wheels 1,3]"""
    arg = sys.argv[sys.argv.index("--stream") + 1 :][:1]
    seconds = float(arg[0]) if arg and not arg[0].startswith("-") else None
    enabled = (True, True, True, True)
    if "--wheels" in sys.argv:
        wheels = {int(w) for w in sys.argv[sys.argv.index("--wheels") + 1].split(",")}
        enabled = tuple(i in wheels for i in (1, 2, 3, 4))
    return seconds, enabled


if __name__ == "__main__":
    if STREAM_MODE:
        seconds, enabled = _stream_args()
        stream(seconds, enabled=enabled)
    elif UI_MODE:
        HILTestUI().run()
    elif HARDWARE_MODE:
        unittest.main(argv=[sys.argv[0], "TestHardware", "-v"])
    else:
        unittest.main(verbosity=2)
