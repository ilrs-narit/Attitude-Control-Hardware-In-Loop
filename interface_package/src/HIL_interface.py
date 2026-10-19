import threading
import time

import serial
from pyvesc import VESC as _PyVESC
from vectornav import Registers, Sensor


class VESC(_PyVESC):
    """pyvesc VESC with a reliable reply read.

    pyvesc's write() reads as soon as a few bytes arrived, but a reply comes
    over USB in several chunks, so it decodes half a packet and returns None
    (get_firmware_version then fails with int('None')). Here we keep reading
    until one complete packet decodes or REPLY_TIMEOUT passes.
    """

    REPLY_TIMEOUT = 0.5  # s

    def __init__(self, *args, **kwargs):
        self._io_lock = threading.Lock()  # heartbeat thread also writes
        try:
            super().__init__(*args, **kwargs)
        except Exception:
            self._abort()
            raise

    def _abort(self):
        # The heartbeat thread is not a daemon: if __init__ fails and it keeps
        # running, python never exits.
        if hasattr(self, "_stop_heartbeat"):
            self.stop_heartbeat()
        port = getattr(self, "serial_port", None)
        if port is not None and port.is_open:
            port.close()

    def get_firmware_version(self):
        version = super().get_firmware_version()
        if version == "None":
            raise TimeoutError(
                f"no reply from the VESC on {self.serial_port.port}, "
                "check the port and that VESC Tool is not using it"
            )
        return version

    def write(self, data, num_read_bytes=None):
        from pyvesc.protocol.interface import decode

        with self._io_lock:
            if num_read_bytes is None:
                self.serial_port.write(data)
                return None
            self.serial_port.reset_input_buffer()
            self.serial_port.write(data)
            buffer = b""
            deadline = time.time() + self.REPLY_TIMEOUT
            while time.time() < deadline:
                buffer += self.serial_port.read(self.serial_port.in_waiting or 1)
                response, _ = decode(buffer)
                if response is not None:
                    return response
            return None


class HIL_Interface:
    def __init__(self):
        # === Reaction wheel parameter ===
        self.Km = 0.00925
        self.vesc_one_port = "/dev/vesc_motor1"
        self.vesc_two_port = "/dev/vesc_motor2"
        self.vesc_three_port = "/dev/vesc_motor3"
        self.vesc_four_port = "/dev/vesc_motor4"

    # === Reaction wheel function ===
    def RW_motor_init(self, enabled=(True, True, True, True)):
        """This function were using to initialize the motor
        enabled: one flag per motor, a disabled motor is not opened (None)
        and is skipped by close, current control and feedback
        """
        ports = (
            self.vesc_one_port,
            self.vesc_two_port,
            self.vesc_three_port,
            self.vesc_four_port,
        )
        motors = []
        try:
            for port, use in zip(ports, enabled):
                motors.append(VESC(serial_port=port) if use else None)
        except Exception:
            # do not leave the ones already opened running their heartbeat
            for motor in motors:
                if motor is not None:
                    motor.__exit__(None, None, None)
            raise
        (
            self.RW_motor_one,
            self.RW_motor_two,
            self.RW_motor_three,
            self.RW_motor_four,
        ) = motors

    def _motors(self):
        return [
            self.RW_motor_one,
            self.RW_motor_two,
            self.RW_motor_three,
            self.RW_motor_four,
        ]

    def RW_motor_close(self):
        """This function were using to stop the motor and close the port"""
        for motor in self._motors():
            if motor is None:
                continue
            motor.set_current(0)
            motor.__exit__(None, None, None)

    def RW_current_control(self, list_current):
        """This function were using to control motor current"""
        for motor, current in zip(self._motors(), list_current):
            if motor is not None:
                motor.set_current(current)

    def RW_torque_control(self, list_torque):
        """This function were using to control motor torque"""
        _list_current = []

        for cal_current in list_torque:
            _list_current.append(cal_current / self.Km)

        self.RW_current_control(_list_current)

    def RW_feedback(self):
        """This function were using to read the motor feedback
        Return a list (one per motor) of dict with rpm, watt (input power in W,
        v_in * input current) and v_in,
        or None for a motor that did not respond or is disabled
        """
        feedback = []
        for motor in self._motors():
            measurements = None if motor is None else motor.get_measurements()
            if measurements is None:
                feedback.append(None)
                continue
            v_in = measurements.v_in
            current_in = measurements.avg_input_current
            feedback.append(
                {
                    "rpm": measurements.rpm,
                    "watt": v_in * current_in,
                    "v_in": v_in,
                }
            )

        return feedback

    # ===============================================
    def IMU_init(self):
        Sensor.autoConnect('/dev/ttyUSB1', Sensor.BaudRate.Baud921600)


# EOF
