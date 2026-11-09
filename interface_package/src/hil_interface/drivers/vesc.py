import threading
import time

from pyvesc import VESC as _PyVESC


class VESC(_PyVESC):
    """pyvesc VESC with a reliable reply read

    pyvesc's write() reads as soon as a few bytes arrived, but a reply comes
    over USB in several chunks, so it decodes half a packet and returns None
    (get_firmware_version then fails with int('None')). Here we keep reading
    until one complete packet decodes or REPLY_TIMEOUT passes.
    """

    REPLY_TIMEOUT = 0.5  # s, startup queries
    read_deadline = None  # monotonic deadline supplied by the hardware owner thread

    def __init__(self, *args, **kwargs):
        """Opens the VESC, closes the port and heartbeat again if that fails

        Args:
            *args: passed to pyvesc VESC
            **kwargs: passed to pyvesc VESC, e.g. serial_port
        """
        self._io_lock = threading.Lock()  # heartbeat thread also writes
        try:
            super().__init__(*args, **kwargs)
        except Exception:
            self._abort()
            raise

    def _abort(self):
        """Heartbeat stop and port close function for a failed __init__.
        The heartbeat thread is not a daemon: if it keeps running, python never exits.
        """
        if hasattr(self, "_stop_heartbeat"):
            self.stop_heartbeat()
        port = getattr(self, "serial_port", None)
        if port is not None and port.is_open:
            port.close()

    def get_firmware_version(self):
        """VESC firmware version reader function

        Returns:
            str: firmware version

        Raises:
            TimeoutError: the VESC did not reply
        """
        version = super().get_firmware_version()
        if version == "None":
            raise TimeoutError(
                f"no reply from the VESC on {self.serial_port.port}, "
                "check the port and that VESC Tool is not using it"
            )
        return version

    def write(self, data, num_read_bytes=None):
        """VESC packet write function, keeps reading until a full reply decodes

        Args:
            data (bytes): encoded packet to send
            num_read_bytes (int): None to only send, anything else waits for a reply

        Returns:
            object: decoded reply message, None if only sending or no reply
                within REPLY_TIMEOUT s
        """
        from pyvesc.protocol.interface import decode

        with self._io_lock:
            if num_read_bytes is None:
                self.serial_port.write(data)
                return None
            self.serial_port.reset_input_buffer()
            self.serial_port.write(data)
            buffer = b""
            deadline = time.monotonic() + self.REPLY_TIMEOUT
            if self.read_deadline is not None:
                deadline = min(deadline, self.read_deadline)
            previous_timeout = self.serial_port.timeout
            try:
                while time.monotonic() < deadline:
                    self.serial_port.timeout = max(0.0, deadline - time.monotonic())
                    buffer += self.serial_port.read(self.serial_port.in_waiting or 1)
                    response, _ = decode(buffer)
                    if response is not None:
                        return response
                return None
            finally:
                self.serial_port.timeout = previous_timeout


class VESCInterface:
    def __init__(self):
        """Reaction wheel interface for the 4 VESCs. Does not touch the
        hardware, call RW_motor_init to open the ports.
        """
        self.Km = 0.00925
        self.pole_pairs = (
            7  # motor pole pairs, the VESC reports electrical rpm = rpm * pole_pairs
        )
        self.vesc_one_port = "/dev/vesc_motor1"
        self.vesc_two_port = "/dev/vesc_motor2"
        self.vesc_three_port = "/dev/vesc_motor3"
        self.vesc_four_port = "/dev/vesc_motor4"

    def RW_motor_init(self, enabled=(True, True, True, True)):
        """Reaction wheel motor init function, opens the VESC ports.
        If one fails, the ones already opened are closed again.

        Args:
            enabled (tuple): one bool per motor, a disabled motor is not opened
                (None) and is skipped by close, current control and feedback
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
                motor = VESC(serial_port=port) if use else None
                motors.append(motor)
                if motor is not None:
                    motor.serial_port.write_timeout = 0.02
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
        """Motor list function

        Returns:
            list: the 4 VESC motors, None for a disabled motor
        """
        return [
            self.RW_motor_one,
            self.RW_motor_two,
            self.RW_motor_three,
            self.RW_motor_four,
        ]

    def motor_close(self):
        """Reaction wheel stop function, sets 0 A and closes every port.
        A motor that fails does not stop the others from being stopped and
        closed, the first error is raised at the end. Safe to call twice,
        the closed motors become None and are skipped like disabled ones.
        """
        errors = []
        for motor in self._motors():
            if motor is None:
                continue
            try:
                motor.set_current(0)
            except Exception as error:
                errors.append(error)
            finally:
                try:
                    motor.__exit__(None, None, None)
                except Exception as error:
                    errors.append(error)
        (
            self.RW_motor_one,
            self.RW_motor_two,
            self.RW_motor_three,
            self.RW_motor_four,
        ) = (None, None, None, None)
        if errors:
            raise errors[0]

    def current_control(self, c_one, c_two, c_three, c_four):
        """Reaction wheel current control function

        Args:
            c_one (float): motor 1 current (A)
            c_two (float): motor 2 current (A)
            c_three (float): motor 3 current (A)
            c_four (float): motor 4 current (A)
        """
        list_current = [c_one, c_two, c_three, c_four]
        for motor, current in zip(self._motors(), list_current):
            if motor is not None:
                motor.set_current(current)

    def torque_control(self, tau_one, tau_two, tau_three, tau_four):
        """Reaction wheel torque control function, current = torque / Km

        Args:
            tau_one (float): motor 1 torque command (Nm)
            tau_two (float): motor 2 torque command (Nm)
            tau_three (float): motor 3 torque command (Nm)
            tau_four (float): motor 4 torque command (Nm)
        """
        # torque = Km * I
        self.current_control(
            tau_one / self.Km,
            tau_two / self.Km,
            tau_three / self.Km,
            tau_four / self.Km,
        )

    def feedback(self, deadline=None):
        """Reaction wheel feedback reader function

        Args:
            deadline (float): optional monotonic deadline shared by all four reads

        Returns:
            list: one per motor, dict {"rpm": motor rpm (the VESC electrical rpm / pole_pairs),
                "watt": W (v_in * input current), "v_in": V, "I_in": A input current,
                "torque": Nm the motor makes, Km * motor current}, or None for a motor
                that did not respond or is disabled
        """
        feedback = []
        for motor in self._motors():
            if motor is not None:
                motor.read_deadline = deadline
            try:
                measurements = (
                    None
                    if motor is None
                    or (deadline is not None and time.monotonic() >= deadline)
                    else motor.get_measurements()
                )
            finally:
                if motor is not None:
                    motor.read_deadline = None
            if measurements is None:
                feedback.append(None)
                continue
            v_in = measurements.v_in
            current_in = measurements.avg_input_current
            feedback.append(
                {
                    "rpm": measurements.rpm / self.pole_pairs,
                    "watt": v_in * current_in,
                    "v_in": v_in,
                    "I_in": current_in,
                    "torque": self.Km * measurements.avg_motor_current,
                }
            )

        return feedback
