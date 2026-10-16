import time

import serial
from pyvesc import VESC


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
        motors = [
            VESC(serial_port=port) if use else None for port, use in zip(ports, enabled)
        ]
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
        Return a list (one per motor) of dict with rpm, watt_hours and v_in,
        or None for a motor that did not respond or is disabled
        """
        feedback = []
        for motor in self._motors():
            measurements = None if motor is None else motor.get_measurements()
            if measurements is None:
                feedback.append(None)
                continue
            feedback.append(
                {
                    "rpm": measurements.rpm,
                    "watt_hours": measurements.watt_hours,
                    "v_in": measurements.v_in,
                }
            )

        return feedback
