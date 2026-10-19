import math
import os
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


MS_MAX_RPM = 180  # the fastest speed the MKS motors are ever asked for


def _modbus_crc16(data):
    """Modbus RTU CRC, sent low byte first"""
    crc = 0xFFFF
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = (crc >> 1) ^ 0xA001 if crc & 1 else crc >> 1
    return crc


class HIL_Interface:
    MS_MAX_RPM = MS_MAX_RPM

    def __init__(self):
        # === Reaction wheel parameter ===
        self.Km = 0.00925
        self.vesc_one_port = "/dev/vesc_motor1"
        self.vesc_two_port = "/dev/vesc_motor2"
        self.vesc_three_port = "/dev/vesc_motor3"
        self.vesc_four_port = "/dev/vesc_motor4"
        
        # === vector nav parameter ===
        self.vn_portname = "/dev/vn100"
        self.vn_sensor = None
        self.vn_rate = 200  # Hz, must divide the VN-100 internal 800 Hz
        self.vn_timeout = 0.2  # s without a new sample before vn_read raises
        self._vn_output = None
        self._vn_angles = None
        self._vn_stamp = 0.0
        
        # === RS485 parameter ===
        self.rs_portname = "/dev/rs485"
        self.rs_baudrate = 115200
        self.rs_address = 0x60  # Modbus slave address of the HWT101CT
        self.rs_timeout = 0.05  # s to wait for the answer
        self.rs_serial = None

        # === MKS SERVO42D (RS485, Modbus RTU) parameter, same bus as the HWT101CT ===
        self.ms_addresses = (0x01, 0x02, 0x03, 0x04)  # Modbus slave address (UartAddr)
        self.ms_microstep = 16  # must be the same as MStep on the motor screen
        self.ms_steps_per_rev = 200  # 1.8 degree motor
        self.ms_acc = 200  # 0-255, bigger is faster, 200 is about 0.5 s to 180 RPM
        self.ms_direction = 1  # -1 flips the positive direction
        self.ms_timeout = 0.05  # s to wait for the answer of one command
        self.ms_stop_timeout = 1.0  # s a motor has to stand still after the stop
        self._ms_use = (False, False, False, False)
        self._ms_moving = set()
        self._ms_deadline = 0.0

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

    VN_BASE_RATE = 800  # Hz, VN-100 internal output rate

    def vn_init(self):
        """This function were using to connect to the VN-100 and make it send
        roll, pitch, yaw by itself every 1 / vn_rate s (200 Hz by default).
        The setting is not saved in the sensor, a power cycle undoes it.
        """
        if self.VN_BASE_RATE % self.vn_rate:
            raise ValueError(
                f"vn_rate {self.vn_rate} Hz must divide {self.VN_BASE_RATE} Hz"
            )
        sensor = Sensor()
        # the SDK rejects the by-id link, it needs the real /dev/ttyUSBn
        sensor.autoConnect(os.path.realpath(self.vn_portname))
        try:
            # turn the text output off, only the binary stream below is wanted
            for port in (
                Registers.System.AsyncOutputType.SerialPort.Serial1,
                Registers.System.AsyncOutputType.SerialPort.Serial2,
            ):
                ador = Registers.System.AsyncOutputType()
                ador.ador = Registers.System.AsyncOutputType.Ador.OFF
                ador.serialPort = port
                sensor.writeRegister(ador)

            output = Registers.System.BinaryOutput1()
            output.asyncMode.serial1 = 1
            output.asyncMode.serial2 = 1
            output.rateDivisor = self.VN_BASE_RATE // self.vn_rate
            output.attitude.ypr = 1
            sensor.writeRegister(output)
        except Exception:
            sensor.disconnect()
            raise
        self._vn_output = output
        self._vn_angles = None
        self.vn_sensor = sensor

        # wait here for the first sample, so vn_read never has to wait
        deadline = time.time() + self.vn_timeout
        while not self._vn_poll():
            if time.time() > deadline:
                self.vn_close()
                raise TimeoutError(
                    f"no VN-100 data for {self.vn_timeout} s, check the cable and power"
                )
            time.sleep(0.0005)

    def _vn_poll(self):
        """Take the newest sample if the sensor sent a new one, True if it did"""
        data = self.vn_sensor.getMostRecentMeasurement(False)  # False: do not block
        if data is None or not data.matchesMessage(self._vn_output):
            return False
        ypr = data.attitude.ypr
        self._vn_angles = [ypr.roll, ypr.pitch, ypr.yaw]
        self._vn_stamp = time.time()
        return True

    def vn_read(self):
        """This function were using to read the VN-100 attitude
        Return [roll, pitch, yaw] in degrees, the newest sample of the stream.
        It looks once and returns at once, it never waits, so the caller's loop
        sets the pace. A loop faster than vn_rate gets the same value again.
        Raises TimeoutError if the sensor sent nothing for vn_timeout seconds.
        """
        if self.vn_sensor is None:
            raise RuntimeError("VN-100 is not connected, call vn_init first")
        self._vn_poll()
        if time.time() - self._vn_stamp > self.vn_timeout:
            raise TimeoutError(
                f"no VN-100 data for {self.vn_timeout} s, check the cable and power"
            )
        return list(self._vn_angles)

    def vn_close(self):
        """This function were using to disconnect the VN-100 and free the port"""
        if self.vn_sensor is not None:
            self.vn_sensor.disconnect()
            self.vn_sensor = None
            self._vn_angles = None

    # ===============================================

   
    # ===============================================



    # ===============================================


    # EOF