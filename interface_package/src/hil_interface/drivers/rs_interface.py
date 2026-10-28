import time

import minimalmodbus
import serial

COUNTS_PER_REV = 0x4000
PITCH_M = 0.004
# +m on the axis is -counts on the encoder. Used for the moves and the reads,
# so a position read back has the sign it was commanded with
AXIS_SIGN = -1
MAX_DIST_M = 0.5
MAX_SPEED = 3000
MAX_ACC = 255
# bus silence before an IMU request. Modbus RTU needs 3.5 characters (0.33 ms
# at 115200), minimalmodbus always waits 1.75 ms. 0.5 ms tested ok on the HWT101
IMU_SILENT_S = 0.0005

MODBUS_ERRORS = (minimalmodbus.NoResponseError, minimalmodbus.InvalidResponseError)

def _crc16(data):
    """Modbus RTU CRC16 function

    Args:
        data (bytes): frame without the CRC

    Returns:
        bytes: CRC, low byte first as sent on the bus
    """
    crc = 0xFFFF
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = (crc >> 1) ^ 0xA001 if crc & 1 else crc >> 1
    return crc.to_bytes(2, "little")

class RSInterface:
    def __init__(self, portname="/dev/rs485", baudrate=115200):
        """RS485 bus interface for the WITMOTION IMU and the 4 stepper motors.
        Opens the serial port right away.

        Args:
            portname (str): serial port of the RS485 adapter
            baudrate (int): bus baudrate, every device on the bus must match
        """
        self.rs_portname = portname
        self.rs_baudrate = baudrate
        self._imu_addr = 0x60
        self._servo_addr = [0x01, 0x02, 0x03, 0x04]
        self._imu = self._make(self._imu_addr)
        self._servos = [self._make(addr) for addr in self._servo_addr]

    def _make(self, addr):
        """Modbus RTU instrument maker function

        Args:
            addr (int): Modbus slave address of the device

        Returns:
            minimalmodbus.Instrument: instrument set up for the bus
        """
        inst = minimalmodbus.Instrument(self.rs_portname, addr, mode=minimalmodbus.MODE_RTU)
        inst.serial.baudrate = self.rs_baudrate
        inst.serial.parity = serial.PARITY_NONE
        inst.serial.stopbits = 1
        inst.serial.timeout = 0.05
        # lock the port: a second program on the bus mixes its frames with
        # ours and both time out, with the lock it fails at start instead
        inst.serial.exclusive = True
        inst.clear_buffers_before_each_transaction = True
        return inst

    def _servo(self, servo_num):
        """Motor instrument lookup function

        Args:
            servo_num (int): motor number, 1-4

        Returns:
            minimalmodbus.Instrument: instrument of that motor

        Raises:
            ValueError: servo_num is not 1-4
        """
        if servo_num not in (1, 2, 3, 4):
            raise ValueError(f"invalid servo_num {servo_num}, expected 1-4")
        return self._servos[servo_num - 1]

    @staticmethod
    def _clamp(value, low, high):
        """Clamp function, keeps value inside [low, high]

        Args:
            value (float): value to clamp
            low (float): lower limit
            high (float): upper limit

        Returns:
            float: clamped value
        """
        return max(low, min(high, value))

    def _move_words(self, dist, speed, acc):
        """Move command register words function, clamps dist, speed and acc first

        Args:
            dist (float): distance on the axis (m), clamped to +-MAX_DIST_M
            speed (int): motor speed (RPM), clamped to 0-MAX_SPEED
            acc (int): acceleration, clamped to 0-MAX_ACC

        Returns:
            list: [acc, speed, high word, low word], counts in the encoder direction
        """
        dist = self._clamp(dist, -MAX_DIST_M, MAX_DIST_M)
        speed = int(self._clamp(speed, 0, MAX_SPEED))
        acc = int(self._clamp(acc, 0, MAX_ACC))
        counts = AXIS_SIGN * round(dist / PITCH_M * COUNTS_PER_REV)
        return [acc, speed] + self._int32_words(counts)

    @staticmethod
    def _int32_words(value):
        """int32 to Modbus register words function, two's complement for negative values

        Args:
            value (int): signed 32 bit value

        Returns:
            list: [high word, low word]
        """
        value &= 0xFFFFFFFF
        return [value >> 16, value & 0xFFFF]

    def _imu_read_registers(self, register, count):
        """IMU holding register read function (function code 3) straight on
        the serial port, without the 1.75 ms wait minimalmodbus does before
        every request, see IMU_SILENT_S. The port is the one minimalmodbus
        shares between all instruments on the bus.

        Args:
            register (int): first register
            count (int): number of registers

        Returns:
            list: register values

        Raises:
            minimalmodbus.NoResponseError: the IMU did not answer
            minimalmodbus.InvalidResponseError: the reply is short or broken
        """
        port = self._imu.serial
        # minimalmodbus keeps the time of the last reply per port, the servo
        # calls set it too, so both keep the silence before their request
        last_reply = minimalmodbus._latest_read_times
        wait = last_reply.get(port.port, 0) + IMU_SILENT_S - time.monotonic()
        if wait > 0:
            time.sleep(wait)

        request = bytes([self._imu_addr, 3]) + register.to_bytes(2, "big") + count.to_bytes(2, "big")
        request += _crc16(request)
        reply_len = 5 + 2 * count  # addr, fc, byte count, data, crc(2)
        port.reset_input_buffer()
        port.write(request)
        reply = port.read(reply_len)
        last_reply[port.port] = time.monotonic()

        if not reply:
            raise minimalmodbus.NoResponseError("no answer from the IMU")
        if (
            len(reply) != reply_len
            or reply[:3] != bytes([self._imu_addr, 3, 2 * count])
            or _crc16(reply[:-2]) != reply[-2:]
        ):
            raise minimalmodbus.InvalidResponseError(f"bad IMU reply: {reply.hex(' ')}")
        return [int.from_bytes(reply[i:i + 2], "big") for i in range(3, 3 + 2 * count, 2)]

    def yaw_imu_read(self):
        """IMU reader function (WITMOTION z axis), about 4 ms per read at
        115200, so it keeps up with a 200 Hz loop

        Returns:
            list: [deg/s, deg]

        Raises:
            minimalmodbus.NoResponseError: the IMU did not answer
            minimalmodbus.InvalidResponseError: the reply is short or broken
        """
        # 0x39 = GZ ... 0x3F = Yaw, read in one transaction so both samples match
        regs = self._imu_read_registers(0x39, 7)
        s16 = lambda v: v - 65536 if v > 32767 else v
        return [s16(regs[0]) / 32768 * 2000, s16(regs[6]) / 32768 * 180]   # deg/s, deg

    @staticmethod
    def _encoder_angle(servo):
        """One motor encoder reader function

        Args:
            servo (minimalmodbus.Instrument): instrument of that motor

        Returns:
            float: angle (deg) in the axis direction (AXIS_SIGN), multi-turn
                since power on, None if the motor did not answer
        """
        try:
            words = servo.read_registers(0x31, 3, functioncode=4)
        except MODBUS_ERRORS:
            return None  # this motor did not answer
        raw = int.from_bytes(b"".join(w.to_bytes(2, "big") for w in words), "big", signed=True)
        return AXIS_SIGN * raw * 360.0 / COUNTS_PER_REV

    def servo_encoder_read(self):
        """Stepper motor encoder reader function. Interface via RS485

        Returns:
            list: angles of each motor [deg, deg, deg, deg] in the axis
                direction, multi-turn since power on, None for a motor that
                did not answer
        """
        return [self._encoder_angle(servo) for servo in self._servos]

    def servo_position_read_axis(self, servo_num):
        """Linear axis position of one motor, one bus transaction instead of
        four, for a loop that takes turns between the devices on the bus

        Args:
            servo_num (int): motor number, 1-4

        Returns:
            float: position (m), None if the motor did not answer
        """
        angle = self._encoder_angle(self._servo(servo_num))
        return None if angle is None else angle / 360.0 * PITCH_M

    def servo_position_read(self):
        """Linear axis position of each motor

        Returns:
            list: positions of each axis [m, m, m, m], None for a motor that
                did not answer
        """
        return [
            None if angle is None else angle / 360.0 * PITCH_M
            for angle in self.servo_encoder_read()
        ]

    def servo_go_home(self, servo_num):
        """Stepper motor go home function

        Args:
            servo_num (int): motor number, 1-4
        """
        servo = self._servo(servo_num)
        servo.write_register(0x91, 1, functioncode=6)

    def servo_move_relative_axis(self, servo_num, dist, speed=MAX_SPEED, acc=255):
        """Stepper motor relative move function, moves from where the axis is now

        Args:
            servo_num (int): motor number, 1-4
            dist (float): distance to move (m), negative moves backward, clamped to +-0.5
            speed (int): motor speed (RPM), clamped to 0-3000
            acc (int): acceleration, clamped to 0-255
        """
        servo = self._servo(servo_num)
        servo.write_registers(0xF4, self._move_words(dist, speed, acc))

    def servo_stop_relative_axis(self, servo_num, acc=255):
        """Stepper motor relative move stop function

        Args:
            servo_num (int): motor number, 1-4
            acc (int): deceleration, 0 stops at once, clamped to 0-255
        """
        servo = self._servo(servo_num)
        servo.write_registers(0xF4, self._move_words(0, 0, acc))

    def servo_move_abs_axis(self, servo_num, dist, speed=MAX_SPEED, acc=255):
        """Stepper motor absolute move function, moves to a position from the zero point

        Args:
            servo_num (int): motor number, 1-4
            dist (float): target position (m), clamped to +-0.5
            speed (int): motor speed (RPM), clamped to 0-3000
            acc (int): acceleration, clamped to 0-255
        """
        servo = self._servo(servo_num)
        servo.write_registers(0xF5, self._move_words(dist, speed, acc))

    def servo_stop_abs_axis(self, servo_num, acc=255):
        """Stepper motor absolute move stop function

        Args:
            servo_num (int): motor number, 1-4
            acc (int): deceleration, 0 stops at once, clamped to 0-255
        """
        servo = self._servo(servo_num)
        servo.write_registers(0xF5, self._move_words(0, 0, acc))
