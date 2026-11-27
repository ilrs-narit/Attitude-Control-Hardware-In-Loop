import time

import serial

COUNTS_PER_REV = 0x4000
PITCH_M = 0.004
# +m on the axis is -counts on the encoder. Used for the moves and the reads,
# so a position read back has the sign it was commanded with
AXIS_SIGN = -1
MAX_DIST_M = 0.5
MAX_SPEED = 3000
MAX_ACC = 255
# bus silence before a request. Modbus RTU needs 3.5 characters (0.33 ms at
# 115200). 0.5 ms tested ok on the HWT101 and the MKS servos
BUS_SILENT_S = 0.0005
REPLY_TIMEOUT_S = 0.05
# an 0xFF on the bus (in a servo reply: every negative encoder count) makes the
# HWT101 swallow the next frame, so its request goes after a throwaway one.
# One 0x00 was enough on the rig (20/20), two for a margin
IMU_GUARD = b"\x00\x00"

# MKS serial protocol: request 0xFA, address, function, data, sum8.
# Reply 0xFB, address, function, data, sum8
MKS_TX, MKS_RX = 0xFA, 0xFB
MKS_ENCODER = 0x31  # int48 encoder counts, multi-turn since power on or home
MKS_HOME = 0x91
MKS_MOVE_REL = 0xF4
MKS_MOVE_ABS = 0xF5


class NoResponseError(IOError):
    """A device on the bus did not answer"""


class InvalidResponseError(IOError):
    """A reply was short or broken, or the servo refused the command"""


class RefusedError(InvalidResponseError):
    """The servo answered status 0 to a move or home, it does that while it is
    still moving to its last target"""


BUS_ERRORS = (NoResponseError, InvalidResponseError)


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


def _sum8(data):
    """MKS checksum function

    Args:
        data (bytes): frame without the checksum

    Returns:
        bytes: the low byte of the sum of all bytes
    """
    return bytes([sum(data) & 0xFF])


class RSInterface:
    def __init__(self, portname="/dev/rs485", baudrate=115200):
        """RS485 bus interface for the WITMOTION HWT101 (Modbus RTU) and the 4
        MKS stepper servos (MKS serial protocol), both on one port.
        Opens the serial port right away.

        Args:
            portname (str): serial port of the RS485 adapter
            baudrate (int): bus baudrate, every device on the bus must match
        """
        self.rs_portname = portname
        self.rs_baudrate = baudrate
        self._imu_addr = 0x60
        self._servo_addr = [0x01, 0x02, 0x03, 0x04]
        # lock the port: a second program on the bus mixes its frames with
        # ours and both time out, with the lock it fails at start instead
        self._port = serial.Serial(portname, baudrate, timeout=REPLY_TIMEOUT_S, exclusive=True)
        self._last_reply = 0.0  # time.monotonic of the last reply

    def close(self):
        """Release the exclusive bus port after its owner thread stops."""
        self._port.close()

    def _transact(self, request, reply_len, guard=b""):
        """Sends one request and reads its reply, after BUS_SILENT_S of bus
        silence since the last reply

        Args:
            request (bytes): the whole frame
            reply_len (int): bytes expected back
            guard (bytes): sent first, then BUS_SILENT_S of silence, see IMU_GUARD

        Returns:
            bytes: the reply, shorter or empty when the device did not answer
                within REPLY_TIMEOUT_S
        """
        wait = self._last_reply + BUS_SILENT_S - time.monotonic()
        if wait > 0:
            time.sleep(wait)
        # also drops a late "move complete" frame an MKS servo sends by itself
        self._port.reset_input_buffer()
        if guard:
            self._port.write(guard)
            self._port.flush()  # out on the wire before the silence starts
            time.sleep(BUS_SILENT_S)
        self._port.write(request)
        reply = self._port.read(reply_len)
        self._last_reply = time.monotonic()
        return reply

    def _realign(self, reply, header):
        """A frame a servo sent by itself ("move complete") can come in just
        before a reply and shift it, seen on the rig: fb 01 f3 60 03 0e ... for
        the IMU, 04 f4 00 f3 fb for a servo, or a whole one, fb 03 f5 02 f5
        read as the reply of servo 4. Moves the reply to the first place its
        header could start and reads the bytes still missing.

        Args:
            reply (bytes): what came, as long as the reply should be
            header (bytes): the first bytes of the expected reply

        Returns:
            bytes: the realigned reply, or reply as it was when no header starts in it
        """
        buf = reply
        for _ in range(2):  # the second time with the bytes after a whole stray frame
            for start in range(1, len(buf)):
                if header.startswith(buf[start:start + len(header)]):
                    frame = buf[start:]
                    return frame[:len(reply)] + self._port.read(max(0, len(reply) - len(frame)))
            buf += self._port.read(len(reply))
        return reply

    def _servo_address(self, servo_num):
        """Motor address lookup function

        Args:
            servo_num (int): motor number, 1-4

        Returns:
            int: bus address of that motor

        Raises:
            ValueError: servo_num is not 1-4
        """
        if servo_num not in (1, 2, 3, 4):
            raise ValueError(f"invalid servo_num {servo_num}, expected 1-4")
        return self._servo_addr[servo_num - 1]

    def _servo_request(self, servo_num, data, reply_len):
        """One MKS request and its checked reply

        Args:
            servo_num (int): motor number, 1-4
            data (bytes): function code, then its data
            reply_len (int): bytes expected back, header and checksum included

        Returns:
            bytes: the reply data, between the function code and the checksum

        Raises:
            ValueError: servo_num is not 1-4
            NoResponseError: the servo did not answer
            InvalidResponseError: the reply is short or broken
        """
        addr = self._servo_address(servo_num)
        header = bytes([MKS_RX, addr, data[0]])
        request = bytes([MKS_TX, addr]) + data
        reply = self._transact(request + _sum8(request), reply_len)
        if not reply:
            raise NoResponseError(f"no answer from servo {servo_num}")

        def valid(frame):
            return len(frame) == reply_len and frame[:3] == header and _sum8(frame[:-1]) == frame[-1:]

        if not valid(reply):
            realigned = self._realign(reply, header)
            if not valid(realigned):
                raise InvalidResponseError(f"bad reply from servo {servo_num}: {reply.hex(' ')}")
            reply = realigned
        return reply[3:-1]

    def _servo_command(self, servo_num, data, refused_ok=False):
        """One MKS command that answers with a status byte, 0 is a refusal

        Args:
            servo_num (int): motor number, 1-4
            data (bytes): function code, then its data
            refused_ok (bool): True takes status 0 too, a stop gets it from a
                motor that was not moving

        Raises:
            ValueError: servo_num is not 1-4
            NoResponseError: the servo did not answer
            InvalidResponseError: the reply is broken
            RefusedError: the servo refused, it is still moving
        """
        status = self._servo_request(servo_num, data, 5)[0]
        if status == 0 and not refused_ok:
            raise RefusedError(f"servo {servo_num} refused the command, still moving?")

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

    def _move_data(self, function, dist, speed, acc):
        """Move command data function, clamps dist, speed and acc first

        Args:
            function (int): MKS_MOVE_REL or MKS_MOVE_ABS
            dist (float): distance on the axis (m), clamped to +-MAX_DIST_M
            speed (int): motor speed (RPM), clamped to 0-MAX_SPEED
            acc (int): acceleration, clamped to 0-MAX_ACC

        Returns:
            bytes: function, speed (2), acc, counts (int32) in the encoder direction
        """
        dist = self._clamp(dist, -MAX_DIST_M, MAX_DIST_M)
        speed = int(self._clamp(speed, 0, MAX_SPEED))
        acc = int(self._clamp(acc, 0, MAX_ACC))
        counts = AXIS_SIGN * round(dist / PITCH_M * COUNTS_PER_REV)
        return bytes([function]) + speed.to_bytes(2, "big") + bytes([acc]) + counts.to_bytes(4, "big", signed=True)

    def _imu_read_registers(self, register, count):
        """IMU holding register read function (Modbus function code 3)

        Args:
            register (int): first register
            count (int): number of registers

        Returns:
            list: register values

        Raises:
            NoResponseError: the IMU did not answer
            InvalidResponseError: the reply is short or broken
        """
        request = bytes([self._imu_addr, 3]) + register.to_bytes(2, "big") + count.to_bytes(2, "big")
        reply_len = 5 + 2 * count  # addr, fc, byte count, data, crc(2)
        reply = self._transact(request + _crc16(request), reply_len, IMU_GUARD)
        if not reply:
            raise NoResponseError("no answer from the IMU")
        header = bytes([self._imu_addr, 3, 2 * count])

        def valid(frame):
            return len(frame) == reply_len and frame[:3] == header and _crc16(frame[:-2]) == frame[-2:]

        if not valid(reply):
            realigned = self._realign(reply, header)
            if not valid(realigned):
                raise InvalidResponseError(f"bad IMU reply: {reply.hex(' ')}")
            reply = realigned
        return [int.from_bytes(reply[i:i + 2], "big") for i in range(3, 3 + 2 * count, 2)]

    def yaw_imu_read(self):
        """IMU reader function (WITMOTION z axis), about 4 ms per read at
        115200, so it keeps up with a 200 Hz loop

        Returns:
            list: [deg/s, deg]

        Raises:
            NoResponseError: the IMU did not answer
            InvalidResponseError: the reply is short or broken
        """
        # 0x39 = GZ ... 0x3F = Yaw, read in one transaction so both samples match
        regs = self._imu_read_registers(0x39, 7)
        s16 = lambda v: v - 65536 if v > 32767 else v
        return [s16(regs[0]) / 32768 * 2000, s16(regs[6]) / 32768 * 180]   # deg/s, deg

    def _encoder_angle(self, servo_num):
        """One motor encoder reader function

        Args:
            servo_num (int): motor number, 1-4

        Returns:
            float: angle (deg) in the axis direction (AXIS_SIGN), multi-turn
                since power on or home, None if the motor did not answer

        Raises:
            ValueError: servo_num is not 1-4
        """
        try:
            data = self._servo_request(servo_num, bytes([MKS_ENCODER]), 10)
        except BUS_ERRORS:
            return None  # this motor did not answer
        raw = int.from_bytes(data, "big", signed=True)  # int48
        return AXIS_SIGN * raw * 360.0 / COUNTS_PER_REV

    def servo_encoder_read(self):
        """Stepper motor encoder reader function. Interface via RS485

        Returns:
            list: angles of each motor [deg, deg, deg, deg] in the axis
                direction, multi-turn since power on or home, None for a motor
                that did not answer
        """
        return [self._encoder_angle(servo_num) for servo_num in (1, 2, 3, 4)]

    def servo_position_read_axis(self, servo_num):
        """Linear axis position of one motor, one bus transaction instead of
        four, for a loop that takes turns between the devices on the bus

        Args:
            servo_num (int): motor number, 1-4

        Returns:
            float: position (m), None if the motor did not answer
        """
        angle = self._encoder_angle(servo_num)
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

    # Every command below raises ValueError for a servo_num that is not 1-4,
    # NoResponseError when the servo did not answer and InvalidResponseError
    # for a broken reply or a refused command

    def servo_go_home(self, servo_num):
        """Stepper motor go home function

        Args:
            servo_num (int): motor number, 1-4
        """
        self._servo_command(servo_num, bytes([MKS_HOME]))

    def servo_move_relative_axis(self, servo_num, dist, speed=MAX_SPEED, acc=255):
        """Stepper motor relative move function, moves from where the axis is now

        Args:
            servo_num (int): motor number, 1-4
            dist (float): distance to move (m), negative moves backward, clamped to +-0.5
            speed (int): motor speed (RPM), clamped to 0-3000
            acc (int): acceleration, clamped to 0-255
        """
        self._servo_command(servo_num, self._move_data(MKS_MOVE_REL, dist, speed, acc))

    def servo_stop_relative_axis(self, servo_num, acc=255):
        """Stepper motor relative move stop function

        Args:
            servo_num (int): motor number, 1-4
            acc (int): deceleration, 0 stops at once, clamped to 0-255
        """
        self._servo_command(servo_num, self._move_data(MKS_MOVE_REL, 0, 0, acc), refused_ok=True)

    def servo_move_abs_axis(self, servo_num, dist, speed=MAX_SPEED, acc=255):
        """Stepper motor absolute move function, moves to a position from the zero point

        Args:
            servo_num (int): motor number, 1-4
            dist (float): target position (m), clamped to +-0.5
            speed (int): motor speed (RPM), clamped to 0-3000
            acc (int): acceleration, clamped to 0-255
        """
        self._servo_command(servo_num, self._move_data(MKS_MOVE_ABS, dist, speed, acc))

    def servo_stop_abs_axis(self, servo_num, acc=255):
        """Stepper motor absolute move stop function

        Args:
            servo_num (int): motor number, 1-4
            acc (int): deceleration, 0 stops at once, clamped to 0-255
        """
        self._servo_command(servo_num, self._move_data(MKS_MOVE_ABS, 0, 0, acc), refused_ok=True)
