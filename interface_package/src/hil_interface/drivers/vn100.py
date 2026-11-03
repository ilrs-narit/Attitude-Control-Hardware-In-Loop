import math
import os
import time

from vectornav import Registers, Sensor

class VNInterface:
    def __init__(self, portname = "/dev/vn100", rate=200):
        """VN-100 IMU interface. Does not touch the sensor, call vn_init to connect.

        Args:
            portname (str): serial port of the VN-100, a by-id link is fine
            rate (int): output rate (Hz), must divide the VN-100 internal 800 Hz
        """
        self.vn_portname = portname
        self.vn_sensor = None
        self.vn_rate = rate  # Hz, must divide the VN-100 internal 800 Hz
        self.vn_timeout = 0.2  # s without a new sample before vn_read raises
        self._vn_output = None
        self._vn_angles = None
        self._vn_rates = None
        self._vn_stamp = 0.0
        self._vn_base_rate = 800

    def vn_init(self):
        """VN-100 connect function, makes the sensor stream roll, pitch, yaw
        and the angular rate by itself every 1 / vn_rate s. The setting is not saved in the sensor,
        a power cycle undoes it. Waits for the first sample before returning.

        Raises:
            ValueError: vn_rate is not a positive integer dividing 800 Hz
            TimeoutError: no sample within vn_timeout s
        """
        if (
            not isinstance(self.vn_rate, int)
            or self.vn_rate <= 0
            or self._vn_base_rate % self.vn_rate
        ):
            raise ValueError(
                f"vn_rate {self.vn_rate} Hz must be a positive integer dividing "
                f"{self._vn_base_rate} Hz"
            )
        self.vn_close()  # calling vn_init again must not leave the old connection open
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
            output.rateDivisor = self._vn_base_rate // self.vn_rate
            output.attitude.ypr = 1
            # bias compensated body rate, in the same message so it matches the angles
            output.imu.angularRate = 1
            sensor.writeRegister(output)
        except Exception:
            sensor.disconnect()
            raise
        self._vn_output = output
        self._vn_angles = None
        self._vn_rates = None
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
        """VN-100 sample poll function, takes the newest sample if there is one

        Returns:
            bool: True if a new sample was taken
        """
        data = self.vn_sensor.getMostRecentMeasurement(False)  # False: do not block
        if data is None or not data.matchesMessage(self._vn_output):
            return False
        ypr = data.attitude.ypr  # deg
        rate = data.imu.angularRate  # rad/s about body x, y, z
        self._vn_angles = [math.radians(ypr.roll), math.radians(ypr.pitch), math.radians(ypr.yaw)]
        self._vn_rates = [rate[0], rate[1], rate[2]]
        self._vn_stamp = time.time()
        return True

    def _vn_update(self):
        """Newest sample take function for the readers

        Raises:
            RuntimeError: vn_init was not called
            TimeoutError: no new sample for vn_timeout s
        """
        if self.vn_sensor is None:
            raise RuntimeError("VN-100 is not connected, call vn_init first")
        self._vn_poll()
        if time.time() - self._vn_stamp > self.vn_timeout:
            raise TimeoutError(
                f"no VN-100 data for {self.vn_timeout} s, check the cable and power"
            )

    @property
    def sample_stamp_ns(self):
        """Acquisition time of the cached sample, including repeated reads."""
        return round(self._vn_stamp * 1e9)

    def vn_read(self):
        """VN-100 attitude reader function, newest sample of the stream.
        Never waits, so the caller's loop sets the pace. A loop faster than
        vn_rate gets the same value again.

        Returns:
            list: [roll, pitch, yaw] in [rad, rad, rad]

        Raises:
            RuntimeError: vn_init was not called
            TimeoutError: no new sample for vn_timeout s
        """
        self._vn_update()
        return list(self._vn_angles)

    def vn_read_rate(self):
        """VN-100 angular rate reader function, newest sample of the stream,
        never waits like vn_read. These are body rates (gyro x, y, z), not
        the rate of change of the roll, pitch, yaw angles: the two only match
        for small angles.

        Returns:
            list: [x rate, y rate, z rate] in [rad/s, rad/s, rad/s], about body x, y, z

        Raises:
            RuntimeError: vn_init was not called
            TimeoutError: no new sample for vn_timeout s
        """
        self._vn_update()
        return list(self._vn_rates)

    def vn_close(self):
        """VN-100 disconnect function, frees the port. Safe to call twice"""
        if self.vn_sensor is not None:
            self.vn_sensor.disconnect()
            self.vn_sensor = None
            self._vn_angles = None
            self._vn_rates = None
