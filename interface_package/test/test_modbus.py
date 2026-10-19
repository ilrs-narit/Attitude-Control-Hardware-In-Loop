import minimalmodbus, serial, time

PORT, BAUD = "/dev/ttyUSB0", 115200

def make(addr):
    inst = minimalmodbus.Instrument(PORT, addr, mode=minimalmodbus.MODE_RTU)
    inst.serial.baudrate = BAUD
    inst.serial.parity = serial.PARITY_NONE
    inst.serial.stopbits = 1
    inst.serial.timeout = 0.05
    inst.clear_buffers_before_each_transaction = True
    return inst

servos = [make(addr) for addr in (0x01, 0x02, 0x03, 0x04)]
imu = make(0x60)

COUNTS_PER_REV = 0x4000  # MKS encoder counts for one turn

def read_imu():
    gz, = imu.read_registers(0x39, 1, functioncode=3)
    yaw, = imu.read_registers(0x3F, 1, functioncode=3)
    s16 = lambda v: v - 65536 if v > 32767 else v
    return s16(gz) / 32768 * 2000, s16(yaw) / 32768 * 180   # deg/s, deg

def read_encoder(servo):
    # MKS manual 3.1.2: function 04H, register 0x31, 3 registers = int48 cumulative encoder
    words = servo.read_registers(0x31, 3, functioncode=4)
    raw = int.from_bytes(b"".join(w.to_bytes(2, "big") for w in words), "big", signed=True)
    return raw * 360.0 / COUNTS_PER_REV   # deg, multi-turn since power on

def read_all_encoders():
    angles = []
    for servo in servos:
        try:
            angles.append(read_encoder(servo))
        except (minimalmodbus.NoResponseError, minimalmodbus.InvalidResponseError):
            angles.append(None)   # this motor did not answer
    return angles

while True:
    rate, yaw = read_imu()
    angles = read_all_encoders()
    print(f"yaw {yaw:8.2f} deg | " + "  ".join(
        f"M{i + 1} {a:10.2f}" if a is not None else f"M{i + 1} {'---':>10}"
        for i, a in enumerate(angles)))
