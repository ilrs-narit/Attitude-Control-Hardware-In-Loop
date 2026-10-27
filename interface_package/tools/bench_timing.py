"""Driver timing benchmark: how long each driver call really takes, so the loop
rates of the hardware node come from measured numbers instead of guesses.

Read only by default: the wheels stay at 0 A and the servos get no commands
(--writes sends servo stop commands, which never move an axis).

Run from interface_package/ with the venv active:

    python tools/bench_timing.py                         # every device, one after another
    python tools/bench_timing.py --device rs -n 500      # one device
    python tools/bench_timing.py --concurrent            # vn, vesc and rs at the same time
    python tools/bench_timing.py --mock -n 100           # simulated hardware, checks the script
    python tools/bench_timing.py --csv bench.csv         # also save every sample

Close VESC Tool and anything else that holds the ports first.
"""
import argparse
import csv
import os
import sys
import threading
import time
import types
from concurrent import futures
from dataclasses import dataclass
from unittest import mock

WARMUP = 20  # first calls of every test are thrown away (port buffers, caches)
VN_POLL_S = 0.0001  # VN-100 poll step, the resolution of the sample interval test
MOCK_TURNAROUND_S = 0.0005  # simulated device reply delay on the RS485 bus

# driver default ports, only used for the environment check
PORTS = {
    "vn": ["/dev/vn100"],
    "rs": ["/dev/rs485"],
    "vesc": [f"/dev/vesc_motor{i}" for i in range(1, 5)],
}

# ---------------------------------------------------------------- results

@dataclass
class Result:
    """Timing samples of one test

    Attributes:
        name (str): test name
        samples_ns (list): one duration per call (ns)
        failures (int): calls that raised or returned no data
        error (str): first failure, to show why
        wire_s (float): theoretical time on the wire (s), None if not known
        rate_from (str): "p99" gives the max safe loop rate 1 / p99,
            "median" gives the measured rate 1 / median, None gives no rate
    """
    name: str
    samples_ns: list
    failures: int = 0
    error: str = ""
    wire_s: float = None
    rate_from: str = "p99"

def percentile(sorted_ns, p):
    """Nearest rank percentile function

    Args:
        sorted_ns (list): samples, sorted
        p (float): percentile, 0-100

    Returns:
        int: sample at that percentile
    """
    k = round(p / 100 * (len(sorted_ns) - 1))
    return sorted_ns[min(len(sorted_ns) - 1, k)]

def time_call(name, fn, n, wire_s=None):
    """Call timing function, calls fn WARMUP + n times and times the last n.
    A failed call keeps its time: a timeout costs a loop just the same.

    Args:
        name (str): test name
        fn (callable): call to time, returns False or raises when it failed
        n (int): number of timed calls
        wire_s (float): theoretical time on the wire (s)

    Returns:
        Result: the timings
    """
    print(f"  {name} ...", file=sys.stderr, flush=True)
    samples, failures, first_error = [], 0, ""
    for i in range(WARMUP + n):
        error = None
        t0 = time.perf_counter_ns()
        try:
            ok = fn() is not False
        except Exception as e:
            ok, error = False, repr(e)
        dt = time.perf_counter_ns() - t0
        if i < WARMUP:
            continue
        samples.append(dt)
        if not ok:
            failures += 1
            first_error = first_error or error or "returned no data"
    return Result(name, samples, failures, first_error, wire_s)

def print_table(sections):
    """Results table printer, one block per device

    Args:
        sections (list): (title, [Result]) per device
    """
    print()
    print(f"{'test':<42}{'n':>6}{'fail':>6}{'min':>9}{'med':>9}{'p95':>9}"
          f"{'p99':>9}{'max':>9}{'rate Hz':>10}{'wire':>8}")
    print(f"{'':<54}{'(all times in ms)':>36}")
    errors = []
    for title, results in sections:
        print(f"-- {title} " + "-" * (117 - len(title)))
        for r in results:
            if not r.samples_ns:
                print(f"{r.name:<42}  no samples")
                continue
            s = sorted(r.samples_ns)
            ms = [v / 1e6 for v in (s[0], percentile(s, 50), percentile(s, 95),
                                    percentile(s, 99), s[-1])]
            rate = "-"
            if r.rate_from == "p99" and ms[3] > 0:
                rate = f"{1e3 / ms[3]:.0f}"
            elif r.rate_from == "median" and ms[1] > 0:
                rate = f"{1e3 / ms[1]:.1f}m"
            wire = "-" if r.wire_s is None else f"{r.wire_s * 1e3:.2f}"
            print(f"{r.name:<42}{len(s):>6}{r.failures:>6}"
                  + "".join(f"{v:>9.3f}" for v in ms) + f"{rate:>10}{wire:>8}")
            if r.failures:
                errors.append(f"  {r.name}: {r.failures} failed, first: {r.error}")
    print()
    print("rate Hz: max safe loop rate 1 / p99, 'm' = measured rate 1 / median")
    print("wire: theoretical RS485 time (8N1 bytes + 3.5 char frame gaps)")
    if errors:
        print("\nfailures:")
        print("\n".join(errors))

def write_csv(path, sections):
    """Raw sample writer, one row per sample

    Args:
        path (str): csv file path
        sections (list): (title, [Result]) per device
    """
    with open(path, "w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(["device", "test", "index", "ns"])
        for title, results in sections:
            for r in results:
                for i, ns in enumerate(r.samples_ns):
                    writer.writerow([title, r.name, i, ns])
    print(f"raw samples saved to {path}")

# ---------------------------------------------------------------- environment

def _read(path):
    """Small sysfs file reader function

    Returns:
        str: file content, None if it cannot be read
    """
    try:
        with open(path) as f:
            return f.read().strip()
    except OSError:
        return None

def latency_timer(port):
    """FTDI latency timer check function. The default 16 ms holds every reply
    up to 16 ms before Linux gets it, which slows request/reply protocols a lot

    Args:
        port (str): device name, e.g. /dev/rs485

    Returns:
        str: what was found
    """
    if not os.path.exists(port):
        return "not found"
    tty = os.path.basename(os.path.realpath(port))
    value = _read(f"/sys/bus/usb-serial/devices/{tty}/latency_timer")
    if value is None:
        return f"{tty}, no latency timer (not an FTDI usb-serial port)"
    warn = "   <-- set it to 1, see the Readme" if int(value) > 1 else ""
    return f"{tty}, latency_timer {value} ms{warn}"

def print_environment(devices):
    """Environment printer: CPU governor and the latency timer of each port

    Args:
        devices (list): device names being tested
    """
    governor = _read("/sys/devices/system/cpu/cpu0/cpufreq/scaling_governor")
    print(f"CPU governor: {governor or 'unknown'}"
          + ("   (powersave adds jitter, try performance)" if governor == "powersave" else ""))
    for device in devices:
        for port in PORTS.get(device, []):
            print(f"{port:<18} {latency_timer(port)}")
    print()

# ---------------------------------------------------------------- RS485 wire time

def modbus_wire_s(request_bytes, reply_bytes, baud):
    """Modbus RTU wire time function: 10 bits per byte (8N1) plus the 3.5
    character silence that ends each of the two frames

    Args:
        request_bytes (int): request frame size
        reply_bytes (int): reply frame size
        baud (int): bus baudrate

    Returns:
        float: time (s)
    """
    return (request_bytes + reply_bytes + 2 * 3.5) * 10 / baud

def read_frame_bytes(count):
    """Read registers (fc 3 / 4) frame sizes: addr fc start(2) count(2) crc(2),
    reply addr fc bytecount data crc(2)

    Returns:
        tuple: (request bytes, reply bytes)
    """
    return 8, 5 + 2 * count

def write_frame_bytes(count):
    """Write multiple registers (fc 16) frame sizes: addr fc start(2) count(2)
    bytecount data crc(2), reply addr fc start(2) count(2) crc(2)

    Returns:
        tuple: (request bytes, reply bytes)
    """
    return 9 + 2 * count, 8

# ---------------------------------------------------------------- simulated hardware

class FakeSerial:
    """Simulated RS485 port for the direct IMU read: answers a read request
    with zeros after the wire time + MOCK_TURNAROUND_S"""

    def __init__(self, port):
        self.port = port
        self.baudrate = 115200  # RSInterface sets it
        self._reply = b""

    def reset_input_buffer(self):
        self._reply = b""

    def write(self, request):
        from hil_interface.drivers.rs_interface import _crc16

        count = int.from_bytes(request[4:6], "big")
        data = bytes([request[0], request[1], 2 * count]) + bytes(2 * count)
        self._reply = data + _crc16(data)

    def read(self, n):
        frames = (8, len(self._reply))
        time.sleep(modbus_wire_s(*frames, self.baudrate) + MOCK_TURNAROUND_S)
        reply, self._reply = self._reply[:n], self._reply[n:]
        return reply

class FakeInstrument:
    """Simulated Modbus device, takes the wire time + MOCK_TURNAROUND_S per transaction"""

    def __init__(self, port, addr, mode=None):
        self.serial = FakeSerial(port)

    def _wait(self, frames):
        time.sleep(modbus_wire_s(*frames, self.serial.baudrate) + MOCK_TURNAROUND_S)

    def read_registers(self, register, count, functioncode=3):
        self._wait(read_frame_bytes(count))
        return [0] * count

    def write_registers(self, register, values):
        self._wait(write_frame_bytes(len(values)))

    def write_register(self, register, value, functioncode=6):
        self._wait((8, 8))

class FakeVESC:
    """Simulated VESC, a measurement takes about 1.5 ms"""

    def __init__(self, serial_port=None, **kwargs):
        self.serial_port = serial_port

    def set_current(self, current):
        time.sleep(0.00005)

    def get_measurements(self):
        time.sleep(0.0015)
        return types.SimpleNamespace(rpm=0.0, v_in=24.0, avg_input_current=0.0)

    def __exit__(self, *args):
        pass

class FakeSensor:
    """Simulated VN-100, a new sample every 5 ms (200 Hz)"""
    PERIOD = 0.005

    def autoConnect(self, port):
        self._t0 = time.perf_counter()
        self._last = -1

    def writeRegister(self, register):
        pass

    def disconnect(self):
        pass

    def getMostRecentMeasurement(self, block):
        k = int((time.perf_counter() - self._t0) / self.PERIOD)
        if k == self._last:
            return None
        self._last = k
        ypr = types.SimpleNamespace(roll=0.0, pitch=0.0, yaw=0.0)
        return types.SimpleNamespace(
            matchesMessage=lambda output: True, attitude=types.SimpleNamespace(ypr=ypr)
        )

def use_mock_hardware():
    """Simulated hardware setup function: fakes the libraries that are not
    installed (the drivers only need them to import), then swaps the hardware
    classes inside the drivers for the simulated ones
    """
    try:
        import serial  # noqa: F401
    except ImportError:
        sys.modules["serial"] = types.SimpleNamespace(PARITY_NONE="N")
    try:
        import minimalmodbus  # noqa: F401
    except ImportError:
        sys.modules["minimalmodbus"] = types.SimpleNamespace(
            MODE_RTU="rtu",
            NoResponseError=type("NoResponseError", (IOError,), {}),
            InvalidResponseError=type("InvalidResponseError", (IOError,), {}),
            Instrument=FakeInstrument,
            _latest_read_times={},
        )
    try:
        from pyvesc import VESC  # noqa: F401  the PyPI pyvesc has no VESC class
    except Exception:
        sys.modules["pyvesc"] = types.SimpleNamespace(VESC=type("VESC", (), {}))
    try:
        import vectornav  # noqa: F401
    except Exception:
        sys.modules["vectornav"] = types.SimpleNamespace(
            Sensor=FakeSensor, Registers=mock.MagicMock()
        )

    from hil_interface.drivers import rs_interface, vesc_interface, vn_interface
    rs_interface.minimalmodbus.Instrument = FakeInstrument
    vesc_interface.VESC = FakeVESC
    vn_interface.Sensor = FakeSensor
    vn_interface.Registers = mock.MagicMock()

# ---------------------------------------------------------------- device benchmarks

def vn_sample_intervals(vn, n):
    """VN-100 sample interval test, the time between new samples of the stream.
    A gap over 1.5 periods counts as a failure (a sample was lost or late)

    Args:
        vn (VNInterface): connected sensor
        n (int): number of intervals

    Returns:
        Result: the intervals
    """
    name = f"vn  sample interval ({vn.vn_rate} Hz stream)"
    print(f"  {name} ...", file=sys.stderr, flush=True)
    period_ns = 1e9 / vn.vn_rate
    samples, failures, first_error = [], 0, ""
    last_stamp, last_t, seen = vn._vn_stamp, None, 0  # the driver sets _vn_stamp per new sample
    deadline = time.time() + 3 * (WARMUP + n) / vn.vn_rate + 1
    while len(samples) < n and time.time() < deadline:
        try:
            vn.vn_read()
        except TimeoutError as e:
            failures += 1
            first_error = first_error or repr(e)
        if vn._vn_stamp != last_stamp:
            now = time.perf_counter_ns()
            last_stamp = vn._vn_stamp
            if last_t is not None and seen > WARMUP:
                samples.append(now - last_t)
                if now - last_t > 1.5 * period_ns:
                    failures += 1
                    first_error = first_error or "gap over 1.5 periods"
            last_t = now
            seen += 1
        time.sleep(VN_POLL_S)
    return Result(name, samples, failures, first_error, rate_from="median")

def bench_vn(n, rate):
    """VN-100 benchmark: vn_read cost and the real stream rate

    Args:
        n (int): samples per test
        rate (int): stream rate (Hz)

    Returns:
        list: Result per test
    """
    from hil_interface.drivers.vn_interface import VNInterface

    vn = VNInterface(rate=rate)
    vn.vn_init()
    try:
        return [
            time_call("vn  vn_read() cost", vn.vn_read, n),
            vn_sample_intervals(vn, n),
        ]
    finally:
        vn.vn_close()

def bench_vesc(n):
    """VESC benchmark: each wheel alone, all 4 one after another and in
    parallel threads, the current command and one full loop cycle. The wheels
    are set to 0 A and stay there

    Args:
        n (int): samples per test

    Returns:
        list: Result per test
    """
    from hil_interface.drivers.vesc_interface import VESCInterface

    wheels = VESCInterface()
    wheels.RW_motor_init()
    pool = futures.ThreadPoolExecutor(max_workers=4, thread_name_prefix="vesc")
    try:
        wheels.current_control(0, 0, 0, 0)
        motors = wheels._motors()
        results = [
            time_call(f"vesc{i} get_measurements()",
                      lambda m=motor: m.get_measurements() is not None, n)
            for i, motor in enumerate(motors, 1)
        ]

        def parallel():
            # 4 separate USB ports, so the 4 replies can be waited for at the same time
            return None not in list(pool.map(lambda m: m.get_measurements(), motors))

        def cycle():
            wheels.current_control(0, 0, 0, 0)
            return None not in wheels.feedback()

        results += [
            time_call("vesc feedback(), 4 in a row", lambda: None not in wheels.feedback(), n),
            time_call("vesc 4 reads in parallel threads", parallel, n),
            time_call("vesc current_control(0, 0, 0, 0)",
                      lambda: wheels.current_control(0, 0, 0, 0), n),
            time_call("vesc cycle: current_control + feedback", cycle, n),
        ]
        return results
    finally:
        pool.shutdown()
        wheels.motor_close()

def bench_rs(n, writes):
    """RS485 benchmark: one transaction of each kind and one full read cycle,
    each next to its theoretical wire time

    Args:
        n (int): samples per test
        writes (bool): also time servo stop commands (they never move an axis)

    Returns:
        list: Result per test
    """
    from hil_interface.drivers.rs_interface import RSInterface

    rs = RSInterface()
    baud = rs.rs_baudrate
    imu_wire = modbus_wire_s(*read_frame_bytes(7), baud)
    enc_wire = modbus_wire_s(*read_frame_bytes(3), baud)
    results = [
        time_call("rs  imu yaw_imu_read()", rs.yaw_imu_read, n, imu_wire),
        # the same read through minimalmodbus, as yaw_imu_read did before
        time_call("rs  imu same read via minimalmodbus",
                  lambda: rs._imu.read_registers(0x39, 7, functioncode=3), n, imu_wire),
    ]
    for num in (1, 2, 3, 4):
        # the same register read servo_encoder_read does, but it raises
        # instead of giving None, so a missing servo shows its error
        servo = rs._servo(num)
        results.append(time_call(
            f"rs  servo{num} encoder read",
            lambda s=servo: s.read_registers(0x31, 3, functioncode=4), n, enc_wire,
        ))

    def cycle():
        positions = rs.servo_position_read()
        rs.yaw_imu_read()
        return None not in positions

    results.append(time_call("rs  cycle: 4 encoders + imu", cycle, n, 4 * enc_wire + imu_wire))
    if writes:
        write_wire = modbus_wire_s(*write_frame_bytes(4), baud)
        for num in (1, 2, 3, 4):
            results.append(time_call(
                f"rs  servo{num} stop command write",
                lambda num=num: rs.servo_stop_relative_axis(num), n, write_wire,
            ))
    return results

def sleep_lateness(name, period_s, n):
    """time.sleep accuracy test, how late each sleep wakes up

    Args:
        name (str): test name
        period_s (float): sleep time (s)
        n (int): number of sleeps

    Returns:
        Result: lateness per sleep
    """
    print(f"  {name} ...", file=sys.stderr, flush=True)
    period_ns = int(period_s * 1e9)
    samples = []
    for i in range(WARMUP + n):
        t0 = time.perf_counter_ns()
        time.sleep(period_s)
        if i >= WARMUP:
            samples.append(time.perf_counter_ns() - t0 - period_ns)
    return Result(name, samples, rate_from=None)

def run_fifo(fn, priority):
    """SCHED_FIFO runner function, runs fn on a thread with real-time priority

    Args:
        fn (callable): work to run
        priority (int): SCHED_FIFO priority 1-99

    Returns:
        object: what fn returned, None without permission
    """
    out = {}

    def target():
        try:
            os.sched_setscheduler(0, os.SCHED_FIFO, os.sched_param(priority))
        except PermissionError:
            print("  SCHED_FIFO skipped: needs root or CAP_SYS_NICE", file=sys.stderr)
            return
        out["value"] = fn()

    thread = threading.Thread(target=target, name="fifo_bench")
    thread.start()
    thread.join()
    return out.get("value")

def bench_sleep(n, rt_priority):
    """OS sleep benchmark, sets the floor for how exact a rate loop can be

    Args:
        n (int): sleeps per test
        rt_priority (int): SCHED_FIFO priority for the second run, 0 to skip it

    Returns:
        list: Result per test
    """
    results = []
    for period_ms in (5, 10):
        results.append(sleep_lateness(f"sleep {period_ms} ms, lateness", period_ms / 1000, n))
    if rt_priority:
        for period_ms in (5, 10):
            name = f"sleep {period_ms} ms, lateness, SCHED_FIFO {rt_priority}"
            result = run_fifo(lambda p=period_ms, name=name: sleep_lateness(name, p / 1000, n),
                              rt_priority)
            if result is None:
                break
            results.append(result)
    return results

# ---------------------------------------------------------------- main

def main():
    parser = argparse.ArgumentParser(description="driver timing benchmark")
    parser.add_argument("--device", choices=["vn", "vesc", "rs", "sleep", "all"], default="all")
    parser.add_argument("-n", type=int, default=1000, help="samples per test")
    parser.add_argument("--writes", action="store_true",
                        help="also time servo stop commands on the RS485 bus")
    parser.add_argument("--concurrent", action="store_true",
                        help="run vn, vesc and rs at the same time, shows if they slow each other down")
    parser.add_argument("--mock", action="store_true", help="simulated hardware")
    parser.add_argument("--vn-rate", type=int, default=200, help="VN-100 stream rate (Hz)")
    parser.add_argument("--rt-priority", type=int, default=50,
                        help="SCHED_FIFO priority for the sleep test, 0 to skip")
    parser.add_argument("--csv", help="save every sample to this csv file")
    args = parser.parse_args()

    devices = ["vn", "vesc", "rs", "sleep"] if args.device == "all" else [args.device]
    benches = {
        "vn": lambda: bench_vn(args.n, args.vn_rate),
        "vesc": lambda: bench_vesc(args.n),
        "rs": lambda: bench_rs(args.n, args.writes),
        "sleep": lambda: bench_sleep(args.n, args.rt_priority),
    }

    if args.mock:
        use_mock_hardware()
        print("MOCK hardware, the numbers are simulated\n")
    else:
        print_environment(devices)

    def run(device):
        print(f"{device}:", file=sys.stderr, flush=True)
        try:
            return device, benches[device]()
        except Exception as e:
            # a device that is not plugged in must not stop the others
            print(f"  {device} failed: {e!r}", file=sys.stderr, flush=True)
            return device, []

    if args.concurrent:
        # sleep is left out, it only measures the OS
        hardware = [d for d in devices if d != "sleep"]
        with futures.ThreadPoolExecutor(max_workers=len(hardware)) as pool:
            sections = list(pool.map(run, hardware))
        sections = [(f"{device} (concurrent)", results) for device, results in sections]
    else:
        sections = [run(device) for device in devices]

    print_table(sections)
    if args.csv:
        write_csv(args.csv, sections)

if __name__ == "__main__":
    main()
