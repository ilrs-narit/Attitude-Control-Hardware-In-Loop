"""Hardware node of the hardware-in-the-loop rig over gRPC.

Reads the VN-100, the HWT101, the 4 mass servos and the 4 reaction wheel VESCs,
publishes them at 200 Hz as server streams, and takes unary commands for the
masses and the wheel torques. Run it from interface_package/:

    python -m hil_interface.nodes.hardware
    python -m hil_interface.nodes.hardware --no-rs485   # no RS485 bus: VN-100 yaw, no masses

Threads:
    bus thread (bus_callback)        the RS485 bus: HWT101 + servos, as fast as the bus allows
    VESC thread (rw_callback)        the 4 VESC USB ports, 200 Hz
    publish timer (timer_callback)   the VN-100, then publishes all topics, 200 Hz
    gRPC workers                     one per open stream or unary call

Each device has one owner thread. A gRPC command never uses a device itself:
it queues the driver call, the owner thread runs it on its next turn, and the
gRPC worker waits for the result (see InterfaceNode.wait_command).
"""

import argparse
import math
import queue
import time
from concurrent import futures

import grpc

from ..drivers.rs485 import MAX_ACC, MAX_DIST_M, MAX_SPEED, BUS_ERRORS, RefusedError, RSInterface
from ..drivers.vesc import VESCInterface
from ..drivers.vn100 import VNInterface
from ..grpc_gen import hardware_pb2, hardware_pb2_grpc
from ..common import Timer, Topic, euler_to_quaternion, serve

GRPC_PORT = 50051
# each open stream holds one worker: the RW control node 2, the AMB node 2 and
# the UI 3 make 7, the rest is for the unary commands (torques at 200 Hz)
GRPC_WORKERS = 32
PUBLISH_PERIOD = 0.005  # s, 200 Hz
# s without a new HWT101 reading before the node stops. Not 0.1: on the shared
# bus a read now and then fails (a late servo frame, 50 ms reply timeout), a
# turn with mass commands too went past 0.1 s on the rig and stopped the node
IMU_TIMEOUT = 0.5
COMMAND_TIMEOUT = 0.5  # s a mass or torque command waits for its thread to take it
MAX_MASS_POSITION = 0.495  # m from encoder zero, same upper rail bound as AMB
DEFAULT_SPEED = MAX_SPEED  # motor rpm when a mass command has no speed, 3000
MAX_TORQUE_NM = 0.05  # reaction wheel torque limit, about 5.4 A at Km 0.00925
MASS_WATCHDOG = 0.5  # s between AMB heartbeats
TORQUE_WATCHDOG = 0.2  # s a non-zero torque is held without a new torque command, then 0 Nm
ZERO_YAW_QUIET = 0.5  # s without a torque command before ZeroYaw is allowed, RW control sends at 50 Hz
MOTOR_IDS = (1, 2, 3, 4)  # the 4 servos and the 4 reaction wheels


class InterfaceNode:
    """Owns the hardware, the reader threads and the 3 topics.

    Opens every device and starts the threads in __init__, close stops them
    and leaves the hardware safe (wheels at 0 A).

    Sections, one per device, public methods first:
        life cycle      is_alive, close
        RS485 bus       bus thread: HWT101 + servos, their command queue
        VESCs           VESC thread: reaction wheels, their command queue
        publish timer   VN-100 and the 3 topics
        command queue   the queue both device threads run, see wait_command
    """

    def __init__(self, rs485=True):
        """Opens the devices and starts the bus thread, the VESC thread and the
        publish timer

        Args:
            rs485 (bool): False runs without the RS485 bus, to test the wheels
                before it is there: yaw and z rate come from the VN-100 (yaw 0
                where the rig points at start), the mass positions are NaN, the mass commands are
                refused, and there is no bus thread

        Raises:
            Exception: a device did not open or the HWT101 did not answer, the
                devices already opened are closed again
        """
        self.vn = VNInterface()
        self.rs = RSInterface() if rs485 else None
        self.rw = VESCInterface()

        self.vn.vn_init()
        self.rw.RW_motor_init()
        try:
            # first reading now, so timer_callback always has one
            self.imu = self._read_imu() if rs485 else None
            # the VN-100 yaw is a compass heading, Hover would turn the rig to
            # north: its yaw at start is 0, like the HWT101
            self.vn_yaw_zero = None if rs485 else self.vn.vn_read()[2]
        except Exception:
            # the VESC heartbeat threads are not daemon threads: left open,
            # python never exits after this error
            self.rw.motor_close()
            self.vn.vn_close()
            raise

        # newest readings, each replaced as a whole by its reader thread, so the
        # publish timer never sees half of an update
        self.mass = ([math.nan] * 4, time.time_ns())  # (m per servo, stamp ns), NaN: no answer yet
        self.next_servo = 1
        self.rw_tele = ([None] * 4, time.time_ns())  # (feedback per VESC, stamp ns), None: no answer yet
        # (time.monotonic the VESCs took the last torque command, any wheel not 0),
        # only the VESC thread uses it, see _torque_watchdog
        self.torque_held = (time.monotonic(), False)
        # time.monotonic of the last torque command, None: none yet, read by ZeroYaw
        self.last_torque_at = None
        # rad, the sensor yaw published as 0 (ZeroYaw), on top of vn_yaw_zero
        # without the bus. sensor_yaw: the newest yaw before it, for ZeroYaw
        self.yaw_offset = 0.0
        self.sensor_yaw = self.imu[1] if rs485 else 0.0

        # (future, driver method name, args) per command, run by the owner thread
        self.mass_lease = None
        self.mass_lease_expired = False
        self.mass_commands = queue.Queue()  # RSInterface, bus thread
        self.rw_commands = queue.Queue()  # VESCInterface, VESC thread

        self.closed = False
        self.seq = 0  # +1 per publish, the same for every topic
        self.attitude_topic = Topic()
        self.massdist_topic = Topic()
        self.rwtele_topic = Topic()

        # one thread per bus: the RS485 bus (HWT101 + servos) and the 4 VESC
        # USB ports each have their own reader, the publish timer never waits for them
        self.rw_timer = Timer(PUBLISH_PERIOD, self.rw_callback)  # 4 VESCs in about 3 ms
        self.timer = Timer(PUBLISH_PERIOD, self.timer_callback)
        self.timers = [self.rw_timer, self.timer]
        if rs485:
            self.bus_timer = Timer(0.0, self.bus_callback)
            self.timers.append(self.bus_timer)
        for timer in self.timers:
            timer.start()

    # ---- life cycle ----

    def is_alive(self):
        """
        Returns:
            bool: all threads run, False once one stopped on an error
        """
        return all(timer.is_alive() for timer in self.timers)

    def close(self):
        """Stops the threads, sets the wheels to 0 A and closes the devices"""
        if self.closed:
            return
        self.closed = True
        for timer in self.timers:
            timer.cancel()
        self.rw_timer.thread.join(timeout=2.0)
        try:
            self.rw.motor_close()  # cut torque before waiting for a slow mass bus
        finally:
            for timer in self.timers:
                if timer is not self.rw_timer:
                    timer.thread.join(timeout=2.0)
            if self.rs is not None:
                if self.bus_timer.is_alive():
                    print("mass shutdown failed: bus thread is still using the port", flush=True)
                else:
                    self._stop_masses()
                    try:
                        self.rs.close()
                    except Exception as error:
                        print(f"bus close failed: {error!r}", flush=True)
            self.vn.vn_close()

    # ---- RS485 bus: HWT101 + servos, bus thread ----

    def bus_callback(self):
        """One turn on the RS485 bus: the queued mass commands, the HWT101,
        then the next servo. The only place that uses self.rs."""
        self._mass_watchdog()
        self._send_commands(self.mass_commands, self.rs, (*BUS_ERRORS, ValueError), self._check_mass_move)
        try:
            self.imu = self._read_imu()
        except BUS_ERRORS:
            pass  # one bad reply, timer_callback stops the node if it lasts IMU_TIMEOUT

        position = self.rs.servo_position_read_axis(self.next_servo)  # None: no answer
        positions = list(self.mass[0])
        positions[self.next_servo - 1] = math.nan if position is None else position
        self.mass = (positions, time.time_ns())
        self.next_servo = self.next_servo % 4 + 1

    def _stop_masses(self):
        """Best-effort stop of every axis; caller owns the bus."""
        for motor_id in MOTOR_IDS:
            for method in (self.rs.servo_stop_relative_axis, self.rs.servo_stop_abs_axis):
                try:
                    method(motor_id, 0)
                except Exception as error:
                    print(f"mass {motor_id} stop failed: {error!r}", flush=True)

    def _mass_watchdog(self):
        if self.mass_lease is not None and time.monotonic() - self.mass_lease > MASS_WATCHDOG:
            self.mass_lease, self.mass_lease_expired = None, True
            self._stop_masses()

    def _check_mass_move(self, method, args):
        """Validate the endpoint on the bus owner, after earlier queued moves."""
        if method == "mass_keepalive":
            self.mass_lease, self.mass_lease_expired = time.monotonic(), False
            return False
        if method == "mass_release":
            self.mass_lease, self.mass_lease_expired = None, False
            return False
        self._mass_watchdog()
        if self.mass_lease_expired and method in ("servo_move_abs_axis", "servo_move_relative_axis", "servo_go_home"):
            raise RefusedError("mass lease expired; send a keepalive or stop all before moving")
        if method not in ("servo_move_abs_axis", "servo_move_relative_axis"):
            return
        motor_id, distance, *_ = args
        endpoint = distance
        if method == "servo_move_relative_axis":
            position = self.rs.servo_position_read_axis(motor_id)
            if position is None or not math.isfinite(position):
                raise BUS_ERRORS[0](f"no fresh position from servo {motor_id}")
            endpoint += position
        if not 0.0 <= endpoint <= MAX_MASS_POSITION:
            raise ValueError(f"mass {motor_id} endpoint {endpoint} m, expected 0-{MAX_MASS_POSITION}")
        if method == "servo_move_relative_axis":
            # Send the checked endpoint so motion between read and write cannot move it past the rail.
            self.rs.servo_move_abs_axis(motor_id, endpoint, *args[2:])
            return False

    def queue_mass_command(self, method, *args):
        """Queues one RSInterface servo call for the bus thread, without waiting.
        Safe to call from any thread.

        Args:
            method (str): RSInterface method, like "servo_move_abs_axis"
            *args: its arguments

        Returns:
            concurrent.futures.Future: for wait_command
        """
        return self._queue(self.mass_commands, method, args)

    def _read_imu(self):
        """HWT101 reader function, in the frame of the VN-100 roll and pitch

        The HWT101 counts about z up, the VN-100 body frame has z down (NED):
        on the rig the HWT101 z rate was -1.00 x the VN-100 one (2026-11-02),
        and mixing the two made the RW yaw loop push away from its goal. So
        both signs are flipped here, the attitude stream has one frame.

        Returns:
            tuple: (z rate rad/s, yaw rad, time.monotonic of the reading)
        """
        yaw_rate_deg, yaw_deg = self.rs.yaw_imu_read()  # deg/s, deg, z up
        return -math.radians(yaw_rate_deg), -math.radians(yaw_deg), time.monotonic()

    # ---- VESCs: reaction wheels, VESC thread ----

    def rw_callback(self):
        """The queued torque commands, the torque watchdog, then one read of
        the 4 VESCs. The only place that uses self.rw, it never sends a
        current on its own, only the watchdog's 0 Nm."""
        for method, args in self._send_commands(self.rw_commands, self.rw):
            if method == "torque_control":
                self.torque_held = (time.monotonic(), any(args))
                self.last_torque_at = self.torque_held[0]
        self._torque_watchdog()
        stamp, nonzero = self.torque_held
        # Reads share one budget, rather than four independent 0.5 s waits.
        deadline = min(time.monotonic() + 0.08, stamp + TORQUE_WATCHDOG) if nonzero else time.monotonic() + 0.08
        self.rw_tele = (self.rw.feedback(deadline=deadline), time.time_ns())
        self._torque_watchdog()

    def _torque_watchdog(self):
        """0 Nm once when a non-zero torque got no new torque command for
        TORQUE_WATCHDOG s, so a client that crashed or hangs does not leave the
        wheels spinning up. VESC thread only."""
        stamp, nonzero = self.torque_held
        if nonzero and time.monotonic() - stamp > TORQUE_WATCHDOG:
            self.rw.torque_control(0.0, 0.0, 0.0, 0.0)
            self.torque_held = (stamp, False)

    def queue_rw_command(self, method, *args):
        """Queues one VESCInterface call for the VESC thread, without waiting.
        Safe to call from any thread.

        Args:
            method (str): VESCInterface method, like "torque_control"
            *args: its arguments

        Returns:
            concurrent.futures.Future: for wait_command
        """
        return self._queue(self.rw_commands, method, args)

    def rw_command(self, method, *args, timeout=COMMAND_TIMEOUT):
        """One VESCInterface call on the VESC thread, waits for it, see
        queue_rw_command and wait_command"""
        return self.wait_command(self.queue_rw_command(method, *args), timeout)

    def zero_yaw(self):
        """Makes the yaw of now 0 in the attitude stream, see ZeroYaw

        Returns:
            float: rad, the sensor yaw now published as 0

        Raises:
            RuntimeError: a torque command came in the last ZERO_YAW_QUIET s
        """
        last = self.last_torque_at
        if last is not None and time.monotonic() - last < ZERO_YAW_QUIET:
            raise RuntimeError("the wheels get torque commands: stop RW control before zeroing yaw")
        self.yaw_offset = self.sensor_yaw  # one float, the publish timer reads it whole
        return math.remainder(self.yaw_offset, math.tau)

    # ---- publish timer ----

    def timer_callback(self):
        """Reads the VN-100 and publishes the newest attitude, mass distance
        and reaction wheel telemetry, all with the same seq

        Raises:
            TimeoutError: no HWT101 reading for IMU_TIMEOUT s, stops the node
                instead of publishing old yaw
        """
        stamp_ns = time.time_ns()
        roll, pitch, vn_yaw = self.vn.vn_read()  # rad, yaw comes from the HWT101
        stamp_ns = min(stamp_ns, self.vn.sample_stamp_ns)
        x_rate, y_rate, vn_z_rate = self.vn.vn_read_rate()  # rad/s
        if self.rs is None:
            # no RS485 bus, see __init__, yaw within +-pi from the start heading
            yaw, z_rate = math.remainder(vn_yaw - self.vn_yaw_zero, math.tau), vn_z_rate
        else:
            z_rate, yaw, imu_time = self.imu
            imu_age = max(0.0, time.monotonic() - imu_time)
            if imu_age > IMU_TIMEOUT:
                raise TimeoutError(f"no HWT101 reading for {IMU_TIMEOUT} s, check the RS485 bus")
            stamp_ns = min(stamp_ns, time.time_ns() - round(imu_age * 1e9))
        self.sensor_yaw = yaw
        yaw = math.remainder(yaw - self.yaw_offset, math.tau)
        positions, mass_stamp_ns = self.mass
        rw_feedback, rw_stamp_ns = self.rw_tele
        self.seq += 1
        q = euler_to_quaternion(roll, pitch, yaw)

        attitude = hardware_pb2.Attitude(
            roll=roll,
            pitch=pitch,
            yaw=yaw,
            x_rate=x_rate,
            y_rate=y_rate,
            z_rate=z_rate,  # same sensor as yaw
            q_w=q.w,
            q_x=q.x,
            q_y=q.y,
            q_z=q.z,
        )
        self._publish(self.attitude_topic, attitude, stamp_ns)

        massdist = hardware_pb2.MassDistance(
            dist_one=positions[0],
            dist_two=positions[1],
            dist_three=positions[2],
            dist_four=positions[3],
        )
        self._publish(self.massdist_topic, massdist, mass_stamp_ns)  # newest servo reading

        rwtele = hardware_pb2.RWTele(
            motors=[self._rw_motor_msg(motor_id, rw_feedback[motor_id - 1]) for motor_id in MOTOR_IDS]
        )
        self._publish(self.rwtele_topic, rwtele, rw_stamp_ns)  # newest VESC reading

    def _publish(self, topic, msg, stamp_ns):
        """Fills the header of msg and publishes it

        Args:
            topic (Topic): where to publish
            msg: protobuf message with a header
            stamp_ns (int): time.time_ns when the hardware was read
        """
        msg.header.stamp.FromNanoseconds(stamp_ns)
        msg.header.seq = self.seq
        topic.publish(msg)

    @staticmethod
    def _rw_motor_msg(motor_id, feedback):
        """One RWMotor message from one entry of VESCInterface.feedback

        Args:
            motor_id (int): 1-4
            feedback (dict): {"rpm", "watt", "v_in", "torque"}, None if the VESC did not answer

        Returns:
            hardware_pb2.RWMotor: NaN values if the VESC did not answer
        """
        if feedback is None:
            return hardware_pb2.RWMotor(motor_id=motor_id, rpm=math.nan, power=math.nan, vin=math.nan,
                                        torque=math.nan)
        return hardware_pb2.RWMotor(
            motor_id=motor_id,
            rpm=feedback["rpm"],
            power=feedback["watt"],
            vin=feedback["v_in"],
            torque=feedback["torque"],
        )

    # ---- command queue, shared by the bus and the VESC thread ----

    @staticmethod
    def wait_command(future, timeout=COMMAND_TIMEOUT):
        """Waits for one queued mass or torque command

        Args:
            future (concurrent.futures.Future): from queue_mass_command or queue_rw_command
            timeout (float): s to wait for the owner thread to take the command

        Returns:
            int: time.time_ns when the device took the command

        Raises:
            TimeoutError: its thread did not take it within timeout s, nothing was sent
            NoResponseError: the servo did not answer
            InvalidResponseError: the reply is short or broken, or the servo refused
            Exception: the VESC error, that also stopped the VESC thread
        """
        try:
            return future.result(timeout)
        except futures.TimeoutError:
            if future.cancel():
                raise TimeoutError(f"the device thread did not take the command in {timeout} s") from None
            return future.result()  # already being sent, the device timeout ends it

    @staticmethod
    def _queue(commands, method, args):
        """Puts one call in commands

        Returns:
            concurrent.futures.Future: for wait_command
        """
        future = futures.Future()
        commands.put((future, method, args))
        return future

    @staticmethod
    def _send_commands(commands, device, recoverable=(), check=None):
        """Runs every queued call on device, only from the thread that owns it

        Args:
            commands (queue.Queue): (future, method name, args) per call
            device: self.rs (bus thread) or self.rw (VESC thread)
            recoverable (tuple): errors that only fail that call, any other
                error also stops the thread, like a failed read does
            check (callable): owner-thread validation; False means it handled the call

        Returns:
            list: (method name, args) of every call the device took
        """
        sent = []
        while True:
            try:
                future, method, args = commands.get_nowait()
            except queue.Empty:
                return sent
            if not future.set_running_or_notify_cancel():
                continue  # the caller stopped waiting, a late command would surprise it
            try:
                if check is None or check(method, args) is not False:
                    getattr(device, method)(*args)
            except recoverable as error:
                future.set_exception(error)  # one bad reply, the caller hears about it
            except BaseException as error:
                future.set_exception(error)
                raise
            else:
                sent.append((method, args))
                future.set_result(time.time_ns())


class HardwareServicer(hardware_pb2_grpc.HardwareServiceServicer):
    """The gRPC service of the node, see proto/hardware.proto.

    Sections, in the order of the proto, RPCs first, their helpers after:
        streams                   SubscribeAttitude, SubscribeMassDist, SubscribeRWTele
        mass commands             SetMassPosition, SetMassRelative, MassGoHome, MassStop
        reaction wheel commands   SetRWTorque
        attitude frame            ZeroYaw

    Out of range command values are refused with INVALID_ARGUMENT instead of
    clamped like the drivers do, so the client knows what the hardware does.
    A device that does not answer gives UNAVAILABLE.
    """

    def __init__(self, node):
        """
        Args:
            node (InterfaceNode): the running node
        """
        self.node = node

    # ---- streams ----

    def SubscribeAttitude(self, request, context):
        """Server stream: Attitude at 200 Hz"""
        yield from self._stream(self.node.attitude_topic, context)

    def SubscribeMassDist(self, request, context):
        """Server stream: MassDistance at 200 Hz"""
        yield from self._stream(self.node.massdist_topic, context)

    def SubscribeRWTele(self, request, context):
        """Server stream: RWTele at 200 Hz"""
        yield from self._stream(self.node.rwtele_topic, context)

    def _stream(self, topic, context):
        """One message per publish from topic until the client leaves

        Args:
            topic (Topic): what to stream
            context (grpc.ServicerContext): the call

        Yields:
            the messages of topic, none skipped while the client keeps up
        """
        seq = 0
        while context.is_active():
            msg = topic.wait_next(seq)
            if msg is None:
                continue  # timeout, check the client is still there
            seq = msg.header.seq
            yield msg

    # ---- mass commands ----

    def SetMassPosition(self, request, context):
        """Unary: one mass to a position from the zero point"""
        args = self._move_args(request, "position", context)
        return self._run_mass_commands(context, [("servo_move_abs_axis", *args)], "moved")

    def SetMassRelative(self, request, context):
        """Unary: one mass by a distance from where it is now"""
        args = self._move_args(request, "distance", context)
        return self._run_mass_commands(context, [("servo_move_relative_axis", *args)], "moved")

    def MassGoHome(self, request, context):
        """Unary: all 4 masses to their home position, in one bus turn"""
        calls = [("servo_go_home", motor_id) for motor_id in MOTOR_IDS]
        return self._run_mass_commands(context, calls, "went home")

    def MassKeepalive(self, request, context):
        """Enable or renew the automatic mass-control lease."""
        return self._run_mass_commands(context, [("mass_keepalive", 0)], "renewed")

    def MassStop(self, request, context):
        """Unary: stops one mass, or all 4 when motor_id is 0.

        The node does not know which move a servo is doing (after a go home
        nobody does), so it sends both the relative and the absolute stop.
        """
        if request.motor_id not in (0, *MOTOR_IDS):
            context.abort(grpc.StatusCode.INVALID_ARGUMENT, f"motor_id {request.motor_id}, expected 1-4 or 0 for all")
        if request.acc > MAX_ACC:
            context.abort(grpc.StatusCode.INVALID_ARGUMENT, f"acc {request.acc}, expected 0-{MAX_ACC}")
        motor_ids = (request.motor_id,) if request.motor_id else MOTOR_IDS
        calls = [("mass_release", 0)] if request.motor_id == 0 else []
        calls += [
            (method, motor_id, request.acc)  # acc 0: stops at once, like the driver
            for motor_id in motor_ids
            for method in ("servo_stop_relative_axis", "servo_stop_abs_axis")
        ]
        return self._run_mass_commands(context, calls, "stopped")

    @staticmethod
    def _move_args(request, dist_field, context):
        """Checks a move command

        Args:
            request: MassPositionCommand or MassRelativeCommand
            dist_field (str): "position" or "distance"
            context (grpc.ServicerContext): aborted with INVALID_ARGUMENT on a bad value

        Returns:
            tuple: (motor_id, dist, speed, acc) for the RSInterface move
        """
        if request.motor_id not in MOTOR_IDS:
            context.abort(grpc.StatusCode.INVALID_ARGUMENT, f"motor_id {request.motor_id}, expected 1-4")
        dist = getattr(request, dist_field)
        speed = request.speed or DEFAULT_SPEED  # proto3 sends 0 when the field is not set
        acc = request.acc or MAX_ACC
        if dist_field == "position" and not 0 <= dist <= MAX_MASS_POSITION:
            context.abort(grpc.StatusCode.INVALID_ARGUMENT, f"position {dist} m, expected 0-{MAX_MASS_POSITION}")
        if not abs(dist) <= MAX_DIST_M:  # also catches NaN
            context.abort(grpc.StatusCode.INVALID_ARGUMENT, f"{dist_field} {dist} m, expected +-{MAX_DIST_M}")
        if speed > MAX_SPEED:
            context.abort(grpc.StatusCode.INVALID_ARGUMENT, f"speed {speed}, expected 0-{MAX_SPEED}")
        if acc > MAX_ACC:
            context.abort(grpc.StatusCode.INVALID_ARGUMENT, f"acc {acc}, expected 0-{MAX_ACC}")
        return request.motor_id, dist, speed, acc

    def _run_mass_commands(self, context, calls, done):
        """Runs mass commands on the bus thread, queued together so it sends
        them in one turn. A servo that does not answer does not stop the others.

        Args:
            context (grpc.ServicerContext): aborted with FAILED_PRECONDITION when
                every failed servo refused (still moving), UNAVAILABLE on another error
            calls (list): (RSInterface method, motor_id, *args) per command
            done (str): what the others did, for the error, like "went home"

        Returns:
            hardware_pb2.MassCommandReply: stamped when the last command was taken
        """
        if self.node.rs is None:
            context.abort(grpc.StatusCode.UNAVAILABLE, "the node runs without the RS485 bus (--no-rs485)")
        pending = [(call[1], self.node.queue_mass_command(*call)) for call in calls]
        failed, refused_only = [], True
        for motor_id, future in pending:
            try:
                stamp_ns = self.node.wait_command(future)
            except TimeoutError as error:
                for _, other in pending:
                    other.cancel()  # the bus thread is stuck, none of them may go late
                context.abort(grpc.StatusCode.UNAVAILABLE, str(error))
            except ValueError as error:
                context.abort(grpc.StatusCode.INVALID_ARGUMENT, str(error))
            except BUS_ERRORS as error:
                last_error = error
                refused_only = refused_only and isinstance(error, RefusedError)
                if motor_id not in failed:
                    failed.append(motor_id)
        if failed:
            others = "" if len({call[1] for call in calls}) == 1 else f", the others {done}"
            code = grpc.StatusCode.FAILED_PRECONDITION if refused_only else grpc.StatusCode.UNAVAILABLE
            context.abort(code, f"servo {failed} failed ({last_error}){others}")

        reply = hardware_pb2.MassCommandReply()
        reply.stamp.FromNanoseconds(stamp_ns)
        return reply

    # ---- reaction wheel commands ----

    def SetRWTorque(self, request, context):
        """Unary: torque of the 4 reaction wheels, sent by the VESC thread on
        its next tick and held until the next command, at most TORQUE_WATCHDOG
        s: then the wheels get 0 Nm. Send again faster than that to keep it.

        A torque over MAX_TORQUE_NM, or NaN, refuses the whole command, none
        of the 4 is sent.
        """
        torques = [request.torque_motor1, request.torque_motor2, request.torque_motor3, request.torque_motor4]
        for motor_id, torque in zip(MOTOR_IDS, torques):
            if not abs(torque) <= MAX_TORQUE_NM:  # also catches NaN
                context.abort(grpc.StatusCode.INVALID_ARGUMENT,
                              f"torque_motor{motor_id} {torque} Nm, expected +-{MAX_TORQUE_NM}")

        try:
            stamp_ns = self.node.rw_command("torque_control", *torques)
        except TimeoutError as error:
            context.abort(grpc.StatusCode.UNAVAILABLE, str(error))
        except Exception as error:
            context.abort(grpc.StatusCode.UNAVAILABLE, f"VESC: {error!r}")

        reply = hardware_pb2.RWTorqueReply()
        reply.stamp.FromNanoseconds(stamp_ns)
        return reply

    # ---- attitude frame ----

    def ZeroYaw(self, request, context):
        """Unary: the yaw of now becomes 0, FAILED_PRECONDITION while the
        wheels get torque commands, see InterfaceNode.zero_yaw"""
        try:
            offset = self.node.zero_yaw()
        except RuntimeError as error:
            context.abort(grpc.StatusCode.FAILED_PRECONDITION, str(error))
        print(f"yaw zeroed: sensor yaw {math.degrees(offset):.2f} deg is now 0")
        return hardware_pb2.ZeroYawReply(offset=offset)


def main():
    """Runs the node and the gRPC server until Ctrl+C or a thread stops"""
    parser = argparse.ArgumentParser(description="hardware node of the HIL rig")
    parser.add_argument("--no-rs485", action="store_true",
                        help="run without the RS485 bus: VN-100 yaw, no mass positions or commands")
    args = parser.parse_args()
    node = InterfaceNode(rs485=not args.no_rs485)
    if args.no_rs485:
        print("no RS485 bus: yaw and z rate from the VN-100, mass commands refused")

    servicer = HardwareServicer(node)
    servers = serve(lambda server: hardware_pb2_grpc.add_HardwareServiceServicer_to_server(servicer, server), GRPC_PORT, workers=GRPC_WORKERS)
    print(f"gRPC on port {GRPC_PORT}, Ctrl+C to stop")

    try:
        while node.is_alive():
            time.sleep(1)
    except KeyboardInterrupt:
        print("Shutting down")
    finally:
        for server in servers:
            server.stop(0.5)
        node.close()


if __name__ == "__main__":
    main()
