"""Hardware node of the hardware-in-the-loop rig over gRPC.

Reads the VN-100, the HWT101, the 4 mass servos and the 4 reaction wheel VESCs,
publishes them at 200 Hz as server streams, and takes unary commands for the
masses and the wheel torques. Run it from interface_package/:

    python -m hil_interface.Hardware_node

Threads:
    bus thread (bus_callback)        the RS485 bus: HWT101 + servos, as fast as the bus allows
    VESC thread (rw_callback)        the 4 VESC USB ports, 200 Hz
    publish timer (timer_callback)   the VN-100, then publishes all topics, 200 Hz
    gRPC workers                     one per open stream or unary call

Each device has one owner thread. A gRPC command never uses a device itself:
it queues the driver call, the owner thread runs it on its next turn, and the
gRPC worker waits for the result (see InterfaceNode.wait_command).
"""

import math
import queue
import threading
import time
from concurrent import futures

import grpc
import quaternion

from .drivers.rs_interface import MAX_ACC, MAX_DIST_M, MAX_SPEED, MODBUS_ERRORS, RSInterface
from .drivers.vesc_interface import VESCInterface
from .drivers.vn_interface import VNInterface
from .grpc_gen import hardware_pb2, hardware_pb2_grpc

GRPC_PORT = 50051
PUBLISH_PERIOD = 0.005  # s, 200 Hz
IMU_TIMEOUT = 0.1  # s without a new HWT101 reading before the node stops
COMMAND_TIMEOUT = 0.5  # s a mass or torque command waits for its thread to take it
DEFAULT_SPEED = MAX_SPEED  # motor rpm when a mass command has no speed, 3000
MAX_TORQUE_NM = 0.05  # reaction wheel torque limit, about 5.4 A at Km 0.00925
MOTOR_IDS = (1, 2, 3, 4)  # the 4 servos and the 4 reaction wheels


class Timer:
    """Calls callback every timer_period_sec in its own daemon thread.

    The period is kept from the start time, so it does not drift. A callback
    longer than the period is not caught up: the next one runs at once. An
    error in the callback stops the timer and is kept in error.
    """

    def __init__(self, timer_period_sec, callback):
        """
        Args:
            timer_period_sec (float): period (s), 0 runs the callback again at once
            callback (callable): called with no arguments
        """
        self.timer_period = timer_period_sec
        self.callback = callback
        self.is_running = False
        self.thread = None
        self.error = None  # the exception that stopped the timer

    def start(self):
        """Starts the timer thread"""
        self.is_running = True
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()

    def _run(self):
        """Timer thread loop"""
        next_time = time.perf_counter()
        while self.is_running:
            try:
                self.callback()
            except Exception as error:
                self.error = error
                print(f"timer stopped by {error!r}")
                return

            next_time += self.timer_period
            sleep_time = next_time - time.perf_counter()
            if sleep_time > 0:
                time.sleep(sleep_time)
            else:
                next_time = time.perf_counter()  # late, start the period again from now

    def is_alive(self):
        """
        Returns:
            bool: the timer thread runs
        """
        return self.thread is not None and self.thread.is_alive()

    def cancel(self):
        """Stops the timer after the callback that runs now"""
        self.is_running = False


class Topic:
    """Newest message of one topic, like a ROS topic with depth 1.

    The publish timer publishes, every gRPC stream waits for the next message.
    The message must have header.seq, that is how a new one is found.
    """

    def __init__(self):
        self._cond = threading.Condition()
        self._msg = None

    def publish(self, msg):
        """Replaces the message and wakes every subscriber

        Args:
            msg: protobuf message with header.seq
        """
        with self._cond:
            self._msg = msg
            self._cond.notify_all()

    def wait_next(self, last_seq, timeout=0.1):
        """Waits for a message newer than last_seq

        Args:
            last_seq (int): seq of the last message the caller got, 0 for none
            timeout (float): s to wait

        Returns:
            message, or None after timeout s, so the caller can check its client
        """
        with self._cond:
            self._cond.wait_for(
                lambda: self._msg is not None and self._msg.header.seq != last_seq, timeout
            )
            if self._msg is None or self._msg.header.seq == last_seq:
                return None
            return self._msg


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

    def __init__(self):
        """Opens the devices and starts the bus thread, the VESC thread and the
        publish timer

        Raises:
            Exception: a device did not open or the HWT101 did not answer, the
                devices already opened are closed again
        """
        self.vn = VNInterface()
        self.rs = RSInterface()
        self.rw = VESCInterface()

        self.vn.vn_init()
        self.rw.RW_motor_init()
        try:
            self.imu = self._read_imu()  # first reading now, so timer_callback always has one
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

        # (future, driver method name, args) per command, run by the owner thread
        self.mass_commands = queue.Queue()  # RSInterface, bus thread
        self.rw_commands = queue.Queue()  # VESCInterface, VESC thread

        self.seq = 0  # +1 per publish, the same for every topic
        self.attitude_topic = Topic()
        self.massdist_topic = Topic()
        self.rwtele_topic = Topic()

        # one thread per bus: the RS485 bus (HWT101 + servos) and the 4 VESC
        # USB ports each have their own reader, the publish timer never waits for them
        self.bus_timer = Timer(0.0, self.bus_callback)
        self.rw_timer = Timer(PUBLISH_PERIOD, self.rw_callback)  # 4 VESCs in about 3 ms
        self.timer = Timer(PUBLISH_PERIOD, self.timer_callback)
        self.bus_timer.start()
        self.rw_timer.start()
        self.timer.start()

    # ---- life cycle ----

    def is_alive(self):
        """
        Returns:
            bool: all 3 threads run, False once one stopped on an error
        """
        return self.timer.is_alive() and self.bus_timer.is_alive() and self.rw_timer.is_alive()

    def close(self):
        """Stops the 3 threads, sets the wheels to 0 A and closes the devices"""
        timers = (self.timer, self.bus_timer, self.rw_timer)
        for timer in timers:
            timer.cancel()
        for timer in timers:
            timer.thread.join(timeout=1.0)
        self.rw.motor_close()  # 0 A, closes the ports and stops the heartbeat threads
        self.vn.vn_close()

    # ---- RS485 bus: HWT101 + servos, bus thread ----

    def bus_callback(self):
        """One turn on the RS485 bus: the queued mass commands, the HWT101,
        then the next servo. The only place that uses self.rs."""
        self._send_commands(self.mass_commands, self.rs, MODBUS_ERRORS)
        try:
            self.imu = self._read_imu()
        except MODBUS_ERRORS:
            pass  # one bad reply, timer_callback stops the node if it lasts IMU_TIMEOUT

        position = self.rs.servo_position_read_axis(self.next_servo)  # None: no answer
        positions = list(self.mass[0])
        positions[self.next_servo - 1] = math.nan if position is None else position
        self.mass = (positions, time.time_ns())
        self.next_servo = self.next_servo % 4 + 1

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
        """HWT101 reader function

        Returns:
            tuple: (z rate rad/s, yaw rad, time.monotonic of the reading)
        """
        yaw_rate_deg, yaw_deg = self.rs.yaw_imu_read()  # deg/s, deg
        return math.radians(yaw_rate_deg), math.radians(yaw_deg), time.monotonic()

    # ---- VESCs: reaction wheels, VESC thread ----

    def rw_callback(self):
        """The queued torque commands, then one read of the 4 VESCs. The only
        place that uses self.rw, it never sends a current on its own."""
        self._send_commands(self.rw_commands, self.rw)
        self.rw_tele = (self.rw.feedback(), time.time_ns())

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

    # ---- publish timer ----

    def timer_callback(self):
        """Reads the VN-100 and publishes the newest attitude, mass distance
        and reaction wheel telemetry, all with the same seq

        Raises:
            TimeoutError: no HWT101 reading for IMU_TIMEOUT s, stops the node
                instead of publishing old yaw
        """
        stamp_ns = time.time_ns()
        roll, pitch, _ = self.vn.vn_read()  # rad, yaw comes from the HWT101
        x_rate, y_rate, _ = self.vn.vn_read_rate()  # rad/s
        z_rate, yaw, imu_time = self.imu
        if time.monotonic() - imu_time > IMU_TIMEOUT:
            raise TimeoutError(f"no HWT101 reading for {IMU_TIMEOUT} s, check the RS485 bus")
        positions, mass_stamp_ns = self.mass
        rw_feedback, rw_stamp_ns = self.rw_tele
        self.seq += 1
        q = self._euler_to_quaternion(roll, pitch, yaw)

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
    def _euler_to_quaternion(roll, pitch, yaw):
        """Unit quaternion of a ZYX (yaw, pitch, roll) attitude. Not
        quaternion.from_euler_angles, that one is ZYZ.

        Args:
            roll (float): rad about x
            pitch (float): rad about y
            yaw (float): rad about z

        Returns:
            quaternion.quaternion: with w >= 0, q and -q are the same attitude
        """
        q = (
            quaternion.from_rotation_vector([0.0, 0.0, yaw])
            * quaternion.from_rotation_vector([0.0, pitch, 0.0])
            * quaternion.from_rotation_vector([roll, 0.0, 0.0])
        )
        return -q if q.w < 0 else q

    @staticmethod
    def _rw_motor_msg(motor_id, feedback):
        """One RWMotor message from one entry of VESCInterface.feedback

        Args:
            motor_id (int): 1-4
            feedback (dict): {"rpm", "watt", "v_in"}, None if the VESC did not answer

        Returns:
            hardware_pb2.RWMotor: NaN values if the VESC did not answer
        """
        if feedback is None:
            return hardware_pb2.RWMotor(motor_id=motor_id, rpm=math.nan, power=math.nan, vin=math.nan)
        return hardware_pb2.RWMotor(
            motor_id=motor_id,
            rpm=feedback["rpm"],
            power=feedback["watt"],
            vin=feedback["v_in"],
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
            minimalmodbus.NoResponseError: the servo did not answer
            minimalmodbus.InvalidResponseError: the reply is short or broken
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
    def _send_commands(commands, device, recoverable=()):
        """Runs every queued call on device, only from the thread that owns it

        Args:
            commands (queue.Queue): (future, method name, args) per call
            device: self.rs (bus thread) or self.rw (VESC thread)
            recoverable (tuple): errors that only fail that call, any other
                error also stops the thread, like a failed read does
        """
        while True:
            try:
                future, method, args = commands.get_nowait()
            except queue.Empty:
                return
            if not future.set_running_or_notify_cancel():
                continue  # the caller stopped waiting, a late command would surprise it
            try:
                getattr(device, method)(*args)
            except recoverable as error:
                future.set_exception(error)  # one bad reply, the caller hears about it
            except BaseException as error:
                future.set_exception(error)
                raise
            else:
                future.set_result(time.time_ns())


class HardwareServicer(hardware_pb2_grpc.HardwareServiceServicer):
    """The gRPC service of the node, see proto/hardware.proto.

    Sections, in the order of the proto, RPCs first, their helpers after:
        streams                   SubscribeAttitude, SubscribeMassDist, SubscribeRWTele
        mass commands             SetMassPosition, SetMassRelative, MassGoHome, MassStop
        reaction wheel commands   SetRWTorque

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
        calls = [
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
            context (grpc.ServicerContext): aborted with UNAVAILABLE on an error
            calls (list): (RSInterface method, motor_id, *args) per command
            done (str): what the others did, for the error, like "went home"

        Returns:
            hardware_pb2.MassCommandReply: stamped when the last command was taken
        """
        pending = [(call[1], self.node.queue_mass_command(*call)) for call in calls]
        failed = []
        for motor_id, future in pending:
            try:
                stamp_ns = self.node.wait_command(future)
            except TimeoutError as error:
                for _, other in pending:
                    other.cancel()  # the bus thread is stuck, none of them may go late
                context.abort(grpc.StatusCode.UNAVAILABLE, str(error))
            except MODBUS_ERRORS:
                if motor_id not in failed:
                    failed.append(motor_id)
        if failed:
            others = "" if len({call[1] for call in calls}) == 1 else f", the others {done}"
            context.abort(grpc.StatusCode.UNAVAILABLE, f"servo {failed} did not answer{others}")

        reply = hardware_pb2.MassCommandReply()
        reply.stamp.FromNanoseconds(stamp_ns)
        return reply

    # ---- reaction wheel commands ----

    def SetRWTorque(self, request, context):
        """Unary: torque of the 4 reaction wheels, sent by the VESC thread on
        its next tick and held until the next command.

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


def main():
    """Runs the node and the gRPC server until Ctrl+C or a thread stops"""
    node = InterfaceNode()

    # each open stream holds one worker thread
    server = grpc.server(futures.ThreadPoolExecutor(max_workers=8))
    hardware_pb2_grpc.add_HardwareServiceServicer_to_server(HardwareServicer(node), server)
    server.add_insecure_port(f"[::]:{GRPC_PORT}")
    server.start()
    print(f"gRPC on port {GRPC_PORT}, Ctrl+C to stop")

    try:
        while node.is_alive():
            time.sleep(1)
    except KeyboardInterrupt:
        print("Shutting down")
    finally:
        server.stop(0.5)
        node.close()


if __name__ == "__main__":
    main()
