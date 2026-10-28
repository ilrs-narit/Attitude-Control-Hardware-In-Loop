from .drivers.rs_interface import MAX_ACC, MAX_DIST_M, MAX_SPEED, MODBUS_ERRORS, RSInterface
from .drivers.vesc_interface import VESCInterface
from .drivers.vn_interface import VNInterface

from .grpc_gen import hardware_pb2_grpc
from .grpc_gen import hardware_pb2

import grpc
import math
import queue
import threading
import time
from concurrent import futures

GRPC_PORT = 50051
IMU_TIMEOUT = 0.1  # s without a new HWT101 reading before the node stops
MASS_CMD_TIMEOUT = 0.5  # s a mass or torque command waits for its thread to take it
MAX_TORQUE_NM = 0.05  # reaction wheel torque limit, about 5.4 A at Km 0.00925
DEFAULT_SPEED = MAX_SPEED  # motor rpm when a mass command has no speed, 3000

class Timer:
    def __init__(self, timer_period_sec, callback):
        self.timer_period = timer_period_sec
        self.callback = callback
        self.is_running = False
        self.thread = None
        self.error = None

    def start(self):
        self.is_running = True
        self.thread = threading.Thread(target=self._run)
        self.thread.daemon = True
        self.thread.start()

    def _run(self):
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
                next_time = time.perf_counter()

    def is_alive(self):
        return self.thread is not None and self.thread.is_alive()

    def cancel(self):
        self.is_running = False

class Topic:
    """Newest message of one topic, like a ROS topic with depth 1.
    The timer publishes, every gRPC stream waits for the next message.
    The message must have header.seq, that is how a new one is found."""

    def __init__(self):
        self._cond = threading.Condition()
        self._msg = None

    def publish(self, msg):
        with self._cond:
            self._msg = msg
            self._cond.notify_all()  # wake every subscriber

    def wait_next(self, last_seq, timeout=0.1):
        """Waits for a message newer than last_seq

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

# ================================

class InterfaceNode:
    def __init__(self):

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
        self.mass = ([math.nan] * 4, time.time_ns())  # (m per servo, stamp ns), NaN: no answer yet
        self.next_servo = 1
        self.rw_tele = ([None] * 4, time.time_ns())  # (feedback per VESC, stamp ns), None: no answer yet
        # (future, RSInterface method name, args) from the mass RPCs, sent by the bus thread
        self.mass_commands = queue.Queue()
        # (future, VESCInterface method name, args) from SetRWTorque, sent by the VESC thread
        self.rw_commands = queue.Queue()

        self.seq = 0
        self.attitude_topic = Topic()
        self.massdist_topic = Topic()
        self.rwtele_topic = Topic()

        # one thread per bus: the RS485 bus (HWT101 + servos) and the 4 VESC
        # USB ports each have their own reader, the 200 Hz timer only publishes
        self.bus_timer = Timer(0.0, self.bus_callback)
        self.rw_timer = Timer(0.005, self.rw_callback)  # 4 VESCs in about 3 ms
        self.timer = Timer(0.005, self.timer_callback)  # run timer callback at 200 hz
        self.bus_timer.start()
        self.rw_timer.start()
        self.timer.start()

    def _read_imu(self):
        """HWT101 reader function

        Returns:
            tuple: (z rate rad/s, yaw rad, time.monotonic of the reading)
        """
        yaw_rate_deg, yaw_deg = self.rs.yaw_imu_read()  # deg/s, deg
        return math.radians(yaw_rate_deg), math.radians(yaw_deg), time.monotonic()

    def bus_callback(self):
        """One turn on the RS485 bus: the HWT101, then the next servo.
        The only place that uses self.rs."""
        self._send_commands(self.mass_commands, self.rs, MODBUS_ERRORS)
        try:
            self.imu = self._read_imu()
        except MODBUS_ERRORS:
            pass  # one bad reply, timer_callback stops the node if it lasts IMU_TIMEOUT

        position = self.rs.servo_position_read_axis(self.next_servo)  # None: no answer
        positions = list(self.mass[0])
        index = self.next_servo - 1  # servo 1-4 is list index 0-3
        if position is None:
            positions[index] = math.nan  # the servo did not answer
        else:
            positions[index] = position
        self.mass = (positions, time.time_ns())
        self.next_servo = self.next_servo % 4 + 1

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

    def queue_mass_command(self, method, *args):
        """Queues one RSInterface servo call for the bus thread, without waiting.
        Safe to call from any thread.

        Args:
            method (str): RSInterface method, like "servo_move_abs_axis"
            *args: its arguments

        Returns:
            concurrent.futures.Future: for wait_command
        """
        future = futures.Future()
        self.mass_commands.put((future, method, args))
        return future

    def queue_rw_command(self, method, *args):
        """Queues one VESCInterface call for the VESC thread, like queue_mass_command

        Args:
            method (str): VESCInterface method, like "torque_control"
            *args: its arguments

        Returns:
            concurrent.futures.Future: for wait_command
        """
        future = futures.Future()
        self.rw_commands.put((future, method, args))
        return future

    @staticmethod
    def wait_command(future, timeout=MASS_CMD_TIMEOUT):
        """Waits for one queued mass or torque command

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

    def mass_command(self, method, *args, timeout=MASS_CMD_TIMEOUT):
        """One RSInterface servo call on the bus thread, waits for it, see
        queue_mass_command and wait_command"""
        return self.wait_command(self.queue_mass_command(method, *args), timeout)

    def rw_command(self, method, *args, timeout=MASS_CMD_TIMEOUT):
        """One VESCInterface call on the VESC thread, waits for it, see
        queue_rw_command and wait_command"""
        return self.wait_command(self.queue_rw_command(method, *args), timeout)

    def rw_callback(self):
        """Queued SetRWTorque commands, then one read of the 4 VESCs. The only
        place that uses self.rw, it never sends a current on its own."""
        self._send_commands(self.rw_commands, self.rw)
        self.rw_tele = (self.rw.feedback(), time.time_ns())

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
        else:
            return hardware_pb2.RWMotor(
                motor_id=motor_id,
                rpm=feedback["rpm"],
                power=feedback["watt"],
                vin=feedback["v_in"],
            )

    def timer_callback(self):
        stamp_ns = time.time_ns()
        roll, pitch, _ = self.vn.vn_read()  # rad, yaw comes from the HWT101
        x_rate, y_rate, _ = self.vn.vn_read_rate()  # rad/s
        z_rate, yaw, imu_time = self.imu
        if time.monotonic() - imu_time > IMU_TIMEOUT:
            # the bus stopped bringing readings, old yaw must not be published as new
            raise TimeoutError(f"no HWT101 reading for {IMU_TIMEOUT} s, check the RS485 bus")
        positions, mass_stamp_ns = self.mass
        rw_feedback, rw_stamp_ns = self.rw_tele
        self.seq += 1

        msg_attitude = hardware_pb2.Attitude(
            roll=roll,
            pitch=pitch,
            yaw=yaw,
            x_rate=x_rate,
            y_rate=y_rate,
            z_rate=z_rate,  # same sensor as yaw
        )
        msg_attitude.header.stamp.FromNanoseconds(stamp_ns)
        msg_attitude.header.seq = self.seq
        self.attitude_topic.publish(msg_attitude)

        msg_massdist = hardware_pb2.MassDistance(
            dist_one=positions[0],
            dist_two=positions[1],
            dist_three=positions[2],
            dist_four=positions[3],
        )
        msg_massdist.header.stamp.FromNanoseconds(mass_stamp_ns)  # newest servo reading
        msg_massdist.header.seq = self.seq
        self.massdist_topic.publish(msg_massdist)

        msg_rwtele = hardware_pb2.RWTele()
        for motor_id in (1, 2, 3, 4):
            msg_rwtele.motors.append(self._rw_motor_msg(motor_id, rw_feedback[motor_id - 1]))
        msg_rwtele.header.stamp.FromNanoseconds(rw_stamp_ns)  # newest VESC reading
        msg_rwtele.header.seq = self.seq
        self.rwtele_topic.publish(msg_rwtele)

    def is_alive(self):
        return self.timer.is_alive() and self.bus_timer.is_alive() and self.rw_timer.is_alive()

    def close(self):
        self.timer.cancel()
        self.bus_timer.cancel()
        self.rw_timer.cancel()
        self.timer.thread.join(timeout=1.0)
        self.bus_timer.thread.join(timeout=1.0)
        self.rw_timer.thread.join(timeout=1.0)
        self.rw.motor_close()  # 0 A, closes the ports and stops the heartbeat threads
        self.vn.vn_close()

class HardwareServicer(hardware_pb2_grpc.HardwareServiceServicer):
    def __init__(self, node):
        self.node = node

    def _stream(self, topic, context):
        """One message per timer tick from topic until the client leaves"""
        seq = 0
        while context.is_active():
            msg = topic.wait_next(seq)
            if msg is None:
                continue  # timeout, check the client is still there
            seq = msg.header.seq
            yield msg

    def SubscribeAttitude(self, request, context):
        yield from self._stream(self.node.attitude_topic, context)

    def SubscribeMassDist(self, request, context):
        yield from self._stream(self.node.massdist_topic, context)

    def SubscribeRWTele(self, request, context):
        yield from self._stream(self.node.rwtele_topic, context)

    @staticmethod
    def _check_motor(request, context):
        if request.motor_id not in (1, 2, 3, 4):
            context.abort(grpc.StatusCode.INVALID_ARGUMENT, f"motor_id {request.motor_id}, expected 1-4")

    @staticmethod
    def _move_args(request, dist_field, context):
        """Checks a move command, out of range values are refused instead of
        clamped like the driver does, so the client knows where the mass goes

        Returns:
            tuple: (motor_id, dist, speed, acc) for the RSInterface move
        """
        HardwareServicer._check_motor(request, context)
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

    def _run_mass_command(self, context, method, *args):
        """Runs one mass command on the bus thread, args[0] is the motor_id

        Returns:
            hardware_pb2.MassCommandReply: stamped when the servo took the command
        """
        try:
            stamp_ns = self.node.mass_command(method, *args)
        except TimeoutError as error:
            context.abort(grpc.StatusCode.UNAVAILABLE, str(error))
        except MODBUS_ERRORS as error:
            context.abort(grpc.StatusCode.UNAVAILABLE, f"servo {args[0]}: {error}")

        reply = hardware_pb2.MassCommandReply()
        reply.stamp.FromNanoseconds(stamp_ns)
        return reply

    def SetMassPosition(self, request, context):
        """Unary: one absolute move of one mass"""
        args = self._move_args(request, "position", context)
        return self._run_mass_command(context, "servo_move_abs_axis", *args)

    def SetMassRelative(self, request, context):
        """Unary: one relative move of one mass, from where it is now"""
        args = self._move_args(request, "distance", context)
        return self._run_mass_command(context, "servo_move_relative_axis", *args)

    def _run_mass_commands(self, context, calls, done):
        """Runs several mass commands, queued together so the bus thread sends
        them in one turn. A servo that does not answer does not stop the others.

        Args:
            calls (list): (method, motor_id, *args) per command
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

    def MassGoHome(self, request, context):
        """Unary: all 4 masses to their home position"""
        return self._run_mass_commands(
            context, [("servo_go_home", motor_id) for motor_id in (1, 2, 3, 4)], "went home")

    def MassStop(self, request, context):
        """Unary: stops one mass, or all 4 when motor_id is 0. The node does
        not know which move a servo is doing (after a go home nobody does),
        so it sends both the relative and the absolute stop."""
        if request.motor_id not in (0, 1, 2, 3, 4):
            context.abort(grpc.StatusCode.INVALID_ARGUMENT, f"motor_id {request.motor_id}, expected 1-4 or 0 for all")
        if request.acc > MAX_ACC:
            context.abort(grpc.StatusCode.INVALID_ARGUMENT, f"acc {request.acc}, expected 0-{MAX_ACC}")
        motor_ids = (request.motor_id,) if request.motor_id else (1, 2, 3, 4)
        calls = [
            (method, motor_id, request.acc)  # acc 0: stops at once, like the driver
            for motor_id in motor_ids
            for method in ("servo_stop_relative_axis", "servo_stop_abs_axis")
        ]
        return self._run_mass_commands(context, calls, "stopped")

    def SetRWTorque(self, request, context):
        """Unary: torque of the 4 reaction wheels, sent by the VESC thread on
        its next tick. A torque over MAX_TORQUE_NM is refused instead of
        clamped, and then none of the 4 is sent."""
        torques = [request.torque_motor1, request.torque_motor2, request.torque_motor3, request.torque_motor4]
        for motor_id, torque in enumerate(torques, 1):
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

if __name__ == "__main__":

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

# EOF
