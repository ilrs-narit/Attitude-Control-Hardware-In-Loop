"""Reaction wheel control node of the hardware-in-the-loop rig over gRPC.

A client of the hardware node (attitude and wheel telemetry in, wheel torques
out) and a gRPC server for the UI (goals in, status out). Runs the PD
controller (PD or LQR, per goal) of ReactionWheelControl at 200 Hz. Run it from interface_package/,
with the hardware node running:

    python -m hil_interface.nodes.rw_control

States, see the state machine slide:
    Stop     wheel torques 0 once, then nothing is sent, the wheels coast
    Hover    drives to roll, pitch, yaw 0, holding once settled
    Moveto   drives to the goal setpoint, holding once settled
    Manual   the 4 goal wheel torques, sent every step as they are, no controller

A goal is a server stream (Execute): cancelling it stops the wheels. Any fault
goes to Stop: a stale hardware stream, a VESC that does not answer, a wheel at
MAX_WHEEL_RPM, a tilt past MAX_TILT, a torque command the hardware node refused.

Threads:
    control timer (control_callback)   one PD step (or the Manual torques) and one SetRWTorque, 200 Hz
    2 listener threads                 the newest Attitude and RWTele from the hardware node
    gRPC workers                       one per open Execute stream or unary call
"""

import math
import threading
import time

import grpc
import numpy as np
import quaternion

from ..grpc_gen import hardware_pb2, hardware_pb2_grpc, rw_control_pb2, rw_control_pb2_grpc
from ..common import SERVER_OPTIONS, Timer, Topic, euler_to_quaternion, serve
from ..control.reaction_wheel import ReactionWheelControl

GRPC_PORT = 50052
HARDWARE_HOST = "localhost:50051"
CONTROL_PERIOD = 0.005  # s, 200 Hz like the hardware node publishes
MAX_TORQUE_NM = 0.05  # per wheel, the hardware node refuses more (its MAX_TORQUE_NM)
MAX_WHEEL_RPM = 7000  # motor rpm, a wheel this fast is a fault
MAX_TILT = math.radians(30)  # rad, roll or pitch past it is a fault. Not measured yet, set it from the air bearing
STREAM_TIMEOUT = 0.1  # s without a new hardware message before it is a fault
TORQUE_TIMEOUT = 0.05  # s for one SetRWTorque call
RECONNECT_PERIOD = 1.0  # s between tries when the hardware node is not there
SETTLE_ANGLE = math.radians(1.0)  # rad, attitude error under it counts as settled
SETTLE_RATE = math.radians(0.5)  # rad/s, body rate under it counts as settled
SETTLE_TIME = 1.0  # s settled before Holding
# Q = diag(att x, y, z, rate x, y, z), R = r * I: about 0.3 rad/s closed loop,
# a bit slower than the PD at its default wn 0.5. SetLQRWeights changes them
LQR_WEIGHTS = (100.0, 100.0, 100.0, 10.0, 10.0, 10.0, 100.0)

STOP, HOVER, MOVETO, MANUAL = (rw_control_pb2.RW_STOP, rw_control_pb2.RW_HOVER, rw_control_pb2.RW_MOVETO,
                               rw_control_pb2.RW_MANUAL)
PD, LQR = rw_control_pb2.RW_PD, rw_control_pb2.RW_LQR
MPC, EXMPC = rw_control_pb2.RW_MPC, rw_control_pb2.RW_EXMPC


class GoalRefused(Exception):
    """A goal that cannot start, the message says why"""


class RWControlNode:
    """Owns the controller, the goal and the hardware node connection.

    Every state change and every torque command happens under self.lock, so a
    Stop never races a torque that the control step is sending.

    Sections, public methods first:
        life cycle      is_alive, close
        goals           start_goal, end_goal, stop, set_pd_gains, set_lqr_weights, status
        control timer   the PD or LQR step, faults, holding
        hardware        the 2 listener threads
    """

    def __init__(self, host=HARDWARE_HOST):
        """Connects to the hardware node and starts the listeners and the control timer

        Args:
            host (str): address of the hardware node
        """
        self.channel = grpc.insecure_channel(host)
        self.hardware = hardware_pb2_grpc.HardwareServiceStub(self.channel)
        self.control = ReactionWheelControl(sf=round(1 / CONTROL_PERIOD))
        self.lqr_weights = LQR_WEIGHTS
        self.lqr_gain = self._lqr_gain(LQR_WEIGHTS)  # 4x6 K
        self.pd_gains = rw_control_pb2.PDGains(wn_x=0.5, wn_y=0.5, wn_z=0.5, zeta_x=1, zeta_y=1, zeta_z=1)
        self.failed = (False,) * 4
        self.config_lock = threading.Lock()
        self.prepared = {}
        self.controller_weights = {kind: (*LQR_WEIGHTS[:6], *([LQR_WEIGHTS[6]] * 4)) for kind in (LQR, MPC, EXMPC)}

        self.lock = threading.Lock()
        self.state = STOP
        self.q_d = None  # goal attitude, Hover and Moveto
        self.controller = PD  # Hover and Moveto
        self.manual_u = np.zeros(4)  # Nm per wheel, Manual
        self.goal = 0  # +1 per start_goal
        self.holding = False
        self.settled_since = None  # time.monotonic when the error got under the settle limits
        self.reason = ""
        self.torque_axis = np.zeros(3)  # Nm on the body, last sent
        self.wheel_u = np.zeros(4)  # Nm per wheel, last sent

        self.seq = 0
        self.status_topic = Topic()

        # newest (message, time.monotonic when it came) per hardware stream, None until the first
        self.newest = {"attitude": None, "rwtele": None}
        self.running = True
        self.streams = {}
        for name, subscribe, request in (
            ("attitude", self.hardware.SubscribeAttitude, hardware_pb2.AttitudeSubscribeRequest()),
            ("rwtele", self.hardware.SubscribeRWTele, hardware_pb2.RWTeleSubscribeRequest()),
        ):
            threading.Thread(target=self._listen, args=(name, subscribe, request), daemon=True).start()

        self.timer = Timer(CONTROL_PERIOD, self.control_callback)
        self.timer.start()

    # ---- life cycle ----

    def is_alive(self):
        """
        Returns:
            bool: the control timer runs
        """
        return self.timer.is_alive()

    def close(self):
        """Stops the control timer, the wheels and the hardware streams"""
        self.timer.cancel()
        self.timer.thread.join(timeout=1.0)
        with self.lock:
            if self.state != STOP:
                self._stop("node closed")
            self.prepared.clear()
        self.running = False
        for stream in list(self.streams.values()):
            stream.cancel()
        self.channel.close()

    # ---- goals, from the gRPC workers ----

    def start_goal(self, state, q_d=None, manual_u=None, controller=PD):
        """Starts a Hover, Moveto or Manual goal, it replaces the one running

        Args:
            state: HOVER, MOVETO or MANUAL
            q_d (quaternion.quaternion): goal attitude, Hover and Moveto
            manual_u (sequence): 4 wheel torques [Nm] within MAX_TORQUE_NM, Manual
            controller: PD or LQR, Hover and Moveto

        Returns:
            int: the goal id, for end_goal and to match the statuses

        Raises:
            GoalRefused: a fault is there now, nothing was sent to the wheels
        """
        with self.lock:
            fault = self._fault()
            if fault:
                raise GoalRefused(fault)
            if state != MANUAL:
                if sum(self.failed) > 1:
                    raise GoalRefused("attitude control needs at least three working wheels")
                if controller in (MPC, EXMPC) and controller not in self.prepared:
                    raise GoalRefused("Apply this controller's weights before starting (again after Wheel Fail changes)")
            self.goal += 1
            self.state, self.q_d = state, q_d
            self.controller = PD if state == MANUAL else controller
            if manual_u is not None:
                self.manual_u = np.array(manual_u, float)
            self.holding, self.settled_since, self.reason = False, None, ""
            return self.goal

    def end_goal(self, goal):
        """The Execute stream of goal ended: stops, unless a newer goal or a
        Stop already took over

        Args:
            goal (int): from start_goal
        """
        with self.lock:
            if self.goal == goal and self.state != STOP:
                self._stop("goal stream closed")

    def stop(self):
        """Stop command

        Returns:
            rw_control_pb2.RWStatus: the status right after it
        """
        with self.lock:
            if self.state != STOP:
                self._stop("Stop command")
            return self._status()

    def set_pd_gains(self, gains):
        """
        Args:
            gains (rw_control_pb2.PDGains): checked by the caller
        """
        with self.config_lock, self.lock:
            self.pd_gains.CopyFrom(gains)
            self.control.PD_gain_setter(
                gains.wn_x, gains.wn_y, gains.wn_z, gains.zeta_x, gains.zeta_y, gains.zeta_z
            )

    def set_lqr_weights(self, weights):
        """New LQR weights, the gain is solved here and used from the next step

        Args:
            weights (tuple): q_att x, y, z, q_rate x, y, z, r, all above 0

        Raises:
            ValueError: no LQR gain for these weights, the old ones stay
        """
        with self.config_lock:
            gain = self._lqr_gain(weights)
            with self.lock:
                self.lqr_weights, self.lqr_gain = tuple(weights), gain
                self.controller_weights[LQR] = (*weights[:6], *([weights[6]] * 4 if len(weights) == 7 else weights[6:]))

    def _lqr_gain(self, weights):
        """
        Args:
            weights (tuple): q_att x, y, z, q_rate x, y, z, r

        Returns:
            np.ndarray: the 4x6 LQR gain of the 200 Hz model

        Raises:
            ValueError: the Riccati equation has no solution
        """
        try:
            r = [weights[6]] * 4 if len(weights) == 7 else weights[6:]
            gain, _, _, _ = self.control.LQR_gain_calculation(np.diag(weights[:6]), np.diag(r))
        except Exception as error:  # control raises its own error types
            raise ValueError(f"no LQR gain for {weights}: {error}") from error
        if not np.all(np.isfinite(gain)):
            raise ValueError(f"no LQR gain for {weights}")
        return np.asarray(gain, float)

    def set_controller_weights(self, kind, weights):
        if kind == LQR:
            self.set_lqr_weights(weights)
            return
        with self.config_lock:
            if sum(self.failed) > 1:
                raise ValueError("attitude control needs at least three working wheels")
            candidate = ReactionWheelControl(sf=round(1 / CONTROL_PERIOD))
            candidate.use_wheels(tuple(k + 1 for k, failed in enumerate(self.failed) if not failed))
            q, r = np.diag(weights[:6]), np.diag(weights[6:])
            try:
                if kind == MPC:
                    candidate.MPC_formulation(q, r, N=10)
                else:
                    candidate.exMPC_formulation(q, r, N=1)
            except Exception as error:
                raise ValueError(f"controller formulation failed: {error}") from error
            with self.lock:
                self.prepared[kind] = candidate
                self.controller_weights[kind] = tuple(weights)

    def set_failures(self, failed):
        with self.config_lock:
            candidate = ReactionWheelControl(sf=round(1 / CONTROL_PERIOD))
            candidate.use_wheels(tuple(k + 1 for k, fail in enumerate(failed) if not fail))
            gains = self.pd_gains
            candidate.PD_gain_setter(gains.wn_x, gains.wn_y, gains.wn_z, gains.zeta_x, gains.zeta_y, gains.zeta_z)
            weights = self.controller_weights[LQR]
            gain = None
            if sum(failed) <= 1:
                gain, _, _, _ = candidate.LQR_gain_calculation(np.diag(weights[:6]), np.diag(weights[6:]))
            with self.lock:
                if self.state != STOP:
                    self._stop("Wheel Fail changed; controller stopped")
                self.failed, self.control, self.lqr_gain = tuple(failed), candidate, gain
                self.prepared.clear()

    def settings(self):
        with self.lock:
            return rw_control_pb2.RWSettings(gains=self.pd_gains, failed=self.failed, weights=[
                rw_control_pb2.ControllerWeights(controller=kind, q=values[:6], r=values[6:])
                for kind, values in self.controller_weights.items()
            ])

    def _stop(self, reason):
        """Goes to Stop and sends 0 Nm to the 4 wheels once. Caller holds self.lock

        Args:
            reason (str): for the status
        """
        self.state, self.holding, self.reason = STOP, False, reason
        self.torque_axis, self.wheel_u = np.zeros(3), np.zeros(4)
        try:
            self.hardware.SetRWTorque(hardware_pb2.RWTorqueCommand(), timeout=TORQUE_TIMEOUT)
        except grpc.RpcError as error:
            # the hardware node sets 0 A when it stops, so a dead node is safe
            self.reason = f"{reason}, 0 Nm not sent: {error.code().name}"

    def _measured_torque(self):
        """Nm on the body x y z from the measured wheel torques (Km x motor current),
        () without fresh telemetry of all 4 wheels"""
        tele = self.newest["rwtele"]
        if tele is None or time.monotonic() - tele[1] > STREAM_TIMEOUT:
            return ()
        wheels = [m.torque for m in sorted(tele[0].motors, key=lambda m: m.motor_id)]
        if len(wheels) != 4 or not all(math.isfinite(t) for t in wheels):
            return ()
        return -self.control._map_matrix @ wheels  # the body gets the opposite of the wheels

    def _status(self):
        """Status of now. Caller holds self.lock

        Returns:
            rw_control_pb2.RWStatus: header.seq is the last control step
        """
        status = rw_control_pb2.RWStatus(
            state=self.state,
            holding=self.holding,
            torque_x=self.torque_axis[0],
            torque_y=self.torque_axis[1],
            torque_z=self.torque_axis[2],
            reason=self.reason,
            goal=self.goal,
            controller=self.controller,
            wheel_torques=self.wheel_u,
            failed=self.failed,
            measured_torque=self._measured_torque(),
        )
        status.header.stamp.FromNanoseconds(time.time_ns())
        status.header.seq = self.seq
        return status

    # ---- control timer ----

    def control_callback(self):
        """One control step, then publishes the status. Never raises: the timer
        would stop for good with the last torque still on the wheels"""
        with self.lock:
            try:
                self._step()
            except Exception as error:
                self._stop(f"control error: {error!r}")
            self.seq += 1
            self.status_topic.publish(self._status())

    def _step(self):
        """PD or LQR step (or the Manual torques) of the running goal. Caller holds self.lock"""
        if self.state == STOP:
            return  # 0 Nm was sent once by _stop, nothing more
        fault = self._fault()
        if fault:
            self._stop(fault)
            return

        if self.state == MANUAL:
            u = self.manual_u.copy()  # checked by the servicer, never scaled
        else:
            att = self.newest["attitude"][0]
            q_c = quaternion.quaternion(att.q_w, att.q_x, att.q_y, att.q_z)
            w_c = [att.x_rate, att.y_rate, att.z_rate]
            if self.controller == LQR:
                u = np.asarray(self.control.LQR_controller(q_c, w_c, self.q_d, [0.0, 0.0, 0.0], self.lqr_gain), float)
            elif self.controller in (MPC, EXMPC):
                control = self.prepared[self.controller]
                step = control.MPC_controller if self.controller == MPC else control.exMPC_controller
                u = np.asarray(step(q_c, w_c, self.q_d, [0.0] * 3), float)
            else:
                u = np.asarray(self.control.PD_controller(q_c, w_c, self.q_d, [0.0, 0.0, 0.0]), float)
            # scale all 4 by the same factor, so the body torque keeps its direction
            u *= min(1.0, MAX_TORQUE_NM / max(np.abs(u).max(), 1e-12))
        if not np.all(np.isfinite(u)):
            self._stop("controller returned non-finite torque")
            return
        u *= np.logical_not(self.failed)
        # x * (0.05 / x) can round 1 ulp over 0.05, the hardware node would refuse it
        np.clip(u, -MAX_TORQUE_NM, MAX_TORQUE_NM, out=u)
        try:
            self.hardware.SetRWTorque(hardware_pb2.RWTorqueCommand(
                torque_motor1=u[0], torque_motor2=u[1], torque_motor3=u[2], torque_motor4=u[3],
            ), timeout=TORQUE_TIMEOUT)
        except grpc.RpcError as error:
            self._stop(f"SetRWTorque: {error.code().name} {error.details()}")
            return
        self.wheel_u = u
        self.torque_axis = -self.control._map_matrix @ u  # the body gets the opposite of the wheels
        if self.state != MANUAL:  # Manual has no goal attitude to hold
            self._update_holding(q_c, w_c)

    def _fault(self):
        """Checks the newest hardware messages. Caller holds self.lock

        Returns:
            str: the fault, empty if none
        """
        now = time.monotonic()
        for name in ("attitude", "rwtele"):
            newest = self.newest[name]
            if newest is None or now - newest[1] > STREAM_TIMEOUT:
                return f"no {name} from the hardware node for {STREAM_TIMEOUT} s"
            # The nodes share the rig clock; a repeated publish is not a new device read.
            source_age = time.time() - newest[0].header.stamp.ToNanoseconds() / 1e9
            if abs(source_age) > STREAM_TIMEOUT:
                return f"stale {name} from the hardware node, source age {source_age:.3f} s"

        att = self.newest["attitude"][0]
        if not (abs(att.roll) <= MAX_TILT and abs(att.pitch) <= MAX_TILT):  # also catches NaN
            return (f"tilt roll {math.degrees(att.roll):.1f} pitch {math.degrees(att.pitch):.1f} deg, "
                    f"limit +-{math.degrees(MAX_TILT):.0f}")
        for motor in self.newest["rwtele"][0].motors:
            if math.isnan(motor.rpm):
                return f"wheel {motor.motor_id}: VESC did not answer"
            if abs(motor.rpm) >= MAX_WHEEL_RPM:
                return f"wheel {motor.motor_id} at {motor.rpm:.0f} rpm, limit +-{MAX_WHEEL_RPM}"
        return ""

    def _update_holding(self, q_c, w_c):
        """Holding once the attitude error and the rate stayed under the settle
        limits for SETTLE_TIME s. Stays holding until the next goal"""
        angle = 2.0 * math.acos(min(1.0, abs((q_c.conjugate() * self.q_d).w)))
        if angle < SETTLE_ANGLE and math.hypot(*w_c) < SETTLE_RATE:
            now = time.monotonic()
            self.settled_since = self.settled_since or now
            self.holding = self.holding or now - self.settled_since >= SETTLE_TIME
        else:
            self.settled_since = None

    # ---- hardware node streams ----

    def _listen(self, name, subscribe, request):
        """Keeps the newest message of one hardware stream in self.newest,
        connects again every RECONNECT_PERIOD s while the hardware node is away"""
        while self.running:
            try:
                stream = subscribe(request)
                self.streams[name] = stream
                for msg in stream:
                    self.newest[name] = (msg, time.monotonic())
            except grpc.RpcError:
                pass  # node away or cancelled by close, _fault sees the stamp get old
            except ValueError:
                return  # close closed the channel
            time.sleep(RECONNECT_PERIOD)


class RWControlServicer(rw_control_pb2_grpc.RWControlServiceServicer):
    """The gRPC service of the node, see proto/rw_control.proto"""

    def __init__(self, node):
        """
        Args:
            node (RWControlNode): the running node
        """
        self.node = node

    def Execute(self, request, context):
        """Server stream: runs one goal and streams its status until it ends"""
        q_d = manual_u = None
        if request.controller not in (PD, LQR, MPC, EXMPC):
            context.abort(grpc.StatusCode.INVALID_ARGUMENT, f"controller {request.controller}, expected RW_PD or RW_LQR")
        if request.state == HOVER:
            q_d = euler_to_quaternion(0.0, 0.0, 0.0)
        elif request.state == MANUAL:
            manual_u = (request.torque_motor1, request.torque_motor2, request.torque_motor3, request.torque_motor4)
            # the same check as the hardware node, so a goal it would refuse never starts
            if not all(abs(t) <= MAX_TORQUE_NM for t in manual_u):  # also catches NaN
                context.abort(grpc.StatusCode.INVALID_ARGUMENT,
                              f"torques {manual_u}, expected within +-{MAX_TORQUE_NM} Nm")
        elif request.state == MOVETO:
            setpoint = (request.roll, request.pitch, request.yaw)
            if not all(math.isfinite(angle) for angle in setpoint):
                context.abort(grpc.StatusCode.INVALID_ARGUMENT, f"setpoint {setpoint}, expected finite rad")
            q_d = euler_to_quaternion(*setpoint)
        else:
            context.abort(grpc.StatusCode.INVALID_ARGUMENT,
                          "state must be RW_HOVER, RW_MOVETO or RW_MANUAL, use Stop to stop")

        try:
            goal = self.node.start_goal(request.state, q_d, manual_u, request.controller)
        except GoalRefused as error:
            context.abort(grpc.StatusCode.FAILED_PRECONDITION, str(error))
        # runs when the stream ends for any reason, a cancel by the client too
        if not context.add_callback(lambda: self.node.end_goal(goal)):
            self.node.end_goal(goal)  # cancellation may have happened inside start_goal
            return

        seq = 0
        while context.is_active():
            msg = self.node.status_topic.wait_next(seq)
            if msg is None:
                continue  # timeout, check the client is still there
            seq = msg.header.seq
            if msg.goal < goal:
                continue  # published before this goal started
            if msg.goal > goal:
                return  # a newer goal took over, it has its own stream
            yield msg
            if msg.state == STOP:
                return

    def Stop(self, request, context):
        """Unary: wheel torques to 0 once"""
        return self.node.stop()

    def SubscribeStatus(self, request, context):
        seq = 0
        while context.is_active():
            status = self.node.status_topic.wait_next(seq)
            if status is not None:
                seq = status.header.seq
                yield status

    def GetSettings(self, request, context):
        return self.node.settings()

    def SetControllerWeights(self, request, context):
        values = (*request.q, *request.r)
        if (request.controller not in (LQR, MPC, EXMPC) or len(request.q) != 6 or len(request.r) != 4
                or not all(math.isfinite(v) and v > 0 for v in values)):
            context.abort(grpc.StatusCode.INVALID_ARGUMENT, "expected LQR/MPC/exMPC, six positive Q and four positive R")
        try:
            self.node.set_controller_weights(request.controller, values)
        except ValueError as error:
            context.abort(grpc.StatusCode.INVALID_ARGUMENT, str(error))
        return request

    def SetWheelFailures(self, request, context):
        if len(request.failed) != 4:
            context.abort(grpc.StatusCode.INVALID_ARGUMENT, "expected four Wheel Fail flags")
        self.node.set_failures(request.failed)
        return request

    def SetPDGains(self, request, context):
        """Unary: new PD gains, from the next control step"""
        values = (request.wn_x, request.wn_y, request.wn_z, request.zeta_x, request.zeta_y, request.zeta_z)
        if not all(value > 0 and math.isfinite(value) for value in values):
            context.abort(grpc.StatusCode.INVALID_ARGUMENT, f"gains {values}, expected all above 0")
        self.node.set_pd_gains(request)
        return request

    def SetLQRWeights(self, request, context):
        """Unary: new LQR weights, from the next control step"""
        values = (request.q_att_x, request.q_att_y, request.q_att_z,
                  request.q_rate_x, request.q_rate_y, request.q_rate_z, request.r)
        if request.r_wheels:
            if len(request.r_wheels) != 4:
                context.abort(grpc.StatusCode.INVALID_ARGUMENT, "expected four R weights")
            values = (*values[:6], *request.r_wheels)
        if not all(value > 0 and math.isfinite(value) for value in values):
            context.abort(grpc.StatusCode.INVALID_ARGUMENT, f"weights {values}, expected all above 0")
        try:
            self.node.set_lqr_weights(values)
        except ValueError as error:
            context.abort(grpc.StatusCode.INVALID_ARGUMENT, str(error))
        return request


def main():
    """Runs the node and its gRPC server until Ctrl+C"""
    node = RWControlNode()
    servicer = RWControlServicer(node)
    servers = serve(lambda server: rw_control_pb2_grpc.add_RWControlServiceServicer_to_server(servicer, server), GRPC_PORT, options=SERVER_OPTIONS)
    print(f"gRPC on port {GRPC_PORT}, hardware node at {HARDWARE_HOST}, Ctrl+C to stop")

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
