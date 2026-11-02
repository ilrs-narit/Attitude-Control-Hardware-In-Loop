"""Automatic mass balancing (AMB) node of the hardware-in-the-loop rig over gRPC.

A client of the hardware node (attitude and mass positions in, mass moves out)
and a gRPC server for the UI (goals in, status out). Runs the LQI of
mass_balance_control, one step per PLANT_T (3.25 s): each step sends the 4
mass targets as absolute moves. Run it from interface_package/, with the
hardware node running:

    python -m hil_interface.amb_control_node

States:
    Stop      masses stopped once, then nothing is sent
    Balance   the LQI moves the masses to hold the roll, pitch setpoint

A goal is a server stream (Execute): cancelling it stops the masses. The masses
have no watchdog in the hardware node, a move runs to its target, so every way
out of Balance sends MassStop. Any fault goes to Stop: a stale hardware
stream, a mass that does not answer or reads off the rail, a tilt past
MAX_TILT, a mass command the hardware node refused.

Zero is where the servo encoders were at power on (or home), like in the
mass-balance app: start the rig with the masses at that end of the rails.
The LQI needs every mass at MIN_START_D or more. When one is closer to zero,
the goal first moves all 4 together to D0_CENTER (0.20 m), centering, and
starts the LQI when they are there.

Threads:
    control timer (control_callback)   faults, the LQI step when it is due, the status, 10 Hz
    2 listener threads                 the newest Attitude and MassDistance from the hardware node
    gRPC workers                       one per open Execute stream or unary call
"""

import math
import threading
import time
from concurrent import futures

import grpc

from .grpc_gen import amb_control_pb2, amb_control_pb2_grpc, hardware_pb2, hardware_pb2_grpc
from .mass_balance_control import D0_CENTER, D_MAX, PLANT_T, MassBalanceLQI
from .node import SERVER_OPTIONS, Timer, Topic

GRPC_PORT = 50053
HARDWARE_HOST = "localhost:50051"
TICK = 0.1  # s, faults and status, the LQI step runs every PLANT_T
# the mass-balance app moves the masses at its jog speed 180 x 16 = 2880 in
# the servo's speed units (about 180 rpm, 12 mm/s) and acc 64
MASS_SPEED = 2880
MASS_ACC = 64
MIN_START_D = 0.05  # m, every mass at least this far from zero to start the LQI (INIT_MIN_D)
CENTER_TOL = 0.003  # m, centering is done when every mass is this close to D0_CENTER
CENTER_TIMEOUT = 60.0  # s for centering, 0.20 m at 12 mm/s takes about 17 s
RAIL_MARGIN = 0.01  # m, a mass reading past [-margin, D_MAX + margin] is a fault
# rad, roll or pitch past it is a fault. Tight while the frame and the signs of
# the VN-100 against the MATLAB IMU are not checked on the rig
MAX_TILT = math.radians(10)
STREAM_TIMEOUT = 0.5  # s without a new hardware message before it is a fault
COMMAND_TIMEOUT = 1.0  # s for one mass command
RECONNECT_PERIOD = 1.0  # s between tries when the hardware node is not there

STOP, BALANCE = amb_control_pb2.AMB_STOP, amb_control_pb2.AMB_BALANCE


class GoalRefused(Exception):
    """A goal that cannot start, the message says why"""


def _positions(msg):
    """The 4 mass positions of a MassDistance (m)"""
    return [msg.dist_one, msg.dist_two, msg.dist_three, msg.dist_four]


class AMBControlNode:
    """Owns the controller, the goal and the hardware node connection.

    Every state change and every mass command happens under self.lock, so a
    Stop never races the moves of a step.
    """

    def __init__(self, host=HARDWARE_HOST):
        """Connects to the hardware node and starts the listeners and the control timer

        Args:
            host (str): address of the hardware node
        """
        self.channel = grpc.insecure_channel(host)
        self.hardware = hardware_pb2_grpc.HardwareServiceStub(self.channel)

        self.lock = threading.Lock()
        self.state = STOP
        self.goal = 0  # +1 per start_goal
        self.setpoint = (0.0, 0.0)
        self.control = None  # MassBalanceLQI of the goal, None while centering
        self.center_deadline = 0.0  # time.monotonic centering must be done by
        self.next_step = 0.0  # time.monotonic of the next LQI step
        self.tracking = True
        self.targets = []
        self.reason = ""

        self.seq = 0
        self.status_topic = Topic()

        # newest (message, time.monotonic when it came) per hardware stream, None until the first
        self.newest = {"attitude": None, "masses": None}
        self.running = True
        self.streams = {}
        for name, subscribe, request in (
            ("attitude", self.hardware.SubscribeAttitude, hardware_pb2.AttitudeSubscribeRequest()),
            ("masses", self.hardware.SubscribeMassDist, hardware_pb2.MassDistSubscribeRequest()),
        ):
            threading.Thread(target=self._listen, args=(name, subscribe, request), daemon=True).start()

        self.timer = Timer(TICK, self.control_callback)
        self.timer.start()

    # ---- life cycle ----

    def is_alive(self):
        """
        Returns:
            bool: the control timer runs
        """
        return self.timer.is_alive()

    def close(self):
        """Stops the control timer, the masses and the hardware streams"""
        self.timer.cancel()
        self.timer.thread.join(timeout=1.0)
        with self.lock:
            if self.state != STOP:
                self._stop("node closed")
        self.running = False
        for stream in list(self.streams.values()):
            stream.cancel()
        self.channel.close()

    # ---- goals, from the gRPC workers ----

    def start_goal(self, setpoint):
        """Starts a Balance goal with a new controller, it replaces the one running.
        With a mass under MIN_START_D, all 4 go to D0_CENTER first

        Args:
            setpoint (tuple): roll, pitch to hold (rad)

        Returns:
            int: the goal id, for end_goal and to match the statuses

        Raises:
            GoalRefused: a fault is there now, or a centering move was refused
        """
        with self.lock:
            fault = self._fault()
            if fault:
                raise GoalRefused(fault)
            d_now = _positions(self.newest["masses"][0])
            self.control = None
            if min(d_now) < MIN_START_D:
                error = self._move_masses([D0_CENTER] * 4)
                if error:
                    self._stop(error)
                    raise GoalRefused(f"centering: {error}")
                self.center_deadline = time.monotonic() + CENTER_TIMEOUT
            else:
                self.control = MassBalanceLQI(d_now)
            self.goal += 1
            self.state, self.setpoint = BALANCE, setpoint
            self.next_step = time.monotonic()  # the first step on the next tick
            self.tracking, self.targets, self.reason = True, [], ""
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
            amb_control_pb2.AMBStatus: the status right after it
        """
        with self.lock:
            if self.state != STOP:
                self._stop("Stop command")
            return self._status()

    def _stop(self, reason):
        """Goes to Stop and stops the 4 masses once. Caller holds self.lock

        Args:
            reason (str): for the status
        """
        self.state, self.reason = STOP, reason
        try:
            self.hardware.MassStop(hardware_pb2.MassStopCommand(motor_id=0), timeout=COMMAND_TIMEOUT)
        except grpc.RpcError as error:
            self.reason = f"{reason}, MassStop failed: {error.code().name} {error.details()}"

    def _status(self):
        """Status of now. Caller holds self.lock

        Returns:
            amb_control_pb2.AMBStatus
        """
        x_est = self.control.x_est if self.control else (0.0, 0.0)
        status = amb_control_pb2.AMBStatus(
            state=self.state,
            reason=self.reason,
            goal=self.goal,
            cycle=self.control.cycle if self.control else 0,
            tracking=self.tracking,
            roll_est=x_est[0],
            pitch_est=x_est[1],
            targets=self.targets,
            centering=self.state == BALANCE and self.control is None,
        )
        status.header.stamp.FromNanoseconds(time.time_ns())
        status.header.seq = self.seq
        return status

    # ---- control timer ----

    def control_callback(self):
        """Faults, the LQI step when due, then publishes the status. Never
        raises: the timer would stop for good with the masses still moving"""
        with self.lock:
            try:
                self._step()
            except Exception as error:
                self._stop(f"control error: {error!r}")
            self.seq += 1
            self.status_topic.publish(self._status())

    def _step(self):
        """Checks the faults, runs the LQI step when it is due. Caller holds self.lock"""
        if self.state == STOP:
            return
        fault = self._fault()
        if fault:
            self._stop(fault)
            return
        now = time.monotonic()
        d_now = _positions(self.newest["masses"][0])
        if self.control is None:  # centering
            if max(abs(d - D0_CENTER) for d in d_now) <= CENTER_TOL:
                self.control = MassBalanceLQI(d_now)
                self.next_step = now
            elif now > self.center_deadline:
                self._stop(f"centering: the masses did not reach {D0_CENTER} m in {CENTER_TIMEOUT:.0f} s")
            return
        if now < self.next_step:
            return
        self.next_step = now + PLANT_T

        att = self.newest["attitude"][0]
        measured = [att.roll, att.pitch, att.x_rate, att.y_rate, att.z_rate]
        targets, self.tracking = self.control.step(d_now, measured, self.setpoint)
        self.targets = [float(d) for d in targets]
        error = self._move_masses(self.targets)
        if error:
            self._stop(error)

    def _move_masses(self, targets):
        """Sends the 4 targets as absolute moves. Caller holds self.lock

        Args:
            targets (list): m, mass 1-4

        Returns:
            str: the error of the first move the hardware node refused, empty if none
        """
        for motor_id, target in enumerate(targets, start=1):
            try:
                self.hardware.SetMassPosition(hardware_pb2.MassPositionCommand(
                    motor_id=motor_id, position=target, speed=MASS_SPEED, acc=MASS_ACC,
                ), timeout=COMMAND_TIMEOUT)
            except grpc.RpcError as error:
                return f"SetMassPosition {motor_id}: {error.code().name} {error.details()}"
        return ""

    def _fault(self):
        """Checks the newest hardware messages. Caller holds self.lock

        Returns:
            str: the fault, empty if none
        """
        now = time.monotonic()
        for name in ("attitude", "masses"):
            newest = self.newest[name]
            if newest is None or now - newest[1] > STREAM_TIMEOUT:
                return f"no {name} from the hardware node for {STREAM_TIMEOUT} s"

        att = self.newest["attitude"][0]
        if not (abs(att.roll) <= MAX_TILT and abs(att.pitch) <= MAX_TILT):  # also catches NaN
            return (f"tilt roll {math.degrees(att.roll):.1f} pitch {math.degrees(att.pitch):.1f} deg, "
                    f"limit +-{math.degrees(MAX_TILT):.0f}")
        for motor_id, d in enumerate(_positions(self.newest["masses"][0]), start=1):
            if math.isnan(d):
                return f"mass {motor_id}: servo did not answer"
            if not -RAIL_MARGIN <= d <= D_MAX + RAIL_MARGIN:
                return f"mass {motor_id} at {d:.3f} m, off the rail 0-{D_MAX} m"
        return ""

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


class AMBControlServicer(amb_control_pb2_grpc.AMBControlServiceServicer):
    """The gRPC service of the node, see proto/amb_control.proto"""

    def __init__(self, node):
        """
        Args:
            node (AMBControlNode): the running node
        """
        self.node = node

    def Execute(self, request, context):
        """Server stream: runs one goal and streams its status until it ends"""
        setpoint = (request.roll, request.pitch)
        if not all(abs(angle) < MAX_TILT for angle in setpoint):  # also catches NaN
            context.abort(grpc.StatusCode.INVALID_ARGUMENT,
                          f"setpoint {setpoint} rad, expected within +-{MAX_TILT:.3f}")
        try:
            goal = self.node.start_goal(setpoint)
        except GoalRefused as error:
            context.abort(grpc.StatusCode.FAILED_PRECONDITION, str(error))
        # runs when the stream ends for any reason, a cancel by the client too
        context.add_callback(lambda: self.node.end_goal(goal))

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
        """Unary: stops the masses once"""
        return self.node.stop()


def main():
    """Runs the node and its gRPC server until Ctrl+C"""
    node = AMBControlNode()
    server = grpc.server(futures.ThreadPoolExecutor(max_workers=8), options=SERVER_OPTIONS)
    amb_control_pb2_grpc.add_AMBControlServiceServicer_to_server(AMBControlServicer(node), server)
    server.add_insecure_port(f"[::]:{GRPC_PORT}")
    server.start()
    print(f"gRPC on port {GRPC_PORT}, hardware node at {HARDWARE_HOST}, Ctrl+C to stop")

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
