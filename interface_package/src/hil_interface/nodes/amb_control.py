"""Automatic mass balancing (AMB) node of the hardware-in-the-loop rig over gRPC.

A client of the hardware node (attitude and mass positions in, mass moves out)
and a gRPC server for the UI (goals in, status out). Runs one of the 2
controllers of control.mass_balance, the run modes of the mass-balance app:
MPC (its default, one step per 0.5 s; XY pre-balanced retains 2 s) or LQI (2 s). Each step
sends the 4 mass targets as absolute moves. Run it from interface_package/, with the
hardware node running:

    python -m hil_interface.nodes.amb_control

States:
    Stop      masses stopped once, then nothing is sent
    Balance   the controller moves the masses to hold the roll, pitch setpoint
              or ZeroMasses moves all four to their existing encoder zero

A goal is a server stream (Execute): cancelling it stops the masses. The masses
have no watchdog in the hardware node, a move runs to its target, so every way
out of Balance sends MassStop. Any fault goes to Stop: a stale hardware
stream, a mass that does not answer or reads off the rail, a tilt past
MAX_TILT, a mass command the hardware node refused.

Zero is where the servo encoders were at power on (or home), like in the
mass-balance app: start the rig with the masses at that end of the rails.
The controller needs every mass at its start minimum (START_MIN_D) or more.
When one is closer to zero, the goal first moves all 4 together to D0_CENTER
(0.20 m), centering, and starts the controller when they are there.

Threads:
    control timer (control_callback)   faults, the controller step when it is due, the status, 10 Hz
    2 listener threads                 the newest Attitude and MassDistance from the hardware node
    gRPC workers                       one per open Execute stream or unary call
"""

import math
import threading
import time

import grpc
import numpy as np

from ..grpc_gen import amb_control_pb2, amb_control_pb2_grpc, hardware_pb2, hardware_pb2_grpc
from ..control.mass_balance import (
    D0_CENTER,
    D_MAX,
    INIT_MIN_D_MPC,
    PLANT_T_LQI,
    PLANT_T_MPC,
    PLANT_T_MPC_PRESET,
    MassBalanceLQI,
    MassBalanceMPC,
    MassBalanceZ,
    Z_SETTINGS,
    center_of_mass,
)
from ..common import SERVER_OPTIONS, Timer, Topic, serve
from ..control.mass_balance_rls import AlignedSamples, Calibration, MassBalanceRLS, Phase, RLSSettings
from ..control.reaction_wheel import ReactionWheelControl

GRPC_PORT = 50053
HARDWARE_HOST = "localhost:50051"
TICK = 0.1  # s, faults and status, the controller steps run every PLANT_T_LQI or PLANT_T_MPC
# the mass-balance app moves the masses at its jog speed 180 x 16 = 2880 in
# the servo's speed units and acc 64: about 1 mm/s on the rig, a 1 cm move
# takes longer than a step. A servo refuses a move while it is still moving,
# that mass then keeps its last target until the next step, like in the app
# (it never read the replies)
MASS_SPEED = 2880
MASS_ACC = 64
# m, every mass at least this far from zero to start the controller (the
# INIT_MIN_D of MainAutoMass.m and MainLQI4.m)
START_MIN_D = INIT_MIN_D_MPC
CENTER_TOL = 0.003  # m, centering is done when every mass is this close to D0_CENTER
CENTER_TIMEOUT = 240.0  # s for centering, the masses move about 1 mm/s at MASS_SPEED on the rig
ZERO_TOL = 0.0005  # m, encoder zero reached within 0.5 mm
ZERO_TIMEOUT = 600.0  # s, enough for a full 495 mm rail at about 1 mm/s
RAIL_MARGIN = 0.01  # m, a mass reading past [-margin, D_MAX + margin] is a fault
# rad, roll or pitch past it is a fault. On the air bearing the unbalanced
# platform leans on its stop past 30 deg (33.5 seen) while the masses move,
# AMB must start from there. The masses stay on the rail whatever the controller
# does, so this only catches a broken reading, under the KF's own 50 deg
MAX_TILT = math.radians(45)
STREAM_TIMEOUT = 0.5  # s without a new hardware message before it is a fault
COMMAND_TIMEOUT = 1.0  # s for one mass command
RECONNECT_PERIOD = 1.0  # s between tries when the hardware node is not there

# signs from the attitude stream (VN-100 roll, pitch) to the frame of the
# mass-balance models (tuned on the app's own IMU). Roll is reversed: in the
# step logs of 2026-11-02 the roll went against the model torque of the masses
# (correlation -0.94 and -0.95 over the 2 longest runs), the LQI ran away to
# -38 deg. Pitch not measured yet, kept
ROLL_SIGN = -1.0
PITCH_SIGN = 1.0
# Rotation by pi about Y, its own inverse. The RLS API uses IMU coordinates.
_IMU_TO_AMB = np.array([-1.0, 1.0, -1.0])
_RLS_INERTIA_SIGNS = np.array([1., 1., 1., -1., 1., -1.])

STOP, BALANCE = amb_control_pb2.AMB_STOP, amb_control_pb2.AMB_BALANCE
CONTROLLERS = {amb_control_pb2.AMB_MPC: "mpc", amb_control_pb2.AMB_LQI: "lqi"}


class GoalRefused(Exception):
    """A goal that cannot start, the message says why"""


def _positions(msg):
    """The 4 mass positions of a MassDistance (m)"""
    return [msg.dist_one, msg.dist_two, msg.dist_three, msg.dist_four]


def _controller(kind, d_now, post_balance, weights, mode=amb_control_pb2.AMB_XY, z_settings=None):
    """Build the selected controller with the goal's weights; the XY preset keeps its defaults.

    Raises:
        ValueError: unusable weights
    """
    if mode == amb_control_pb2.AMB_Z:
        return MassBalanceZ(d_now, z_settings)
    if kind == "mpc":
        return MassBalanceMPC(d_now, post_balance=post_balance, weights=weights)
    return MassBalanceLQI(d_now, weights)


def _z_settings(goal):
    """The Z settings of an AMBGoal as a dict for MassBalanceZ, None when not set"""
    if not goal.HasField("z"):
        return None
    z = goal.z
    return {"kr": tuple(z.kr), "batch_s": z.batch_s, "period_s": z.period_s, "du_max": z.du_max,
            "d_track_tol": z.d_track_tol}


def _weights(goal):
    """The weights of an AMBGoal as a dict for MassBalanceMPC or MassBalanceLQI, None when not set"""
    if not goal.HasField("weights"):
        return None
    w = goal.weights
    return {"q": tuple(w.q), "r": tuple(w.r), "du_max": w.du_max, "d_track_tol": w.d_track_tol}


def _wheel_rpm(msg):
    by_id = {motor.motor_id: motor.rpm for motor in msg.motors}
    if len(msg.motors) != 4 or set(by_id) != {1, 2, 3, 4}:
        raise ValueError("RLS requires RPM from motors 1–4")
    return tuple(by_id[k] for k in range(1, 5))


def _rls_controller(request, positions):
    if request is None or len(request.rail_axes) != 12:
        raise ValueError("RLS requires four calibrated body-frame rail axes")
    rw = ReactionWheelControl()
    rail_axes = np.asarray(request.rail_axes).reshape(3, 4)
    desired_com = np.asarray(list(request.desired_com) or [0., 0., 0.])
    if desired_com.shape != (3,):
        raise ValueError("RLS target CoM requires three coordinates")
    cal = Calibration(
        total_mass=26.7, moving_masses=[0.25] * 4,
        wheel_axes=_IMU_TO_AMB[:, None] * rw.wheel_axes,
        rail_axes=_IMU_TO_AMB[:, None] * rail_axes,
        wheel_inertia=list(request.wheel_inertia) or None,
        gravity_reference=_IMU_TO_AMB * [0., 0., 9.81],
    )
    options = {field.name: value for field, value in request.ListFields()
               if field.has_presence}
    moves = {key: options.pop(key) for key in ("gain", "max_step", "settle_s", "com_tolerance")
             if key in options}
    if moves.get("max_step", 0.002) > 0.002:
        raise ValueError("Maximum RLS move is 2 mm per rail")
    initial_j = rw.inertia_matrix * np.outer(_IMU_TO_AMB, _IMU_TO_AMB)
    return MassBalanceRLS(cal, initial_j, positions, settings=RLSSettings(**options),
                          desired_com=_IMU_TO_AMB * desired_com, **moves)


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
        self.kind = "mpc"  # controller of the goal, a CONTROLLERS value
        self.post_balance = False  # MPC model preset
        self.weights = None  # weights of the goal, None for the controller's defaults
        self.z_settings = None  # Z settings of the goal, None for Z_SETTINGS
        self.mode = amb_control_pb2.AMB_XY
        self.acc = MASS_ACC
        self.control = None  # MassBalanceMPC or MassBalanceLQI of the goal, None while centering
        self.zeroing = False
        self.homing = False
        self.center_deadline = 0.0  # time.monotonic centering must be done by
        self.next_step = 0.0  # time.monotonic of the next controller step
        self.last_step = None
        self.tracking = True
        self.targets = []
        self.busy = []  # masses that refused the last targets, still moving
        self.busy_since = 0.0  # time.monotonic of the step whose targets they refused
        self.d_good = [math.nan] * 4  # newest position read of each mass (m), see _fault
        self.nan_since = {}  # mass index: time.monotonic its reads started failing
        self.reason = ""

        self.seq = 0
        self.status_topic = Topic()

        # newest (message, time.monotonic when it came) per hardware stream, None until the first
        self.newest = {"attitude": None, "masses": None}
        self.wheel_telemetry = None
        self.rls_samples = None
        self.rls_sample_start = math.inf
        self.running = True
        self.streams = {}
        for name, subscribe, request in (
            ("attitude", self.hardware.SubscribeAttitude, hardware_pb2.AttitudeSubscribeRequest()),
            ("masses", self.hardware.SubscribeMassDist, hardware_pb2.MassDistSubscribeRequest()),
            ("wheels", self.hardware.SubscribeRWTele, hardware_pb2.RWTeleSubscribeRequest()),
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
            self.control = None
        self.running = False
        for stream in list(self.streams.values()):
            stream.cancel()
        self.channel.close()

    # ---- goals, from the gRPC workers ----

    def start_goal(self, setpoint, kind="mpc", post_balance=False, zero_masses=False, home_all=False, weights=None,
                   mode=amb_control_pb2.AMB_XY, acc=0, z_settings=None, rls_settings=None):
        """Starts a Balance goal with a new controller, it replaces the one running.
        With a mass under START_MIN_D, all 4 go to D0_CENTER first

        Args:
            setpoint (tuple): roll, pitch to hold (rad)
            kind (str): "mpc" or "lqi", see CONTROLLERS
            post_balance (bool): MPC only, the "XY pre-balanced" model preset
            zero_masses (bool): stop balancing and move all four to absolute zero
            home_all (bool): use the driver's go-home command instead of absolute moves
            weights (dict, optional): normal MPC or LQI, keys of MPC_WEIGHTS, None for
                the controller's defaults (MPC_WEIGHTS, LQI_WEIGHTS)
            acc (int): 1-255, 0 keeps the legacy acceleration 64
            z_settings (dict, optional): Z mode, keys of Z_SETTINGS, None for the defaults

        Returns:
            int: the goal id, for end_goal and to match the statuses

        Raises:
            GoalRefused: a fault is there now, or a centering move was refused
            ValueError: unusable weights, nothing changed (the running goal goes on)
        """
        if not isinstance(acc, int) or not 0 <= acc <= 255:
            raise ValueError("acc must be an integer 1-255, or 0 for the default 64")
        with self.lock:
            zero_masses = zero_masses or home_all
            rls = mode == amb_control_pb2.AMB_RLS and not zero_masses
            fault = self._fault() or (self._rls_fault() if rls else "")
            if fault:
                raise GoalRefused(fault)
            d_now = list(self.d_good)
            centering = zero_masses or (not rls and min(d_now) < START_MIN_D)
            # built before anything changes, so bad weights leave the running goal
            # alone. A centering goal builds it again where the masses arrive
            control = None
            if rls:
                control = _rls_controller(rls_settings, d_now)
            elif not zero_masses:
                control = _controller(kind, [D0_CENTER] * 4 if centering else d_now,
                                      post_balance, weights, mode, z_settings)
            if zero_masses or rls:
                self._stop("settling masses for RLS" if rls else "moving masses to zero")
                if "MassStop failed" in self.reason:
                    raise GoalRefused(self.reason)
            error = self._keepalive()
            if error:
                self._stop(error)
                raise GoalRefused(error)
            self.kind, self.post_balance, self.weights = kind, post_balance, weights
            self.z_settings = z_settings
            self.mode = mode
            self.acc = acc or MASS_ACC
            self.control = None
            self.zeroing = zero_masses
            self.homing = home_all
            self.busy = []  # refusals of an older goal are not retried with these targets
            if centering:
                center = 0.0 if zero_masses else D0_CENTER
                error = self._home_masses() if home_all else self._move_masses([center] * 4)
                if error:
                    self._stop(error)
                    raise GoalRefused(f"centering: {error}")
                self.center_deadline = time.monotonic() + (ZERO_TIMEOUT if zero_masses else CENTER_TIMEOUT)
            else:
                self.control = control
            self.goal += 1
            if not zero_masses:  # what the operator sent, to read a run back from the journal
                z_text = f", z settings {z_settings or 'default'}" if mode == amb_control_pb2.AMB_Z else ""
                print(f"goal {self.goal} start: {kind} {amb_control_pb2.AMBMode.Name(mode)}"
                      f"{' XY pre-balanced' if post_balance else ''}, acc {self.acc}, setpoint deg "
                      f"{[round(math.degrees(a), 2) for a in setpoint]}, weights {weights or 'default'}{z_text}",
                      flush=True)
            self.state, self.setpoint = BALANCE, setpoint
            self.next_step = time.monotonic()  # the first step on the next tick
            self.last_step = None
            self.tracking, self.targets, self.reason = True, [0.0] * 4 if zero_masses else [], ""
            self.rls_samples = AlignedSamples() if rls else None
            if rls:
                self.tracking = False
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
        print(f"goal {self.goal} stopped: {reason}", flush=True)
        self.state, self.reason = STOP, reason
        self.rls_samples = None
        if isinstance(self.control, MassBalanceRLS) and self.control.phase not in (Phase.COMPLETE, Phase.FAILED):
            self.control.stop(reason)
        self.zeroing = False
        self.homing = False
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
        identified = isinstance(self.control, MassBalanceZ) and self.control.com_est is not None
        positions = _positions(self.newest['masses'][0]) if self.newest['masses'] is not None else []
        valid_positions = len(positions) == 4 and all(math.isfinite(d) for d in positions)
        nominal = center_of_mass(positions) if valid_positions else []
        if identified and valid_positions:
            com = self.control.com_est + nominal - center_of_mass(self.control.com_positions)
        else:
            com = nominal
        identified = identified and valid_positions
        z = self.control if isinstance(self.control, MassBalanceZ) else None
        rls = self.control if isinstance(self.control, MassBalanceRLS) else None
        if rls is not None:
            identified = rls.estimator.converged
            com = _IMU_TO_AMB * rls.estimator.com_est if rls.estimator.windows else ()
            if valid_positions:
                nominal = _IMU_TO_AMB * nominal
        status = amb_control_pb2.AMBStatus(
            state=self.state,
            reason=self.reason,
            goal=self.goal,
            cycle=self.control.cycle if self.control else 0,
            tracking=self.tracking,
            roll_est=ROLL_SIGN * x_est[0],
            pitch_est=PITCH_SIGN * x_est[1],
            targets=self.targets,
            centering=self.state == BALANCE and self.control is None and not self.zeroing,
            zeroing=self.zeroing,
            homing=self.homing,
            busy=self.busy,
            controller=next(k for k, v in CONTROLLERS.items() if v == self.kind),
            mode=self.mode,
            com_est=com,
            com_identified=identified,
            acc=self.acc,
            com_nominal=nominal,
            z_batch_s=z.batch_elapsed if z else 0.0,
            z_samples=len(z.rows) if z else 0,
            z_rank=z.rank if z else 0,
            z_condition=z.condition if z else 0.0,
            z_tilt_span=z.tilt_span() if z else (),
            z_note=z.note if z else "",
            z_result=z.result if z else "",
            z_batch_target_s=z.batch_s if z else 0.0,
            z_period_s=z.period if z else 0.0,
            z_kr=z.kr if z is not None else (),
        )
        if rls is not None:
            est = rls.estimator
            status.rls.CopyFrom(amb_control_pb2.RlsStatus(
                phase=rls.phase.value, detail=rls.reason, rank=est.rank, windows=est.windows,
                adjustments=rls.rounds, com_std=est.std[6:] if est.windows else (),
                inertia=_RLS_INERTIA_SIGNS * est.theta[:6] if est.windows else (),
            ))
        status.header.stamp.FromNanoseconds(time.time_ns())
        status.header.seq = self.seq
        return status

    # ---- control timer ----

    def control_callback(self):
        """Faults, the controller step when due, then publishes the status. Never
        raises: the timer would stop for good with the masses still moving"""
        with self.lock:
            try:
                self._step()
            except Exception as error:
                self._stop(f"control error: {error!r}")
            self.seq += 1
            self.status_topic.publish(self._status())

    def _step(self):
        """Checks the faults, runs the controller step when it is due. Caller holds self.lock"""
        if self.state == STOP:
            return
        fault = self._fault()
        if fault:
            self._stop(fault)
            return
        error = self._keepalive()
        if error:
            self._stop(error)
            return
        now = time.monotonic()
        d_now = list(self.d_good)
        if self.zeroing:
            if max(abs(d) for d in d_now) <= ZERO_TOL:
                self._stop("Home all complete" if self.homing else "masses at zero")
            elif now > self.center_deadline:
                self._stop(f"zeroing: the masses did not reach zero in {ZERO_TIMEOUT:.0f} s")
            elif self.busy and now >= self.next_step:
                self.next_step = now + PLANT_T_MPC_PRESET
                error = self._move_masses(self.targets)
                if error:
                    self._stop(error)
            return
        if self.control is None:  # centering
            if max(abs(d - D0_CENTER) for d in d_now) <= CENTER_TOL:
                self.control = _controller(self.kind, d_now, self.post_balance, self.weights, self.mode,
                                           self.z_settings)
                self.next_step = now
                self.busy = []  # the centering targets are reached, nothing to retry
            elif now > self.center_deadline:
                self._stop(f"centering: the masses did not reach {D0_CENTER} m in {CENTER_TIMEOUT:.0f} s")
            return
        if isinstance(self.control, MassBalanceRLS):
            self._step_rls(d_now, now)
            return
        if self.busy:
            # a servo refused its target while still moving to an older one. Planning on
            # top of a refused target queues stale moves (rig 2026-11-10: masses 10 mm
            # behind for 10 s), so retry every tick and plan only once all 4 took theirs
            self.tracking = False
            error = self._move_masses(self.targets, self.busy)
            if error:
                self._stop(error)
            elif not self.busy:
                print(f"goal {self.goal} masses took their targets {now - self.busy_since:.1f} s late", flush=True)
                self.next_step = max(self.next_step, now + self._period())  # the accepted move runs first
            return
        if now < self.next_step:
            return
        period = self._period()
        self.next_step = now + period
        dt = period if self.last_step is None else now - self.last_step
        self.last_step = now

        att = self.newest["attitude"][0]
        measured = [ROLL_SIGN * att.roll, PITCH_SIGN * att.pitch, ROLL_SIGN * att.x_rate,
                    PITCH_SIGN * att.y_rate, att.z_rate]  # the z rate only feeds the KF
        setpoint = (ROLL_SIGN * self.setpoint[0], PITCH_SIGN * self.setpoint[1])
        targets, self.tracking = self.control.step(d_now, measured, setpoint, dt=dt)
        self.targets = [float(d) for d in targets]
        error = self._move_masses(self.targets)
        # one line per step for the journal, to look at a run afterwards
        print(f"goal {self.goal} {self.kind} step {self.control.cycle}: roll {math.degrees(att.roll):+.2f} "
              f"pitch {math.degrees(att.pitch):+.2f} deg, rates {math.degrees(att.x_rate):+.2f} "
              f"{math.degrees(att.y_rate):+.2f} deg/s, masses mm {[round(d * 1000, 1) for d in d_now]}, "
              f"targets mm {[round(d * 1000, 1) for d in self.targets]}, tracking {self.tracking}, "
              f"busy {self.busy}", flush=True)
        self.busy_since = now
        if error:
            self._stop(error)

    def _rls_fault(self):
        now = time.time()
        att = self.newest["attitude"][0]
        wheels = self.wheel_telemetry
        for name, msg in (("attitude", att), ("wheel", wheels)):
            if msg is None or abs(now - msg.header.stamp.ToNanoseconds() / 1e9) > 0.1:
                return f"RLS requires fresh {name} telemetry"
        if not all(math.isfinite(v) for v in (att.yaw, att.x_rate, att.y_rate, att.z_rate)):
            return "Invalid RLS attitude or body rates"
        if max(abs(att.roll), abs(att.pitch)) > math.radians(30):
            return "RLS tilt exceeds 30 degrees"
        try:
            rpm = _wheel_rpm(wheels)
        except ValueError as error:
            return str(error)
        if not all(abs(v) < 7000 for v in rpm):
            return "RLS wheel RPM is invalid or at the 7000 rpm limit"
        if not all(math.isfinite(v) for v in _positions(self.newest["masses"][0])):
            return "RLS requires all four encoder positions"
        return ""

    def _step_rls(self, positions, now):
        fault = self._rls_fault()
        if fault:
            self._stop(fault)
            return
        control, samples = self.control, self.rls_samples
        was_estimating = control.phase == Phase.ESTIMATING
        if was_estimating:
            for _ in range(256):  # bound work by the sample buffer capacity
                sample = samples.pop()
                if sample is None:
                    break
                stamp, rpy, rates, rpm = sample
                if stamp >= self.rls_sample_start:
                    # Conjugating the ZYX rotation by the Y half-turn reverses roll and yaw.
                    control.observe(stamp, _IMU_TO_AMB * rpy, _IMU_TO_AMB * rates, rpm)
        targets = control.tick(positions, now, commands_accepted=not self.busy)
        self.tracking = control.phase == Phase.ESTIMATING
        if self.tracking and not was_estimating:
            self.rls_sample_start = time.time()
            samples.clear()
        if control.phase in (Phase.COMPLETE, Phase.FAILED):
            self._stop(control.reason)
        elif targets is not None or self.busy:
            if targets is not None:
                self.targets = targets.tolist()
            error = self._move_masses(self.targets, self.busy or (1, 2, 3, 4))
            if error:
                self._stop(error)

    def _period(self):
        """s between the controller steps of the goal"""
        if self.mode == amb_control_pb2.AMB_Z:
            return self.control.period if isinstance(self.control, MassBalanceZ) else Z_SETTINGS["period_s"]
        if self.kind == "mpc":
            return PLANT_T_MPC_PRESET if self.post_balance else PLANT_T_MPC
        return PLANT_T_LQI

    def _keepalive(self):
        """Refreshes the hardware mass lease while Balance runs. Caller holds self.lock."""
        try:
            self.hardware.MassKeepalive(hardware_pb2.MassKeepaliveCommand(), timeout=COMMAND_TIMEOUT)
        except grpc.RpcError as error:
            return f"MassKeepalive: {error.code().name} {error.details()}"
        return ""

    def _move_masses(self, targets, motors=(1, 2, 3, 4)):
        """Sends the targets as absolute moves. A mass that does not take its
        target is listed in self.busy and goes on to its last one: a servo still
        moving refuses it, a reply broken by noise on the bus (seen on the rig:
        fb 01 f5 01 72, one bit off) fails it. _step sends it again every tick.
        A servo that is really gone stops the goal through _fault, its position
        reads stop. Caller holds self.lock

        Args:
            targets (list): m, mass 1-4
            motors (iterable): the masses to send to, 1-4

        Returns:
            str: the error when the hardware node itself is gone, empty otherwise
        """
        self.busy = []
        for motor_id in list(motors):
            target = targets[motor_id - 1]
            try:
                self.hardware.SetMassPosition(hardware_pb2.MassPositionCommand(
                    motor_id=motor_id, position=target, speed=MASS_SPEED, acc=self.acc,
                ), timeout=COMMAND_TIMEOUT)
            except grpc.RpcError as error:
                if error.code() in (grpc.StatusCode.FAILED_PRECONDITION, grpc.StatusCode.UNAVAILABLE) \
                        and "servo" in (error.details() or ""):
                    self.busy.append(motor_id)
                    continue
                return f"SetMassPosition {motor_id}: {error.code().name} {error.details()}"
        return ""

    def _home_masses(self):
        """Reuse the hardware node's MKS 0x91 home command for all four motors."""
        self.busy = []
        try:
            self.hardware.MassGoHome(hardware_pb2.MassGoHomeCommand(), timeout=COMMAND_TIMEOUT)
        except grpc.RpcError as error:
            return f"Home all: {error.code().name} {error.details()}"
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
            # The nodes share the rig clock; a repeated publish is not a new device read.
            source_age = time.time() - newest[0].header.stamp.ToNanoseconds() / 1e9
            if abs(source_age) > STREAM_TIMEOUT:
                return f"stale {name} from the hardware node, source age {source_age:.3f} s"

        att = self.newest["attitude"][0]
        if not (abs(att.roll) <= MAX_TILT and abs(att.pitch) <= MAX_TILT):  # also catches NaN
            return (f"tilt roll {math.degrees(att.roll):.1f} pitch {math.degrees(att.pitch):.1f} deg, "
                    f"limit +-{math.degrees(MAX_TILT):.0f}")
        for k, d in enumerate(_positions(self.newest["masses"][0])):
            if math.isnan(d):
                # one missed read on the shared bus is NaN for one sample, the
                # step uses the last good one like the app did
                since = self.nan_since.setdefault(k, now)
                if math.isnan(self.d_good[k]) or now - since > STREAM_TIMEOUT:
                    return f"mass {k + 1}: servo did not answer for {STREAM_TIMEOUT} s"
                continue
            self.nan_since.pop(k, None)
            if not -RAIL_MARGIN <= d <= D_MAX + RAIL_MARGIN:
                return f"mass {k + 1} at {d:.3f} m, off the rail 0-{D_MAX} m"
            self.d_good[k] = d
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
                    if name == "wheels":
                        self.wheel_telemetry = msg
                    else:
                        self.newest[name] = (msg, time.monotonic())
                    samples = self.rls_samples
                    if samples is not None and name in ("attitude", "wheels"):
                        stamp = msg.header.stamp.ToNanoseconds() / 1e9
                        try:
                            if name == "wheels":
                                samples.add_wheels(stamp, _wheel_rpm(msg))
                            else:
                                samples.add_attitude(stamp, (msg.roll, msg.pitch, msg.yaw),
                                                     (msg.x_rate, msg.y_rate, msg.z_rate))
                        except ValueError:
                            continue  # _rls_fault reports invalid live telemetry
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
        return self._execute(request, context)

    def SubscribeStatus(self, request, context):
        seq = 0
        while context.is_active():
            status = self.node.status_topic.wait_next(seq)
            if status is not None:
                seq = status.header.seq
                yield status

    def ZeroMasses(self, request, context):
        """Absolute zero moves use the same lease, faults and cancellation as Balance."""
        return self._execute(amb_control_pb2.AMBGoal(), context, zero_masses=True)

    def HomeAll(self, request, context):
        return self._execute(amb_control_pb2.AMBGoal(), context, home_all=True)

    def _execute(self, request, context, zero_masses=False, home_all=False):
        setpoint = (request.roll, request.pitch)
        if request.mode not in (amb_control_pb2.AMB_XY, amb_control_pb2.AMB_Z, amb_control_pb2.AMB_RLS):
            context.abort(grpc.StatusCode.INVALID_ARGUMENT, "mode must be xy, z or rls")
        if request.controller not in CONTROLLERS:
            context.abort(grpc.StatusCode.INVALID_ARGUMENT, f"controller {request.controller}, expected AMB_MPC or AMB_LQI")
        if not all(abs(angle) < MAX_TILT for angle in setpoint):  # also catches NaN
            context.abort(grpc.StatusCode.INVALID_ARGUMENT,
                          f"setpoint {setpoint} rad, expected within +-{MAX_TILT:.3f}")
        try:
            goal = self.node.start_goal(setpoint, CONTROLLERS[request.controller], request.post_balance,
                                        zero_masses, home_all, _weights(request), request.mode, request.acc,
                                        _z_settings(request), request.rls if request.HasField("rls") else None)
        except GoalRefused as error:
            context.abort(grpc.StatusCode.FAILED_PRECONDITION, str(error))
        except ValueError as error:
            context.abort(grpc.StatusCode.INVALID_ARGUMENT, str(error))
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
        """Unary: stops the masses once"""
        return self.node.stop()


def main():
    """Runs the node and its gRPC server until Ctrl+C"""
    node = AMBControlNode()
    servicer = AMBControlServicer(node)
    servers = serve(lambda server: amb_control_pb2_grpc.add_AMBControlServiceServicer_to_server(servicer, server), GRPC_PORT, options=SERVER_OPTIONS)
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
