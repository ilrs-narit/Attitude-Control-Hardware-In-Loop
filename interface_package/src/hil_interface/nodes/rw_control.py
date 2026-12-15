"""Reaction wheel control node of the hardware-in-the-loop rig over gRPC.

A client of the hardware node (attitude and wheel telemetry in, wheel torques
out) and a gRPC server for the UI (goals in, status out). Runs the PD
controller selected per goal (PD, LQR, MPC, exMPC, SDRE or NMPC) at 50 Hz. Run it from interface_package/,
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
    control timer (control_callback)   one controller step (or the Manual torques) and one SetRWTorque, 50 Hz
    2 listener threads                 the newest Attitude and RWTele from the hardware node
    1 solver thread per SDRE / NMPC    drives its solver process at 10 Hz, the timer holds the newest result;
                                       a solve over SOLVER_PERIOD is reported (solver_overrun), not a fault
    gRPC workers                       one per open Execute stream or unary call
"""

import math
import multiprocessing
import threading
import time

import grpc
import numpy as np
import quaternion

from ..grpc_gen import hardware_pb2, hardware_pb2_grpc, rw_control_pb2, rw_control_pb2_grpc
from ..common import SERVER_OPTIONS, Timer, Topic, euler_to_quaternion, serve
from ..control import nonlinear_worker
from ..control.reaction_wheel import ReactionWheelControl

GRPC_PORT = 50052
HARDWARE_HOST = "localhost:50051"
CONTROL_PERIOD = 0.02  # s, 50 Hz, the hardware node still publishes at 200 Hz
# exMPC horizon when tools/build_exmpc.py saved a solution for the applied
# weights (control/exmpc_solutions/), otherwise N = 1, solved exactly at Apply
EXMPC_N = 3
SOLVER_PERIOD = 0.1  # s, SDRE and NMPC solve at 10 Hz, the 50 Hz loop holds the newest torque between
# s, safety stop only: no converged SDRE or NMPC torque for this long (also the
# first of a goal, 0 Nm until then) is a fault. A solve longer than SOLVER_PERIOD
# is no fault: the loop holds the last torque and the status reports the overrun
SOLVER_SAFETY_TIMEOUT = 2.0
SOLVER_SETUP_TIMEOUT = 25.0  # s for a solver process to start and do its first solve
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
SDRE, NMPC = rw_control_pb2.RW_SDRE, rw_control_pb2.RW_NMPC


class GoalRefused(Exception):
    """A goal that cannot start, the message says why"""


def default_sdre():
    """The weights of NonLinearReactionWheelControl, at the rig torque limit"""
    return rw_control_pb2.SDRESettings(q=[10, 10, 10, 5, 5, 5], r=[1] * 4, tau_max=MAX_TORQUE_NM)


def default_nmpc():
    """The weights of NonLinearReactionWheelControl, at the rig limits, rate limits off"""
    return rw_control_pb2.NMPCSettings(w_q=200, q_w=[50] * 3, r=[1] * 4, w_h=1e-3, tau_max=MAX_TORQUE_NM,
                                       rpm_max=6000, rate_max=[0] * 3, du_max=[0] * 4)


def sdre_error(s):
    """
    Args:
        s (rw_control_pb2.SDRESettings): from the UI

    Returns:
        str: what is wrong, empty if nothing
    """
    if len(s.q) != 6 or len(s.r) != 4 or not all(math.isfinite(v) and v > 0 for v in (*s.q, *s.r)):
        return "SDRE: expected six positive Q and four positive R"
    if not 0 < s.tau_max <= MAX_TORQUE_NM:
        return f"SDRE: torque limit must be above 0 and at most {MAX_TORQUE_NM} Nm"
    return ""


def nmpc_error(s):
    """
    Args:
        s (rw_control_pb2.NMPCSettings): from the UI

    Returns:
        str: what is wrong, empty if nothing
    """
    if len(s.q_w) != 3 or len(s.r) != 4 or not all(math.isfinite(v) and v > 0 for v in (s.w_q, *s.q_w, *s.r)):
        return "NMPC: expected positive attitude weight, three rate weights and four R"
    if not (math.isfinite(s.w_h) and s.w_h >= 0):
        return "NMPC: momentum weight must be 0 or above"
    if not 0 < s.tau_max <= MAX_TORQUE_NM:
        return f"NMPC: torque limit must be above 0 and at most {MAX_TORQUE_NM} Nm"
    if not 0 < s.rpm_max < MAX_WHEEL_RPM:
        return f"NMPC: wheel speed limit must be above 0 and below {MAX_WHEEL_RPM} rpm"
    if len(s.rate_max) != 3 or len(s.du_max) != 4 or not all(
            math.isfinite(v) and v >= 0 for v in (*s.rate_max, *s.du_max)):
        return "NMPC: expected three rate limits and four torque-step limits, 0 or above (0: off)"
    return ""


def mpc_limits_error(s):
    """
    Args:
        s (rw_control_pb2.MPCLimits): from the UI

    Returns:
        str: what is wrong, empty if nothing
    """
    if len(s.u_min) != 4 or len(s.u_max) != 4:
        return "MPC: expected four minimum and four maximum torques"
    for wheel, (low, high) in enumerate(zip(s.u_min, s.u_max), 1):
        # written so NaN fails: 0 Nm must stay reachable; min = max = 0 holds that wheel at 0 Nm
        if not -MAX_TORQUE_NM <= low <= 0 <= high <= MAX_TORQUE_NM:
            return f"MPC wheel {wheel}: need -{MAX_TORQUE_NM} <= min <= 0 <= max <= {MAX_TORQUE_NM} Nm"
    return ""


def plain_settings(kind, s):
    """
    Args:
        kind: SDRE or NMPC
        s: rw_control_pb2.SDRESettings or NMPCSettings

    Returns:
        dict: the fields for the solver process
    """
    if kind == SDRE:
        return {"q": list(s.q), "r": list(s.r), "tau_max": s.tau_max}
    return {"w_q": s.w_q, "q_w": list(s.q_w), "r": list(s.r), "w_h": s.w_h, "tau_max": s.tau_max,
            "rpm_max": s.rpm_max, "rate_max": list(s.rate_max), "du_max": list(s.du_max)}


class NonlinearSolver:
    """SDRE or NMPC in its own process (control/nonlinear_worker.py), driven by
    one thread here, so a slow or crashing solve never holds the control lock
    or takes the node down. Only converged torques of the current goal are kept."""

    def __init__(self, kind, settings):
        """Starts the process and waits for its first solve

        Args:
            kind: SDRE or NMPC
            settings: rw_control_pb2.SDRESettings or NMPCSettings, already checked

        Raises:
            ValueError: the solver cannot run
        """
        self.kind = kind
        context = multiprocessing.get_context("spawn")  # never fork a process with gRPC threads
        self.conn, child = context.Pipe()
        name = nonlinear_worker.SDRE if kind == SDRE else nonlinear_worker.NMPC
        self.process = context.Process(target=nonlinear_worker.run, daemon=True, args=(
            child, name, plain_settings(kind, settings), SOLVER_PERIOD, MAX_TORQUE_NM))
        self.process.start()
        child.close()
        try:
            if not self.conn.poll(SOLVER_SETUP_TIMEOUT):
                raise ValueError(f"solver not ready in {SOLVER_SETUP_TIMEOUT} s")
            status, value = self.conn.recv()
            if status != "ready":
                raise ValueError(value)
        except EOFError:
            self._end_process()
            raise ValueError("solver process stopped during setup") from None
        except ValueError:
            self._end_process()
            raise
        self.wheel_inertia = value
        self.lock = threading.Lock()
        self.wake = threading.Event()
        self.job = self.pending = self.result = None
        self.error = self.failure = ""  # failure: the process is gone, a new goal does not clear it
        self.generation = 0
        self.started = time.monotonic()
        self.solve_time = 0.0  # s, the last solve of this goal, 0 before the first
        self.solving_since = None  # time.monotonic when the solve in progress started, None when idle
        self.overruns = 0  # solves of this goal longer than SOLVER_PERIOD
        self.running = True
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()

    @property
    def alive(self):
        return self.thread.is_alive() and not self.failure

    def reset(self):
        """A new goal: results of the one before no longer count"""
        with self.lock:
            self.generation += 1
            self.job = self.result = None
            self.error = ""
            self.started = time.monotonic()
            self.solve_time, self.overruns = 0.0, 0

    def configure(self, settings):
        """New settings, applied before the next solve"""
        with self.lock:
            self.pending = plain_settings(self.kind, settings)

    def submit(self, q_c, w_c, q_d, h):
        """The newest measurement, replaces one not started yet"""
        with self.lock:
            self.job = (self.generation, time.monotonic(), quaternion.as_float_array(q_c),
                        list(w_c), quaternion.as_float_array(q_d), h)
        self.wake.set()

    def latest(self):
        """
        Returns:
            tuple: ((torques, measurement time) or None, error text, goal start time)
        """
        with self.lock:
            return self.result, self.failure or self.error, self.started

    def timing(self):
        """
        Returns:
            tuple: (solve time [s]: the last one, or the one in progress when it
            already took longer; overrunning now (bool); overruns of this goal)
        """
        with self.lock:
            solve_time = self.solve_time
            if self.solving_since is not None:
                solve_time = max(solve_time, time.monotonic() - self.solving_since)
            return solve_time, solve_time > SOLVER_PERIOD, self.overruns

    def close(self):
        """Ends the thread and the process, does not wait for them"""
        self.running = False
        self.wake.set()

    def _end_process(self):
        try:
            self.conn.send(None)
        except (BrokenPipeError, EOFError, OSError):
            pass
        self.process.join(0.5)
        if self.process.is_alive():
            self.process.terminate()
            self.process.join(1.0)
        self.conn.close()

    def _exchange(self, request):
        """
        Returns:
            tuple: the reply, None when closed while waiting

        Raises:
            EOFError: the process is gone
        """
        self.conn.send(request)
        while not self.conn.poll(0.05):
            if not self.running:
                return None
            if not self.process.is_alive():
                raise EOFError
        return self.conn.recv()

    def _run(self):
        seen = None
        next_at = 0.0
        try:
            while True:
                self.wake.wait()
                # at most one solve per SOLVER_PERIOD, then on the newest measurement
                time.sleep(max(0.0, next_at - time.monotonic()))
                with self.lock:
                    self.wake.clear()
                    job, self.job = self.job, None
                    pending, self.pending = self.pending, None
                if not self.running:
                    return
                if job is None:
                    continue
                generation, measured, q_c, w_c, q_d, h = job
                solve_start = time.monotonic()
                next_at = solve_start + SOLVER_PERIOD
                with self.lock:
                    self.solving_since = solve_start
                reply = self._exchange(("solve", pending, generation != seen, q_c, w_c, q_d, h))
                seen = generation
                if reply is None:
                    return
                with self.lock:
                    self.solving_since = None
                    if generation != self.generation:
                        continue
                    self.solve_time = time.monotonic() - solve_start
                    self.overruns += self.solve_time > SOLVER_PERIOD
                    # not converged: the last good torque, SOLVER_SAFETY_TIMEOUT stops a lasting failure
                    if reply[0] == "ok":
                        self.result = (reply[1], measured)
                    elif reply[0] == "error":
                        self.error = reply[1]
        except (EOFError, BrokenPipeError, OSError):
            with self.lock:
                self.failure = "solver process stopped"
        finally:
            self._end_process()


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
        self.exmpc_choice = rw_control_pb2.EXMPC_AUTO
        self.nonlinear_settings = {SDRE: default_sdre(), NMPC: default_nmpc()}
        self.mpc_limits = rw_control_pb2.MPCLimits(u_min=[-MAX_TORQUE_NM] * 4, u_max=[MAX_TORQUE_NM] * 4)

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
            solvers = [p for p in self.prepared.values() if isinstance(p, NonlinearSolver)]
            self._clear_prepared()
        for solver in solvers:
            solver.thread.join(timeout=3.0)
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
                if controller in (MPC, EXMPC, SDRE, NMPC) and controller not in self.prepared:
                    raise GoalRefused("Apply this controller's weights before starting")
                if controller in (SDRE, NMPC):
                    self.prepared[controller].reset()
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
            np.ndarray: the 4x6 LQR gain of the 50 Hz model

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

    def set_controller_weights(self, kind, weights, exmpc_choice=rw_control_pb2.EXMPC_AUTO):
        """New LQR, MPC or exMPC weights, used from the next goal with that controller

        Args:
            exmpc_choice: exMPC only, rw_control_pb2.ExmpcChoice

        Raises:
            ValueError: no formulation for these weights, or EXMPC_SAVED_N3
                without a saved solution for them; the old one stays
        """
        if kind == LQR:
            self.set_lqr_weights(weights)
            return
        with self.config_lock:
            candidate = self._formulate(kind, weights, exmpc_choice, self.failed)
            with self.lock:
                self.prepared[kind] = candidate
                self.controller_weights[kind] = tuple(weights)
                if kind == EXMPC:
                    self.exmpc_choice = exmpc_choice

    def _formulate(self, kind, weights, exmpc_choice, failed):
        """An MPC or exMPC for the working wheels. Caller holds self.config_lock

        Args:
            kind: MPC or EXMPC
            weights (tuple): six Q and four R
            exmpc_choice: exMPC only, rw_control_pb2.ExmpcChoice
            failed (tuple): the 4 Wheel Fail flags

        Returns:
            ReactionWheelControl: formulated, ready for MPC_controller or exMPC_controller

        Raises:
            ValueError: no formulation for these weights and wheels
        """
        candidate = ReactionWheelControl(sf=round(1 / CONTROL_PERIOD))
        candidate.use_wheels(tuple(k + 1 for k, fail in enumerate(failed) if not fail))
        q, r = np.diag(weights[:6]), np.diag(weights[6:])
        try:
            if kind == MPC:
                candidate.MPC_formulation(q, r, N=10, u_max=list(self.mpc_limits.u_max),
                                          u_min=list(self.mpc_limits.u_min))
            elif exmpc_choice == rw_control_pb2.EXMPC_EXACT_N1:
                candidate.exMPC_formulation(q, r, N=1)
                print("exMPC: N=1 as chosen", flush=True)
            else:
                try:  # a PWA saved by tools/build_exmpc.py, never solved here (Julia, minutes)
                    candidate.exMPC_formulation(q, r, N=EXMPC_N, solve=False)
                    print(f"exMPC: N={EXMPC_N} from {candidate.exmpc_file.name}", flush=True)
                except FileNotFoundError:
                    if exmpc_choice == rw_control_pb2.EXMPC_SAVED_N3:
                        candidate = None
                    else:
                        candidate.exMPC_formulation(q, r, N=1)
                        print(f"exMPC: no saved N={EXMPC_N} solution for these weights, using N=1", flush=True)
        except Exception as error:
            raise ValueError(f"controller formulation failed: {error}") from error
        if candidate is None:
            raise ValueError(f"no saved N={EXMPC_N} pdaqp solution for these weights; "
                             "solve one with tools/build_exmpc.py or choose Auto or N=1")
        return candidate

    def set_mpc_limits(self, limits):
        """New online MPC torque limits, kept across Apply and Wheel Fail changes.
        A prepared MPC uses them from its next step

        Args:
            limits (rw_control_pb2.MPCLimits): checked by the caller
        """
        kept = rw_control_pb2.MPCLimits()
        kept.CopyFrom(limits)
        with self.config_lock, self.lock:  # the control step uses the QP under self.lock
            if MPC in self.prepared:
                self.prepared[MPC].MPC_set_input_limits(list(kept.u_max), list(kept.u_min))
            self.mpc_limits = kept

    def set_nonlinear_settings(self, kind, settings):
        """New SDRE or NMPC settings. The first call starts the solver process
        and tries one solve; later calls reach it before its next solve

        Args:
            kind: SDRE or NMPC
            settings: rw_control_pb2.SDRESettings or NMPCSettings, checked by the caller

        Raises:
            ValueError: the solver cannot run, the old settings stay
        """
        kept = type(settings)()
        kept.CopyFrom(settings)
        with self.config_lock:
            solver = self.prepared.get(kind)
            if solver is None or not solver.alive:
                fresh = NonlinearSolver(kind, kept)  # takes seconds, no lock: the running goal goes on
                with self.lock:
                    if solver is not None:
                        solver.close()
                    self.prepared[kind] = fresh
                    self.nonlinear_settings[kind] = kept
            else:
                with self.lock:
                    self.nonlinear_settings[kind] = kept
                solver.configure(kept)

    def _clear_prepared(self):
        """Caller holds self.lock"""
        for prepared in self.prepared.values():
            if isinstance(prepared, NonlinearSolver):
                prepared.close()
        self.prepared.clear()

    def set_failures(self, failed):
        """New Wheel Fail flags. The running goal goes on: failed wheels get 0 Nm
        from the next step (see _step), whatever the controller. PD, LQR and an
        applied MPC / exMPC are rebuilt for the working wheels from their
        settings; one that cannot be (two working wheels leave an axis without
        control) keeps its old model. SDRE and NMPC keep their 4-wheel model

        Args:
            failed (sequence): 4 flags, True = that wheel gets 0 Nm
        """
        failed = tuple(bool(fail) for fail in failed)
        with self.config_lock:
            with self.lock:
                gains, lqr_weights = self.pd_gains, self.controller_weights[LQR]
                applied = {kind: (self.controller_weights[kind], self.exmpc_choice)
                           for kind in (MPC, EXMPC) if kind in self.prepared}
            candidate = ReactionWheelControl(sf=round(1 / CONTROL_PERIOD))
            candidate.use_wheels(tuple(k + 1 for k, fail in enumerate(failed) if not fail))
            candidate.PD_gain_setter(gains.wn_x, gains.wn_y, gains.wn_z, gains.zeta_x, gains.zeta_y, gains.zeta_z)
            try:
                gain, _, _, _ = candidate.LQR_gain_calculation(np.diag(lqr_weights[:6]), np.diag(lqr_weights[6:]))
                gain = np.asarray(gain, float) if np.all(np.isfinite(gain)) else None
            except Exception as error:  # control raises its own error types
                print(f"Wheel Fail: LQR keeps its old gain: {error}", flush=True)
                gain = None
            rebuilt = {}
            for kind, (weights, choice) in applied.items():
                try:
                    rebuilt[kind] = self._formulate(kind, weights, choice, failed)
                except ValueError as error:
                    print(f"Wheel Fail: {'MPC' if kind == MPC else 'exMPC'} keeps its old model: {error}", flush=True)
            with self.lock:
                self.failed, self.control = failed, candidate
                if gain is not None:
                    self.lqr_gain = gain
                self.prepared.update(rebuilt)

    def _weights_message(self, kind):
        """The weights in use; for exMPC also its horizon and saved solution. Caller holds self.lock"""
        values = self.controller_weights[kind]
        message = rw_control_pb2.ControllerWeights(controller=kind, q=values[:6], r=values[6:])
        if kind == EXMPC:
            message.exmpc_choice = self.exmpc_choice
        prepared = self.prepared.get(kind) if kind == EXMPC else None
        if prepared is not None:
            message.exmpc_horizon = prepared.exmpc_horizon
            message.exmpc_solution = prepared.exmpc_file.name if prepared.exmpc_file else ""
        return message

    def controller_weights_message(self, kind):
        with self.lock:
            return self._weights_message(kind)

    def settings(self):
        with self.lock:
            return rw_control_pb2.RWSettings(
                gains=self.pd_gains, failed=self.failed,
                weights=[self._weights_message(kind) for kind in self.controller_weights],
                sdre=self.nonlinear_settings[SDRE], nmpc=self.nonlinear_settings[NMPC], mpc_limits=self.mpc_limits)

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
        if self.controller in (SDRE, NMPC) and self.controller in self.prepared:
            status.solve_time, status.solver_overrun, status.solver_overruns = \
                self.prepared[self.controller].timing()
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
            elif self.controller in (SDRE, NMPC):
                u = self._nonlinear_torque(q_c, w_c)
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

    def _nonlinear_torque(self, q_c, w_c):
        """Hands the newest state to the solver thread and takes its newest
        torque. Caller holds self.lock

        Returns:
            np.ndarray: 4 wheel torques [Nm], 0 until the first solve of the goal

        Raises:
            ValueError: the solver failed, or gave no converged torque for
                SOLVER_SAFETY_TIMEOUT s; the step stops the goal. A late solve only
                holds the last torque, the status reports it
        """
        solver = self.prepared[self.controller]
        motors = sorted(self.newest["rwtele"][0].motors, key=lambda m: m.motor_id)
        if len(motors) != 4:
            raise ValueError("SDRE/NMPC need telemetry of all 4 wheels")
        h = solver.wheel_inertia * np.array([m.rpm for m in motors]) * 2 * math.pi / 60
        solver.submit(q_c, list(w_c), self.q_d, h)
        result, error, started = solver.latest()
        now = time.monotonic()
        if error:
            raise ValueError(error)
        if result is None:
            if now - started > SOLVER_SAFETY_TIMEOUT:
                raise ValueError(f"safety stop: no solver result in {SOLVER_SAFETY_TIMEOUT} s")
            return np.zeros(4)
        if now - result[1] > SOLVER_SAFETY_TIMEOUT:
            raise ValueError(f"safety stop: no converged solver result for {SOLVER_SAFETY_TIMEOUT} s")
        return result[0].copy()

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
        if request.controller not in (PD, LQR, MPC, EXMPC, SDRE, NMPC):
            context.abort(grpc.StatusCode.INVALID_ARGUMENT,
                          f"controller {request.controller}, expected PD, LQR, MPC, exMPC, SDRE or NMPC")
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
        if request.exmpc_choice not in rw_control_pb2.ExmpcChoice.values():
            context.abort(grpc.StatusCode.INVALID_ARGUMENT, "unknown exMPC choice")
        try:
            self.node.set_controller_weights(request.controller, values, request.exmpc_choice)
        except ValueError as error:
            context.abort(grpc.StatusCode.INVALID_ARGUMENT, str(error))
        return self.node.controller_weights_message(request.controller)

    def _set_nonlinear(self, kind, request, error, context):
        if error:
            context.abort(grpc.StatusCode.INVALID_ARGUMENT, error)
        try:
            self.node.set_nonlinear_settings(kind, request)
        except ValueError as failure:
            context.abort(grpc.StatusCode.FAILED_PRECONDITION, str(failure))
        return request

    def SetSDRESettings(self, request, context):
        """Unary: SDRE weights and torque limit"""
        return self._set_nonlinear(SDRE, request, sdre_error(request), context)

    def SetNMPCSettings(self, request, context):
        """Unary: NMPC weights and constraints"""
        return self._set_nonlinear(NMPC, request, nmpc_error(request), context)

    def SetMPCLimits(self, request, context):
        """Unary: online MPC torque limits, from the next control step"""
        error = mpc_limits_error(request)
        if error:
            context.abort(grpc.StatusCode.INVALID_ARGUMENT, error)
        self.node.set_mpc_limits(request)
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
