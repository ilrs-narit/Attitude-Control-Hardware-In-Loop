"""Joint inertia/CoM RLS and bounded mass correction, without hardware I/O.

All vectors use ONE right-handed body frame. Parameters are actual symmetric
matrix entries [Jxx,Jyy,Jzz,Jxy,Jxz,Jyz,rx,ry,rz], not negated products of inertia.
Masses must be stationary during each identification round. No true J/CoM is
an estimator input. Calibration must supply total rotating mass, wheel inertia,
rail axes and moving masses; all rig mass defaults come from reaction_wheel.py
in the node adapter.

For constant J and r, a completed non-overlapping window gives H theta = y:
 H = [Delta B(w) + integral(skew(w) B(w)), M integral(skew(g_body))]
 y = -Delta h - integral(skew(w) h),       B(w) j = J w.
 h = wheel_axes @ (wheel_inertia * signed_motor_rpm * 2*pi/60).

Square-root information RLS (lambda=1) includes a finite initial prior. A
SEPARATE data-only QR tests observability. Covariance is transformed back to
physical units. It is approximate: sensor bias, correlated windows and noise in
H are not fully modeled. Thresholds require validation with recorded rig data.
RW excitation belongs to the RW node; this module never generates motor torque.
"""

from collections import deque
from dataclasses import dataclass, field
from enum import Enum
import math

import numpy as np
from scipy.optimize import lsq_linear


def _array(value, shape, name):
    a = np.asarray(value, dtype=float)
    if a.shape != shape or not np.all(np.isfinite(a)):
        raise ValueError(f"{name} must be finite with shape {shape}")
    return a.copy()


def skew(v):
    x, y, z = v
    return np.array([
        [0., -z, y],
        [z, 0., -x],
        [-y, x, 0.],
    ])


def inertia_vector(j):
    return np.array([
        j[0, 0], j[1, 1], j[2, 2],
        j[0, 1], j[0, 2], j[1, 2],
    ])


def inertia_matrix(theta):
    a, b, c, d, e, f = theta[:6]
    return np.array([
        [a, d, e],
        [d, b, f],
        [e, f, c],
    ])


def physical_inertia(j):
    eigen = np.linalg.eigvalsh(j)
    return bool(
        eigen[0] > 0
        and eigen[-1] <= eigen[:2].sum() + 1e-10
    )


def momentum_map(w):
    x, y, z = w
    return np.array([
        [x, 0, 0, y, z, 0],
        [0, y, 0, x, 0, z],
        [0, 0, z, 0, x, y],
    ])


def body_gravity(rpy, gravity_reference):
    """ZYX body-to-reference attitude. NED gravity is [0,0,+9.81]."""
    r, p, y = rpy

    cr = math.cos(r)
    sr = math.sin(r)
    cp = math.cos(p)
    sp = math.sin(p)
    cy = math.cos(y)
    sy = math.sin(y)

    rotation = np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ])

    return rotation.T @ gravity_reference


@dataclass
class Calibration:
    total_mass: float
    wheel_inertia: np.ndarray | None  # None uses nominal simulation inertia
    wheel_axes: np.ndarray
    rail_axes: np.ndarray  # 3x4: increasing encoder direction per column
    moving_masses: np.ndarray
    gravity_reference: np.ndarray = field(
        default_factory=lambda: np.array([0., 0., 9.81])
    )

    def __post_init__(self):
        if not math.isfinite(self.total_mass) or self.total_mass <= 0:
            raise ValueError(
                "total rotating mass must be explicitly supplied in kg"
            )

        if self.wheel_inertia is None:
            self.wheel_inertia = np.full(4, 3.123618e-3)  # kg·m² per wheel, from non_linear.py

        for name, shape in [
            ("wheel_inertia", (4,)),
            ("wheel_axes", (3, 4)),
            ("rail_axes", (3, 4)),
            ("moving_masses", (4,)),
            ("gravity_reference", (3,)),
        ]:
            setattr(self, name, _array(getattr(self, name), shape, name))

        if (
            np.any(self.wheel_inertia <= 0)
            or np.any(self.moving_masses <= 0)
        ):
            raise ValueError("wheel inertia and moving masses must be positive")

        if (
            self.moving_masses.sum() >= self.total_mass
            or np.linalg.norm(self.gravity_reference) <= 0
        ):
            raise ValueError("invalid mass total or gravity vector")

        for axes in (self.wheel_axes, self.rail_axes):
            if (
                not np.allclose(
                    np.linalg.norm(axes, axis=0), 1, atol=1e-6
                )
                or np.linalg.matrix_rank(axes) != 3
            ):
                raise ValueError(
                    "calibrated wheel/rail columns must be unit axes "
                    "spanning 3D"
                )

    @property
    def mass_map(self):
        return self.rail_axes * (self.moving_masses / self.total_mass)


@dataclass
class RLSSettings:
    window_s: float = 0.5
    min_s: float = 10.
    max_s: float = 60.
    stable_s: float = 3.
    drift_s: float = 2.
    max_gap_s: float = 0.05
    max_condition: float = 1e4

    # N m s per integrated equation; approximate.
    regression_std: float = 0.005

    # Tuning gate, not a certified chi-square test.
    max_prediction_nis: float = 16.3

    prior_std: np.ndarray = field(
        default_factory=lambda: np.array(
            [1.] * 3 + [.5] * 3 + [.01] * 3
        )
    )
    std_limit: np.ndarray = field(
        default_factory=lambda: np.array(
            [.03] * 6 + [5e-5] * 3
        )
    )
    drift_limit: np.ndarray = field(
        default_factory=lambda: np.array(
            [.005] * 6 + [2e-5] * 3
        )
    )

    def __post_init__(self):
        scalars = [
            self.window_s,
            self.min_s,
            self.max_s,
            self.stable_s,
            self.drift_s,
            self.max_gap_s,
            self.max_condition,
            self.regression_std,
            self.max_prediction_nis,
        ]

        if (
            not all(math.isfinite(v) and v > 0 for v in scalars)
            or self.max_s <= self.min_s
        ):
            raise ValueError("invalid RLS timing, noise or quality settings")

        for name in ("prior_std", "std_limit", "drift_limit"):
            setattr(self, name, _array(getattr(self, name), (9,), name))
            if np.any(getattr(self, name) <= 0):
                raise ValueError(f"{name} must be positive in physical units")


class JointMassRLS:
    """Feed synchronized samples; update() returns True per full window."""

    def __init__(
        self,
        calibration,
        initial_j,
        initial_com=(0., 0., 0.),
        settings=None,
    ):
        self.calibration = calibration
        self.settings = settings or RLSSettings()

        j = _array(initial_j, (3, 3), "initial_j")
        if not np.allclose(j, j.T) or not physical_inertia(j):
            raise ValueError(
                "initial inertia must be symmetric and physically realizable"
            )

        self.theta = np.r_[
            inertia_vector(j),
            _array(initial_com, (3,), "initial_com"),
        ]

        self.scale = np.r_[
            np.full(6, max(np.diag(j))),
            np.full(3, .01),
        ]

        self.root = np.diag(self.scale / self.settings.prior_std)
        self.rhs = self.root @ (self.theta / self.scale)

        self.data_root = np.zeros((9, 9))
        self.rank, self.condition = 0, math.inf
        self.windows, self.elapsed = 0, 0.
        self.converged = False
        self.reason = "collecting measurements"
        self.prediction_nis = math.inf

        self.started = None
        self.previous = None
        self.anchor = None

        self.integral = np.zeros((3, 10))
        self.window_elapsed = 0.

        self.history = deque()
        self.residuals = deque(maxlen=4)
        self.eligible_since = None

    @property
    def covariance(self):
        inverse = np.linalg.solve(self.root, np.eye(9))
        p = inverse @ inverse.T
        return self.scale[:, None] * p * self.scale[None, :]

    @property
    def std(self):
        return np.sqrt(np.maximum(np.diag(self.covariance), 0))

    @property
    def j_est(self):
        return inertia_matrix(self.theta)

    @property
    def com_est(self):
        return self.theta[6:].copy()

    def _interrupt(self):
        self.integral.fill(0)
        self.window_elapsed = 0.
        self.eligible_since = None
        self.history.clear()
        self.residuals.clear()
        self.converged = False
        self.reason = "sample gap; collecting a fresh continuous window"

    def update(self, stamp, rpy, omega, rpm):
        if not math.isfinite(stamp):
            raise ValueError("sample time must be finite")

        a = _array(rpy, (3,), "rpy")
        w = _array(omega, (3,), "omega")
        speeds = _array(rpm, (4,), "rpm")

        c = self.calibration
        h = c.wheel_axes @ (
            c.wheel_inertia * speeds * (2 * math.pi / 60)
        )
        b = momentum_map(w)

        f = np.column_stack((
            skew(w) @ b,
            c.total_mass * skew(body_gravity(a, c.gravity_reference)),
            skew(w) @ h,
        ))

        if self.started is None:
            self.started = stamp

        self.elapsed = stamp - self.started
        done = False

        if self.previous is None:
            self.anchor = (b, h)
        else:
            previous_stamp, previous_f = self.previous
            dt = stamp - previous_stamp

            if dt <= 0:
                self.converged = False
                self.eligible_since = None
                raise ValueError(
                    "sample acquisition times must strictly increase"
                )

            if dt > self.settings.max_gap_s:
                self._interrupt()
                self.anchor = (b, h)
            else:
                self.integral += (previous_f + f) * dt / 2
                self.window_elapsed += dt

                if self.window_elapsed >= self.settings.window_s - 1e-9:
                    hj = b - self.anchor[0] + self.integral[:, :6]
                    H = np.column_stack((hj, self.integral[:, 6:9]))
                    y = -(h - self.anchor[1]) - self.integral[:, 9]

                    self._regress(H, y, stamp)

                    self.integral.fill(0)
                    self.window_elapsed = 0.
                    self.anchor = (b, h)
                    done = True

        self.previous = (stamp, f)
        return done

    def _regress(self, H, y, stamp):
        s = self.settings
        hs = H * self.scale

        z = np.linalg.solve(self.root, self.rhs)
        inv = np.linalg.solve(self.root, np.eye(9))

        # Prediction uses the estimate BEFORE consuming this window.
        innovation = y - hs @ z
        predictive = (
            s.regression_std ** 2 * np.eye(3)
            + hs @ inv @ inv.T @ hs.T
        )

        self.prediction_nis = float(
            innovation @ np.linalg.solve(predictive, innovation)
        )
        self.residuals.append(self.prediction_nis)

        q, r = np.linalg.qr(
            np.vstack((self.root, hs / s.regression_std)),
            mode="reduced",
        )

        self.rhs = q.T @ np.r_[self.rhs, y / s.regression_std]
        self.root = r
        self.theta = self.scale * np.linalg.solve(r, self.rhs)

        # Observability diagnostics exclude the prior.
        self.data_root = np.linalg.qr(
            np.vstack((self.data_root, hs)),
            mode="r",
        )

        singular = np.linalg.svd(self.data_root, compute_uv=False)
        self.rank = int(np.sum(
            singular > max(singular[0] * 1e-8, 1e-12)
        ))

        self.condition = (
            float(singular[0] / singular[-1])
            if self.rank == 9 else math.inf
        )

        self.windows += 1
        self.history.append((stamp, self.theta.copy()))

        while (
            len(self.history) > 1
            and self.history[1][0] <= stamp - s.drift_s
        ):
            self.history.popleft()

        history_ready = (
            stamp - self.history[0][0] >= s.drift_s - 1e-9
        )

        stable_parameters = history_ready and np.all(
            np.ptp(
                np.array([v for _, v in self.history]),
                axis=0,
            ) <= s.drift_limit
        )

        checks = [
            (
                self.elapsed >= s.min_s,
                "minimum identification time",
            ),
            (
                self.rank == 9 and self.condition <= s.max_condition,
                "insufficient excitation / information geometry",
            ),
            (
                np.all(self.std <= s.std_limit),
                "parameter uncertainty",
            ),
            (
                stable_parameters,
                "parameter drift",
            ),
            (
                len(self.residuals) == 4
                and max(self.residuals) <= s.max_prediction_nis,
                "new-window prediction residual",
            ),
            (
                physical_inertia(self.j_est),
                "nonphysical inertia",
            ),
        ]

        failures = [name for passed, name in checks if not passed]

        if failures:
            self.eligible_since = None
            self.converged = False
            self.reason = "; ".join(failures)
        else:
            if self.eligible_since is None:
                self.eligible_since = stamp

            self.converged = (
                stamp - self.eligible_since >= s.stable_s - 1e-9
            )
            self.reason = (
                "converged"
                if self.converged
                else "confirming sustained convergence"
            )


def plan_mass_move(
    calibration,
    positions,
    com_est,
    desired_com,
    gain=.1,
    max_step=.002,
    rail_min=.001,
    rail_max=.495,
):
    """Bounded CoM correction; no sum(d) constraint for 3D adjustment."""
    d = _array(positions, (4,), "positions")
    r = _array(com_est, (3,), "com_est")
    target = _array(desired_com, (3,), "desired_com")

    if (
        not (0 < gain <= 1 and max_step > 0 and rail_min < rail_max)
        or np.any((d < rail_min) | (d > rail_max))
    ):
        raise ValueError("invalid allocation limits or position outside rail")

    lo = np.maximum(rail_min - d, -max_step)
    hi = np.minimum(rail_max - d, max_step)

    solution = lsq_linear(
        calibration.mass_map,
        -gain * (r - target),
        bounds=(lo, hi),
        method="bvls",
        tol=1e-12,
    )

    if not solution.success or not np.all(np.isfinite(solution.x)):
        raise ValueError("mass allocation failed")

    new = np.clip(d + solution.x, rail_min, rail_max)
    predicted = r + calibration.mass_map @ (new - d)

    if (
        np.linalg.norm(predicted - target)
        >= np.linalg.norm(r - target) - 1e-12
    ):
        raise ValueError(
            "no improving mass correction within the configured limits"
        )

    return new, predicted


class Phase(str, Enum):
    SETTLING = "settling"
    ESTIMATING = "estimating"
    MOVING = "moving"
    COMPLETE = "complete"
    FAILED = "failed"
    STOPPED = "stopped"


class MassBalanceRLS:
    """Pure round coordinator; tick() emits targets once.

    Caller handles hardware I/O and retries. Use a fresh instance per goal.
    Feed aligned samples through observe(). Call tick() even while commands
    are refused, so movement timeouts remain active.
    """

    def __init__(
        self,
        calibration,
        initial_j,
        positions,
        settings=None,
        initial_com=(0., 0., 0.),
        desired_com=(0., 0., 0.),
        com_tolerance=1e-4,
        max_rounds=10,
        gain=.1,
        max_step=.002,
        settle_s=2.,
        move_timeout_s=30.,
        stationary_tol=5e-5,
        tracking_tol=1e-4,
    ):
        self.calibration = calibration
        self.settings = settings or RLSSettings()

        self.initial_j = _array(initial_j, (3, 3), "initial_j")
        self.initial_com = _array(initial_com, (3,), "initial_com")
        self.desired_com = _array(desired_com, (3,), "desired_com")

        scalars = [
            com_tolerance,
            settle_s,
            move_timeout_s,
            stationary_tol,
            tracking_tol,
            max_step,
        ]

        if (
            not all(math.isfinite(v) and v > 0 for v in scalars)
            or not 0 < gain <= 1
            or not isinstance(max_rounds, int)
            or max_rounds < 1
        ):
            raise ValueError("invalid round settings")

        self.com_tolerance = com_tolerance
        self.max_rounds = max_rounds
        self.gain = gain
        self.max_step = max_step
        self.settle_s = settle_s
        self.move_timeout_s = move_timeout_s
        self.stationary_tol = stationary_tol
        self.tracking_tol = tracking_tol

        self.targets = _array(positions, (4,), "positions")

        if np.any((self.targets < .001) | (self.targets > .495)):
            raise ValueError(
                "RLS starts only with masses inside controller rail limits"
            )

        self.round_positions = self.targets.copy()
        self.estimator = JointMassRLS(
            calibration, initial_j, initial_com, self.settings
        )

        self.phase = Phase.SETTLING
        self.reason = "waiting for stationary masses"
        self.rounds = self.cycle = 0
        self.x_est = np.zeros(5)

        self.round_started = None
        self.deadline = None
        self.settle_since = None
        self.last_tick = None
        self.settle_anchor = self.targets.copy()

    @classmethod
    def from_reaction_wheels(cls, calibration, positions, **kwargs):
        from .reaction_wheel import ReactionWheelControl

        rw = ReactionWheelControl()

        if not np.allclose(calibration.wheel_axes, rw.wheel_axes):
            raise ValueError(
                "wheel axes must match reaction_wheel.py body frame"
            )

        return cls(
            calibration,
            rw.inertia_matrix,
            positions,
            **kwargs,
        )

    def observe(self, stamp, rpy, omega, rpm):
        if self.phase != Phase.ESTIMATING:
            return False

        self.x_est = np.r_[rpy[:2], omega]
        return self.estimator.update(stamp, rpy, omega, rpm)

    def fail(self, reason):
        self.phase, self.reason = Phase.FAILED, reason
        self.estimator.converged = False

    def stop(self, reason="Stop command"):
        self.phase, self.reason = Phase.STOPPED, reason
        self.estimator.converged = False

    def tick(self, positions, now, commands_accepted=True):
        if (
            not math.isfinite(now)
            or (self.last_tick is not None and now < self.last_tick)
        ):
            raise ValueError("round clock must be finite and monotonic")

        self.last_tick = now
        d = _array(positions, (4,), "positions")

        if self.phase in (
            Phase.COMPLETE,
            Phase.FAILED,
            Phase.STOPPED,
        ):
            return None

        if self.deadline is None:
            self.deadline = now + self.move_timeout_s

        if self.phase in (Phase.SETTLING, Phase.MOVING):
            if now > self.deadline:
                self.fail("mass move / settling timeout")
                return None

            if (
                not commands_accepted
                or np.max(abs(d - self.targets)) > self.tracking_tol
            ):
                self.settle_since = None
                return None

            self.phase = Phase.SETTLING

            if (
                self.settle_since is None
                or np.max(abs(d - self.settle_anchor))
                > self.stationary_tol
            ):
                self.settle_since = now
                self.settle_anchor = d.copy()
                return None

            if now - self.settle_since < self.settle_s:
                return None

            if self.rounds:
                # Use ACTUAL encoder travel for the next CoM prior.
                # Discard old regression data and posterior covariance.
                # Old J is only a warm guess with broad uncertainty.
                initial_com = (
                    self.estimator.com_est
                    + self.calibration.mass_map
                    @ (d - self.round_positions)
                )

                self.estimator = JointMassRLS(
                    self.calibration,
                    self.estimator.j_est,
                    initial_com,
                    self.settings,
                )

            self.round_positions = d.copy()
            self.phase = Phase.ESTIMATING
            self.round_started = now
            self.reason = "identifying J and CoM"
            return None

        if (
            np.max(abs(d - self.round_positions))
            > self.stationary_tol
        ):
            self.fail("masses moved during fixed-parameter identification")
            return None

        if now - self.round_started > self.settings.max_s:
            self.fail(
                "identification timeout: " + self.estimator.reason
            )
            return None

        self.reason = self.estimator.reason

        if not self.estimator.converged:
            return None

        error = self.estimator.com_est - self.desired_com

        if np.all(
            abs(error) + 3 * self.estimator.std[6:]
            <= self.com_tolerance
        ):
            self.phase = Phase.COMPLETE
            self.reason = "CoM verified within tolerance"
            return None

        if self.rounds >= self.max_rounds:
            self.fail("maximum adjustment rounds reached")
            return None

        try:
            targets, _ = plan_mass_move(
                self.calibration,
                d,
                self.estimator.com_est,
                self.desired_com,
                self.gain,
                self.max_step,
            )
        except ValueError as exc:
            self.fail(str(exc))
            return None

        self.targets = targets
        self.rounds += 1
        self.phase = Phase.MOVING
        self.reason = "mass adjustment requested"
        self.deadline = now + self.move_timeout_s
        self.settle_since = None

        return targets.copy()


class AlignedSamples:
    """Thread-safe RPM interpolation at attitude acquisition times.

    The aggregate attitude timestamp is the oldest sensor component,
    not a per-axis timestamp. Alignment is therefore approximate.
    Unsupported interpolation is rejected; extrapolation is not used.
    """

    def __init__(self, max_bracket_s=.02, capacity=256):
        import threading

        self.lock = threading.Lock()
        self.max_bracket_s = max_bracket_s
        self.wheels = deque(maxlen=capacity)
        self.attitudes = deque(maxlen=capacity)
        self.last_wheel = -math.inf
        self.last_attitude = -math.inf
        self.dropped = 0

    def clear(self):
        with self.lock:
            self.wheels.clear()
            self.attitudes.clear()
            self.last_wheel = -math.inf
            self.last_attitude = -math.inf
            self.dropped = 0

    def add_wheels(self, stamp, rpm):
        values = _array(rpm, (4,), "rpm")

        if not math.isfinite(stamp):
            raise ValueError("wheel acquisition time must be finite")

        with self.lock:
            if stamp > self.last_wheel:
                self.wheels.append((stamp, values))
                self.last_wheel = stamp

    def add_attitude(self, stamp, rpy, omega):
        a = _array(rpy, (3,), "rpy")
        w = _array(omega, (3,), "omega")

        if not math.isfinite(stamp):
            raise ValueError("attitude acquisition time must be finite")

        with self.lock:
            if stamp > self.last_attitude:
                self.attitudes.append((stamp, a, w))
                self.last_attitude = stamp

    def pop(self):
        with self.lock:
            while self.attitudes and self.wheels:
                stamp, a, w = self.attitudes[0]

                if stamp < self.wheels[0][0]:
                    self.attitudes.popleft()
                    self.dropped += 1
                    continue

                if stamp > self.wheels[-1][0]:
                    # Wait for a future bracket. Never extrapolate.
                    return None

                while (
                    len(self.wheels) > 1
                    and self.wheels[1][0] <= stamp
                ):
                    self.wheels.popleft()

                left, rpm = self.wheels[0]
                self.attitudes.popleft()

                if stamp == left:
                    return stamp, a, w, rpm.copy()

                right, rpm_right = self.wheels[1]

                if right - left > self.max_bracket_s:
                    self.dropped += 1
                    continue

                fraction = (stamp - left) / (right - left)
                interpolated_rpm = rpm + fraction * (rpm_right - rpm)

                return stamp, a, w, interpolated_rpm

            return None
