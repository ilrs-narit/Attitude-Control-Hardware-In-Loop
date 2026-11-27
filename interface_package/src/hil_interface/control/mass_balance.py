"""MPC and LQI follow AutoMassBalancing/ModelInit_ZOH_10_MATLAB_numeric, the
LQI loop is hil_app/MainLQI4.m (dlqr on the same 10-state model as the MPC).

Their state and input positions are offsets from one startup encoder snapshot;
I/O targets remain absolute metres. XY pre-balanced MPC retains its calibrated
legacy model pending the missing MATLAB initializer source. All wait for
lagging masses without winding up the integral.

Positions are m along each rail from the zero of the servo encoders (power
on or home), the masses work between D_MIN and D_MAX around D0_CENTER.
"""

import math
import time

import control as ct
import numpy as np
import proxsuite
from scipy.optimize import brentq

D_MIN = 0.001  # m, rail limits the controller keeps the masses in
D_MAX = 0.495
D0_CENTER = 0.20  # m, the nominal mass position the offsets are around
MASS_TRAVEL_SPEED = 0.001  # m/s at speed 2880 and acc 64 on this rig
D_TRACK_TOL = 0.001  # m, wait until all masses are within 1 mm of their targets

# Kalman filter noise of the MATLAB loop, the measurement is the state itself
KF_Q = np.diag([100.0, 100.0, 10000.0, 10000.0, 100.0])
KF_P0 = 1e4
KF_MAX_ANGLE = math.radians(50)  # rad, an estimate past it is thrown away
KF_MAX_JUMP = math.radians(20)  # rad per step, a jump past it is thrown away

GRAVITY = np.array([0.0, 0.0, -9.81])  # body frame, small angles


def rail_directions():
    """Unit vectors of the 4 rails in the body frame (ModelInit.m geometry)

    Returns:
        np.ndarray: 4x3, one row per mass
    """
    cxy = math.cos(math.radians(60)) * math.cos(math.radians(45))
    cz = math.sin(math.radians(60))
    return np.array([[-cxy, -cxy, cz], [-cxy, cxy, cz], [cxy, cxy, cz], [cxy, -cxy, cz]])


# torque per m of mass offset, column i for mass i: c_i x g
ALLOCATION = np.cross(rail_directions(), GRAVITY).T


ALPHA = 0.2
MPC_REFERENCE_PERIOD = 2.0
ACTUATOR_TAU = -MPC_REFERENCE_PERIOD / math.log(ALPHA)
M = 25.7
MASS = 0.25
J = np.array([[2.990441, 0.00917974915, 0.00640463720],
              [0.00917974915, 2.990441, -0.00713382706],
              [0.00640463720, -0.00713382706, 4.660312]])
R0 = np.array([0.0, 0.0, -0.005])
BASE_POSITIONS = np.array([[0.3, 0.3, 0], [0.3, -0.3, 0],
                           [-0.3, -0.3, 0], [-0.3, 0.3, 0]])


def center_of_mass(positions):
    """Nominal total CoM, in metres, using the supplied platform and rail geometry."""
    masses = BASE_POSITIONS + rail_directions() * (np.asarray(positions) - D0_CENTER)[:, None]
    return (M * R0 + MASS * masses.sum(axis=0)) / (M + 4 * MASS)


# Z least squares settings, LeastSquare.m defaults except the travel and tracking limits
Z_SETTINGS = {
    "kr": (0.04, 0.04, 0.04),  # x y z share of the estimated CoM offset moved back per batch (Kr)
    "batch_s": 60.0,  # s of samples per estimate (batchSize * plantT)
    "period_s": 0.25,  # s between samples (plantT)
    "du_max": 0.002,  # m, the most a mass moves per batch
    "d_track_tol": D_TRACK_TOL,  # m, a mass this far from its target restarts the batch
}
Z_PERIOD_RANGE = (0.1, 1.0)  # s, the AMB node steps on a 0.1 s tick
Z_BATCH_RANGE = (5.0, 600.0)  # s


class MassBalanceZ:
    """Batches of gravity-torque least squares, following LeastSquare.m.

    Integrate the rigid-body equation instead of differentiating noisy rates.
    No correction is issued without an observable finite CoM estimate.
    For the status: rank, condition and tilt span of the batch so far, note
    (why it is not growing) and result (what the last batch gave).
    """
    max_condition = 1e6  # an estimate needs the batch condition number under it

    def __init__(self, d_start, settings=None):
        """
        Args:
            d_start (list): the 4 mass positions now (m)
            settings (dict, optional): keys of Z_SETTINGS, missing ones take the default

        Raises:
            ValueError: an unknown key or a value out of its range
        """
        s = {**Z_SETTINGS, **(settings or {})}
        kr = np.asarray(s["kr"], float) if set(s) == set(Z_SETTINGS) else np.zeros(0)
        values = [s.get(k, math.nan) for k in ("batch_s", "period_s", "du_max", "d_track_tol")]
        if (kr.shape != (3,) or not all(math.isfinite(v) for v in [*kr, *values])
                or not np.all((kr > 0) & (kr <= 1))
                or not Z_BATCH_RANGE[0] <= values[0] <= Z_BATCH_RANGE[1]
                or not Z_PERIOD_RANGE[0] <= values[1] <= Z_PERIOD_RANGE[1]
                or not (values[2] > 0 and values[3] > 0)):
            raise ValueError(f"Z settings {settings}: expected keys {sorted(Z_SETTINGS)}, 3 kr in (0, 1], "
                             f"batch_s {Z_BATCH_RANGE[0]:g}-{Z_BATCH_RANGE[1]:g} s, period_s "
                             f"{Z_PERIOD_RANGE[0]:g}-{Z_PERIOD_RANGE[1]:g} s, du_max and d_track_tol above 0")
        self.kr = kr
        self.batch_s, self.period, self.du_max, self.d_track_tol = values
        self.d_cmd = np.asarray(d_start, float).copy()
        self.cycle = 0
        self.x_est = np.zeros(5)
        self.com_est = None
        self.com_positions = None
        self.previous = None
        self.batch_elapsed = 0.0
        self.rows, self.observations, self.tilts = [], [], []
        self.rank, self.condition = 0, 0.0  # of the batch so far
        self.note = ""  # why the batch is not growing now, empty while it collects
        self.result = ""  # what the last batch gave

    def _restart(self, note):
        self.rows.clear()
        self.observations.clear()
        self.tilts.clear()
        self.batch_elapsed, self.rank, self.condition, self.note = 0.0, 0, 0.0, note

    def tilt_span(self):
        """deg, roll and pitch max - min over the batch, () before 2 samples"""
        if len(self.tilts) < 2:
            return ()
        tilts = np.degrees(np.array(self.tilts))
        return tuple(tilts.max(axis=0) - tilts.min(axis=0))

    def step(self, d_meas, rates_and_angles, setpoint=(0, 0), dt=None):
        self.cycle += 1
        self.x_est = np.asarray(rates_and_angles, float)
        if not np.all(np.isfinite(self.x_est)):
            raise ValueError('non-finite Z measurement')
        if np.max(abs(np.asarray(d_meas) - self.d_cmd)) > self.d_track_tol:
            self.previous = None
            self._restart(f"waiting for the masses: one is more than {self.d_track_tol * 1000:.1f} mm "
                          "from its target")
            return self.d_cmd.copy(), False
        roll, pitch = self.x_est[:2]
        # body-frame gravity of LeastSquare.m (its phi terms) and of the ZOH model
        gravity = 9.81 * np.array([math.sin(pitch), -math.sin(roll) * math.cos(pitch),
                                   -math.cos(roll) * math.cos(pitch)])
        gx, gy, gz = gravity
        phi = -(M + 4 * MASS) * np.array([[0, -gz, gy], [gz, 0, -gx], [-gy, gx, 0]])
        omega = self.x_est[2:5]
        now = time.monotonic()
        if self.previous is not None:
            previous_time, previous_phi, previous_omega = self.previous
            interval = dt if dt is not None else now - previous_time
            if not 0 < interval <= max(1.0, 2 * self.period):
                self._restart(f"batch restarted: {interval:.2f} s between samples")
            else:
                self.batch_elapsed += interval
                self.rows.append((phi + previous_phi) * interval / 2)
                gyro = np.cross(omega, J @ omega) + np.cross(previous_omega, J @ previous_omega)
                self.observations.append(J @ (omega - previous_omega) + interval * gyro / 2)
                self.tilts.append((roll, pitch))
                singular = np.linalg.svd(np.vstack(self.rows), compute_uv=False)
                # the rank rule of np.linalg.lstsq(rcond=None)
                self.rank = int((singular > singular[0] * 3 * len(self.rows) * np.finfo(float).eps).sum())
                self.condition = float(singular[0] / singular[-1]) if self.rank == 3 else 0.0
                self.note = ""
        self.previous = (now, phi, omega.copy())
        if self.batch_elapsed >= self.batch_s - 1e-9 and len(self.rows) >= 3:
            a, b = np.vstack(self.rows), np.concatenate(self.observations)
            estimate, _, rank, singular = np.linalg.lstsq(a, b, rcond=None)
            if rank == 3 and singular[0] / singular[-1] < self.max_condition and np.all(np.isfinite(estimate)):
                self.com_est = estimate
                self.com_positions = np.asarray(d_meas, float).copy()
                com = ", ".join(f"{v * 1000:+.2f}" for v in estimate)
                if estimate[2] <= 0:
                    shift = np.linalg.pinv(rail_directions().T) @ (-self.kr * estimate) * (M + 4 * MASS) / MASS
                    shift *= min(1.0, self.du_max / max(abs(shift).max(), 1e-12))
                    self.d_cmd = np.clip(self.d_cmd + shift, D_MIN, D_MAX)
                    self.previous = None
                    self.result = f"CoM {com} mm: masses moved up to {abs(shift).max() * 1000:.2f} mm"
                else:
                    self.result = f"CoM {com} mm, z above the pivot: no move (LeastSquare.m moves only for z <= 0)"
            elif rank < 3:
                self.result = f"not observable, rank {rank} of 3: swing the platform in roll and pitch"
            elif not np.all(np.isfinite(estimate)):
                self.result = "no finite estimate"
            else:
                self.result = (f"condition {singular[0] / singular[-1]:.1e} over {self.max_condition:.0e}: "
                               "swing the platform wider")
            self._restart("")
        return self.d_cmd.copy(), True


def zoh_model(d_op, weights=None, period=None):
    """10-state ZOH plant with a fixed physical actuator lag and gravity bias.

    Tuning defaults are the supplied MATLAB examples, except travel and tracking
    Travel inputs retain their original mm per 2 s meaning when resampling.
    d_op stays fixed; the affine term accounts for a non-equilibrium startup.
    """
    d_op = np.asarray(d_op, float)
    period = PLANT_T_MPC if period is None else period
    if not math.isfinite(period) or period <= 0:
        raise ValueError("MPC period must be finite and above 0")
    if d_op.shape != (4,) or not np.all(np.isfinite(d_op)):
        raise ValueError("d_op must contain four finite encoder positions in metres")
    w = {**MPC_WEIGHTS, **(weights or {})}
    q, r = np.asarray(w["q"], float), np.asarray(w["r"], float)
    limits = np.asarray([w["du_max"], w["d_track_tol"]], float)
    if (set(w) != set(MPC_WEIGHTS) or q.shape != (10,) or r.shape != (4,)
            or not (np.all(np.isfinite(q)) and np.all(q >= 0))
            or not (np.all(np.isfinite(r)) and np.all(r > 0))
            or not (np.all(np.isfinite(limits)) and np.all(limits > 0))):
        raise ValueError(f"weights {weights}: expected keys {sorted(MPC_WEIGHTS)}, 10 finite q of 0 or more, "
                         "4 finite r above 0, finite du_max and d_track_tol above 0")
    moment = M * R0 + MASS * (BASE_POSITIONS + rail_directions() * (d_op - D0_CENTER)[:, None]).sum(axis=0)
    torque_angles = np.column_stack([np.cross(moment, [0, GRAVITY[2], -GRAVITY[1]]),
                                     np.cross(moment, [-GRAVITY[2], 0, GRAVITY[0]])])
    ac = np.zeros((10, 10))
    ac[:2, 2:4] = np.eye(2)
    ac[2:4, :2] = np.linalg.solve(J[:2, :2], torque_angles[:2])
    ac[2:4, 6:] = np.linalg.solve(J[:2, :2], MASS * ALLOCATION[:2])
    ac[4:6, :2] = np.eye(2)
    tau = ACTUATOR_TAU
    ac[6:, 6:] = -np.eye(4) / tau
    bc = np.zeros((10, 7))
    bc[6:, :4] = np.eye(4) / tau
    bc[4:6, 4:6] = -np.eye(2)
    bc[2:4, 6] = np.linalg.solve(J[:2, :2], np.cross(moment, GRAVITY)[:2])
    plant = ct.c2d(ct.ss(ac, bc, np.eye(10), np.zeros((10, 7))), period, "zoh")
    ad, inputs = plant.A, plant.B
    bd, gd, bias = inputs[:, :4], inputs[:, 4:6], inputs[:, 6]
    q, r = np.diag(q), np.diag(r)
    try:
        # the LQI gain and the MPC terminal cost; scipy also where slycot is installed (the rig)
        k, pf, _ = ct.dlqr(ad, bd, q, r, method="scipy")
    except (ValueError, np.linalg.LinAlgError) as error:
        raise ValueError(f"weights {weights}: no terminal cost, {error}") from error
    if not (np.all(np.isfinite(pf)) and np.all(np.isfinite(k))):
        raise ValueError(f"weights {weights}: no finite terminal cost")
    # Some BLAS builds return a finite but non-stabilizing solution (q of 0: the integrators
    # stay at 1) instead of raising, so check the closed loop itself; the defaults give about 0.91.
    if np.max(np.abs(np.linalg.eigvals(ad - bd @ k))) >= 1 - 1e-6:
        raise ValueError(f"weights {weights}: the LQI does not stabilize the model")
    return dict(ad=ad, bd=bd, gd=gd, q=q, r=r, pf=(pf + pf.T) / 2, k=k,
                n=N_MPC, du_max=w["du_max"] * period / MPC_REFERENCE_PERIOD,
                d_track_tol=w["d_track_tol"], d_op=d_op.copy(), period=period, bias=bias)


# --- MPC settings and legacy XY pre-balanced model ---

PLANT_T_MPC = 0.5  # s; the normal MPC replans without changing physical travel limits
PLANT_T_MPC_PRESET = MPC_REFERENCE_PERIOD
INIT_MIN_D_MPC = 0.01  # m, the app refuses to start with a mass below it (mpc_loop INIT_MIN_D)
MPC_WEIGHTS = {  # ModelInit_ZOH_10_example_params.m, with calibrated travel limits
    # Q10 diagonal: roll, pitch, x rate, y rate, roll and pitch integrals, mass 1-4 offsets
    "q": (100.0, 100.0, 50.0, 50.0, 5.0, 5.0, 5.0, 5.0, 5.0, 5.0),
    "r": (50.0, 50.0, 50.0, 50.0),  # R_MPC diagonal, on the target change of mass 1-4
    "du_max": MASS_TRAVEL_SPEED * MPC_REFERENCE_PERIOD,  # m per original 2 s interval
    "d_track_tol": D_TRACK_TOL,  # m, a mass this far from its target holds the targets
}
MPC_KF_R = np.eye(5) * 10.0  # measurement noise of the MPC and LQI loops
PLANT_T_LQI = MPC_REFERENCE_PERIOD  # s, the plantT of MainLQI4.m
# MainLQI4 takes R_MPC (50), which limit-cycles at this rig's travel limits in the
# nonlinear sim (12-46 deg); R_LQI 5000 settled there. Tuned in simulation only
LQI_WEIGHTS = {**MPC_WEIGHTS, "r": (5000.0,) * 4}  # r: R_LQI on the target offsets
N_MPC = 30  # 15 s prediction at 0.5 s, with a DARE terminal cost
# shortcut: retain the legacy XY preset until ModelInit_PostBalance.m is supplied.
# It hardcodes its weights and ignores the weights given.
PRESET_POST_BALANCE = {"r0z": -0.007}

# A_op(d, R0z) = A_BASE + sum(d_i * A_D[i]) + R0z * A_R0Z, E_op constant, from
# derive_mpc_model.py (sympy re-derivation of ModelInit.m), roll, pitch, x, y, z rate
_G = 9.193809597677091e-1
_K = -1.1492261997096362
_C = 2.894926435933835e-1
_A_BASE = np.zeros((5, 5))
_A_BASE[0, 2] = _A_BASE[1, 3] = 1.0
_A_BASE[2, 0] = _A_BASE[3, 1] = _G
_A_D = np.zeros((4, 5, 5))
_A_D[:, 2, 0] = _A_D[:, 3, 1] = _K
_A_D[:, 4, 0] = [-_C, -_C, _C, _C]
_A_D[:, 4, 1] = [-_C, _C, _C, -_C]
_A_R0Z = np.zeros((5, 5))
_A_R0Z[2, 0] = _A_R0Z[3, 1] = -9.448326234052719e1
_E = 4.6916963138774104e-1
_E_OP = np.zeros((5, 4))
_E_OP[2] = [_E, -_E, -_E, _E]
_E_OP[3] = [-_E, -_E, _E, _E]


def saturate_d(d):
    """The masses kept between D_MIN and D_MAX"""
    return np.clip(np.asarray(d, float), D_MIN, D_MAX)


def mpc_linearize(d_op, r0z):
    """Legacy Jacobians for XY pre-balanced MPC, at zero attitude and d_op.

    Args:
        d_op (list): the 4 mass positions (m)
        r0z (float): platform CoM z offset (m)

    Returns:
        tuple: (A_op 5x5, E_op 5x4), continuous time
    """
    a = _A_BASE + np.tensordot(np.asarray(d_op, float), _A_D, axes=1) + r0z * _A_R0Z
    return a, _E_OP.copy()


def mpc_model(d_op, post_balance=False, weights=None, period=None):
    """Normal 10-state ZOH model, or the legacy XY pre-balanced 11-state model.

    The legacy state is [attitude 5; integral error 2; absolute mass positions 4],
    with constant-speed travel to each target over PLANT_T_MPC.

    Args:
        d_op (list): the 4 mass positions (m) to linearize at
        post_balance (bool): the XY pre-balanced preset
        weights (dict, optional): keys of MPC_WEIGHTS, missing ones take the
            default, ignored by the post balance preset

    Returns:
        dict: ad, bd, gd, q, r, pf, n, du_max, d_track_tol, d_op; the normal
            model also k, the dlqr gain of the LQI

    Raises:
        ValueError: unusable weights
    """
    if not post_balance:
        return zoh_model(d_op, weights, period)
    preset = PRESET_POST_BALANCE
    a, e = mpc_linearize(d_op, preset["r0z"])
    ac = np.zeros((11, 11))
    ac[:5, :5] = a
    ac[:5, 7:] = e
    ac[5, 0] = ac[6, 1] = 1.0
    bc = np.zeros((11, 6))  # 4 mass velocities, 2 attitude references
    bc[range(7, 11), range(4)] = 1.0
    bc[5, 4] = bc[6, 5] = -1.0
    plant = ct.c2d(ct.ss(ac, bc, np.eye(11), np.zeros((11, 6))), PLANT_T_MPC_PRESET, "zoh")
    ad, inputs = plant.A.copy(), plant.B
    bd, gd = inputs[:, :4] / PLANT_T_MPC_PRESET, inputs[:, 4:]
    ad[:, 7:] -= bd
    q = np.diag([100.0, 100.0, 50.0, 50.0, 25.0, 0.3, 0.3, 15.0, 15.0, 15.0, 15.0])
    return dict(ad=ad, bd=bd, gd=gd, q=q, r=np.eye(4) * 150.0, pf=q * 5.0,
                n=5, du_max=MPC_WEIGHTS["du_max"], d_track_tol=D_TRACK_TOL, d_op=np.zeros(4),
                period=PLANT_T_MPC_PRESET)


def batch_mats(ad, bd, gd, horizon, x0, ref, u_prev, bias=None):
    """Condensed prediction matrices (BuildBatchMPCMats.m), x+ = Ad x + Bd u + Gd ref

    Returns:
        dict: gamma (forced response to the stacked u), d (first difference of
            u), d0 (u_prev in the first block), x_free (response to x0 and ref)
    """
    n, m, p = ad.shape[0], bd.shape[1], gd.shape[1]
    pw = [np.eye(n)]
    for _ in range(horizon):
        pw.append(pw[-1] @ ad)
    omega = np.vstack(pw[1:])
    gamma = np.zeros((n * horizon, m * horizon))
    phi = np.zeros((n * horizon, p * horizon))
    for i in range(1, horizon + 1):
        for j in range(1, i + 1):
            gamma[(i - 1) * n:i * n, (j - 1) * m:j * m] = pw[i - j] @ bd
            phi[(i - 1) * n:i * n, (j - 1) * p:j * p] = pw[i - j] @ gd
    d = np.eye(m * horizon) - np.eye(m * horizon, k=-m)
    d0 = np.zeros(m * horizon)
    d0[:m] = u_prev
    x_free = omega @ x0 + phi @ np.tile(ref, horizon)
    if bias is not None:
        offset = np.zeros(n)
        for i in range(horizon):
            offset = ad @ offset + bias
            x_free[i * n:(i + 1) * n] += offset
    return dict(gamma=gamma, d=d, d0=d0, x_free=x_free)


def solve_qp(model, x0, ref, u_prev, dmin, dmax, extra=None):
    """Constrained batch MPC with ProxSuite's dense QP and native box bounds.
    R penalizes the target changes, the targets stay between dmin and dmax.

    Args:
        model (dict): see mpc_model
        x0, ref, u_prev (np.ndarray): 11 states, the setpoint, the last targets
        dmin, dmax (np.ndarray): bounds of one target
        extra (tuple, optional): (c, lower, upper, a_eq, b_eq) on the stacked targets

    Returns:
        tuple: (the first targets, True when solved, False when the QP failed
            and the last targets came back)
    """
    ad, bd, gd = model["ad"], model["bd"], model["gd"]
    n_mpc = model["n"]
    mats = batch_mats(ad, bd, gd, n_mpc, x0, ref, u_prev, model.get("bias"))
    qbar = np.kron(np.eye(n_mpc), model["q"])
    ns = ad.shape[0]
    qbar[-ns:, -ns:] = model["pf"]
    rbar = np.kron(np.eye(n_mpc), model["r"])
    gam, dm = mats["gamma"], mats["d"]
    h = gam.T @ qbar @ gam + dm.T @ rbar @ dm
    f = gam.T @ qbar @ mats["x_free"] - dm.T @ rbar @ mats["d0"]
    h = (h + h.T) * 0.5 + 1e-9 * np.eye(h.shape[0])
    nu = bd.shape[1] * n_mpc
    a_eq, b_eq = (np.zeros((0, nu)), np.zeros(0))
    c, lower, upper = np.zeros((0, nu)), np.zeros(0), np.zeros(0)
    if extra is not None:
        c, lower, upper, a_eq, b_eq = extra
    lo, hi = np.tile(dmin, n_mpc), np.tile(dmax, n_mpc)
    try:
        qp = model.get('_qp')
        if qp is None:
            qp = proxsuite.proxqp.dense.QP(nu, len(b_eq), len(lower), True)
            qp.settings.eps_abs = qp.settings.eps_rel = 1e-9
            qp.settings.eps_primal_inf = qp.settings.eps_dual_inf = 1e-9
            qp.settings.check_duality_gap = True
            qp.settings.max_iter = 1000
            qp.init(h, f, a_eq if len(b_eq) else None, b_eq if len(b_eq) else None,
                    c if len(lower) else None, lower if len(lower) else None,
                    upper if len(lower) else None, lo, hi)
            model['_qp'] = qp  # Matrices stay fixed within one goal; later steps update only vectors.
        else:
            qp.update(g=f, b=b_eq if len(b_eq) else None,
                      l=lower if len(lower) else None, u=upper if len(lower) else None,
                      l_box=lo, u_box=hi)
            # Start from the previous result with fresh proximal parameters. A full warm
            # start (WARM_START_WITH_PREVIOUS_RESULT) diverged to NaN in the XY pre-balanced
            # QP near the rail end, 1.5M iterations (~4.7 s) under the node lock.
            qp.settings.initial_guess = proxsuite.proxqp.InitialGuess.COLD_START_WITH_PREVIOUS_RESULT
        qp.solve()
        x = np.asarray(qp.results.x)
        ok = (qp.results.info.status == proxsuite.proxqp.QPSolverOutput.PROXQP_SOLVED
              and np.all(np.isfinite(x)) and np.all(x >= lo - 1e-7) and np.all(x <= hi + 1e-7)
              and np.all(np.abs(a_eq @ x - b_eq) <= 1e-7)
              and np.all(c @ x >= lower - 1e-7) and np.all(c @ x <= upper + 1e-7))
        if ok:
            return x[:bd.shape[1]].copy(), True
    except Exception:
        pass
    model.pop('_qp', None)
    return np.asarray(u_prev, float).copy(), False


class MassBalanceMPC:
    """The MPC loop, one step per PLANT_T_MPC s. No I/O: the caller gives the
    measurements and sends the targets. The model is linearized once at
    the starting positions and discretized at the actual control period."""

    def __init__(self, d_start, post_balance=False, weights=None, period=None):
        """
        Args:
            d_start (list): the 4 mass positions now (m)
            post_balance (bool): the XY pre-balanced preset (the app's checkbox)
            weights (dict, optional): keys of MPC_WEIGHTS, None for all defaults
            period (float, optional): s per step of the normal model, None for PLANT_T_MPC

        Raises:
            ValueError: bad weights
        """
        d0 = saturate_d(d_start)
        self.model = mpc_model(d0, post_balance, weights, period)
        self.d_init = d0  # keepZ holds sum(d) at sum(d0) for the whole run
        self.d_cmd = d0.copy()  # last targets
        self.d_measured = d0.copy()
        self.reach_max = self.model['du_max'] / np.diag(self.model['bd'][-4:])
        self.x_est = np.zeros(self.model["ad"].shape[0] - 6)
        self.p_kf = np.eye(len(self.x_est)) * KF_P0
        self.e_int = np.zeros(2)
        self.cycle = 0
        self.exitflag = 0  # 1 solved, -1 QP failed, -99 targets held

    def _filter(self, y, d_meas):
        """One Kalman step, an estimate that diverged is thrown away"""
        na = len(self.x_est)
        a = self.model["ad"][:na, :na]
        x_pred = a @ self.x_est
        if na == 5:  # legacy XY pre-balanced plant uses absolute mass positions
            x_pred += (self.model["ad"][:na, 7:] + self.model["bd"][:na]) @ d_meas
        else:
            x_pred += (self.model["ad"][:na, 6:] @ (self.d_measured - self.model["d_op"])
                       + self.model["bd"][:na] @ (self.d_cmd - self.model["d_op"])
                       + self.model["bias"][:na])
        p_pred = a @ self.p_kf @ a.T + KF_Q[:na, :na]
        s = p_pred + MPC_KF_R[:na, :na]
        gain = p_pred @ np.linalg.inv(s)
        x_new = x_pred + gain @ (y[:na] - x_pred)
        p_new = p_pred - gain @ s @ gain.T
        diverged = (
            not np.all(np.isfinite(x_new))
            or max(abs(x_new[0]), abs(x_new[1])) > KF_MAX_ANGLE
            or (self.cycle > 0 and max(abs(x_new[0] - self.x_est[0]), abs(x_new[1] - self.x_est[1])) > KF_MAX_JUMP)
        )
        if not diverged:
            self.x_est, self.p_kf = x_new, p_new

    def _solve(self, d_meas, setpoint):
        """The QP with rate and keepZ constraints from the MATLAB MPC example."""
        mdl, n = self.model, self.model["n"]
        d_relative = d_meas - mdl["d_op"]
        u_prev = self.d_cmd - mdl["d_op"]
        state = np.concatenate([self.x_est, self.e_int, d_relative])
        mats = batch_mats(mdl["ad"], mdl["bd"], mdl["gd"], n, state, setpoint, u_prev, mdl.get("bias"))
        # Bound next-sample physical travel, allowing the modeled actuator lag.
        first = np.eye(4, 4 * n)
        c = np.vstack([mats["d"], first])
        lower = np.concatenate([mats['d0'] - mdl['du_max'], d_relative - self.reach_max])
        upper = np.concatenate([mats['d0'] + mdl['du_max'], d_relative + self.reach_max])
        zsel = np.kron(np.eye(n), np.ones((1, 4)))  # sum of the 4 masses per horizon step
        # Preserve commanded height; correcting encoder sum noise through the lag model amplifies it.
        a_eq = zsel
        b_eq = np.full(n, (self.d_init - mdl["d_op"]).sum())
        u, solved = solve_qp(mdl, state, setpoint, u_prev, D_MIN - mdl["d_op"], D_MAX - mdl["d_op"],
                             (c, lower, upper, a_eq, b_eq))
        return u + mdl["d_op"], solved

    def step(self, d_meas, rates_and_angles, setpoint=(0.0, 0.0), dt=None):
        """One MPC step

        Args:
            d_meas (list): the 4 mass positions (m)
            rates_and_angles (list): roll, pitch (rad), x, y, z rate (rad/s)
            setpoint (tuple): roll, pitch to hold (rad)
            dt (float): s since the last step, for the error integral

        Returns:
            tuple: (the 4 mass targets (m), True when the QP gave them, False
                when a mass was more than d_track_tol from its last target
                (exitflag -99) or the QP failed (-1), the last targets held)
        """
        d_meas = saturate_d(d_meas)
        dt = self.model["period"] if dt is None else dt
        if not math.isfinite(dt) or dt <= 0:
            raise ValueError("MPC elapsed time must be finite and above 0")
        setpoint = np.asarray(setpoint, float)
        self._filter(np.asarray(rates_and_angles, float), d_meas)
        self.d_measured = d_meas.copy()
        if np.max(np.abs(d_meas - self.d_cmd)) > self.model["d_track_tol"]:
            u, solved, self.exitflag = self.d_cmd, False, -99
        else:
            integral = self.e_int.copy()
            self.e_int += dt * (self.x_est[:2] - setpoint)
            u, solved = self._solve(d_meas, setpoint)
            if not solved:
                self.e_int = integral
            elif (np.max(np.abs(u - self.d_cmd)) >= self.model["du_max"] - 1e-7
                  or np.any(np.abs(u - d_meas) >= self.reach_max - 1e-7)
                  or np.any(u <= D_MIN + 1e-7) or np.any(u >= D_MAX - 1e-7)):
                # At a physical limit, allow the integral to unwind without growing.
                self.e_int = np.where(np.abs(self.e_int) > np.abs(integral), integral, self.e_int)
            self.exitflag = 1 if solved else -1
        self.d_cmd = saturate_d(u)
        self.cycle += 1
        return self.d_cmd.copy(), bool(solved)


class MassBalanceLQI(MassBalanceMPC):
    """MainLQI4.m: MainAutoMass with the QP replaced by the infinite-horizon gain
    of the same 10-state model, u = d_op - Kx [attitude; d - d_op] - Ki xi,
    then the per-step travel limit and keepZ. One step per PLANT_T_LQI s.

    The Kalman filter, the tracking gate, the error integral and its freeze at
    the travel limits are the MPC's. MainLQI4 differs: absolute positions in the
    state, a one-sided gate (d_meas - d_cmd > tol) and R_MPC; its bumpless
    transfer is overwritten before use, so there is none here either."""

    def __init__(self, d_start, weights=None):
        """
        Args:
            d_start (list): the 4 mass positions now (m)
            weights (dict, optional): keys of LQI_WEIGHTS, None for all defaults

        Raises:
            ValueError: bad weights
        """
        super().__init__(d_start, weights={**LQI_WEIGHTS, **(weights or {})}, period=PLANT_T_LQI)
        k = self.model["k"]
        self.kx, self.ki = k[:, [0, 1, 2, 3, 6, 7, 8, 9]], k[:, 4:6]

    def _solve(self, d_meas, setpoint):
        """The gain, then the closest targets within the travel limit and the rails
        that keep the startup sum (MainLQI4 projectBoxSum)"""
        m = self.model
        u = m["d_op"] - self.kx @ np.r_[self.x_est, d_meas - m["d_op"]] - self.ki @ self.e_int
        lb = np.maximum(D_MIN, self.d_cmd - m["du_max"])
        ub = np.minimum(D_MAX, self.d_cmd + m["du_max"])
        total = self.d_init.sum()
        try:
            shift = brentq(lambda lam: np.clip(u - lam, lb, ub).sum() - total,
                           np.min(u - ub) - 1, np.max(u - lb) + 1, xtol=1e-12)
        except ValueError:  # not finite, or the sum is out of reach of the limits
            return self.d_cmd.copy(), False
        return np.clip(u - shift, lb, ub), True
