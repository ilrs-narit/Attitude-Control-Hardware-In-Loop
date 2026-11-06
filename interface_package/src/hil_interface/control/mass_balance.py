"""Automatic mass balancing with the mass-balance app's geometry and weights.

LQI uses its real 3.25 s period and includes the mass move in its gains.
MPC discretizes the continuous plant at 2 s and predicts constant-speed mass
moves to each target, limited to the rig's measured travel speed. Both wait
for lagging masses without winding up the integral.

Positions are m along each rail from the zero of the servo encoders (power
on or home), the masses work between D_MIN and D_MAX around D0_CENTER.
"""

import math

import clarabel
import numpy as np
import scipy.sparse as sp
from scipy.signal import cont2discrete

D_MIN = 0.001  # m, rail limits the controller keeps the masses in
D_MAX = 0.495
D0_CENTER = 0.20  # m, the nominal mass position the offsets are around
PLANT_T = 3.25  # s between steps, the plantT of Ctrl_LQR.mat
TORQUE_SCALE = 0.25  # the LQR output is divided by it before the allocation

# the weights the rig ran with: the Tuning tab defaults of AutoMass_MPC.mlapp
QX = (50.0, 50.0, 25.0, 25.0, 50.0)  # roll, pitch, x rate, y rate, z rate
QI = (0.3, 0.3)  # roll, pitch error integrals
R = 400.0  # torque penalty, the same for the 3 axes
MASS_TRAVEL_SPEED = 0.001  # m/s at speed 2880 and acc 64 on this rig
DU_MAX = MASS_TRAVEL_SPEED * PLANT_T
D_TRACK_TOL = 0.001  # m, wait until all masses are within 1 mm of their targets

# LQI plant (InitLQR.m), discretized at the actual control period
AD_OP = np.array([
    [1.0, 0.0, PLANT_T, 0.0, 0.0],
    [0.0, 1.0, 0.0, PLANT_T, 0.0],
    [0.0, 0.0, 1.0, 0.0, 0.0],
    [0.0, 0.0, 0.0, 1.0, 0.0],
    [0.0, 0.0, 0.0, 0.0, 1.0],
])
INVERSE_INERTIA = (0.5410854685114203, 0.5410854685114203, 0.33386701143894276)

# Kalman filter noise of the MATLAB loop, the measurement is the state itself
KF_Q = np.diag([100.0, 100.0, 10000.0, 10000.0, 100.0])
KF_R = np.eye(5)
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


def solve_dare(a, b, q, r, tol=1e-10, max_iter=2000):
    """LQR gain by iterating the discrete Riccati equation, like dare.rs

    Args:
        a, b, q, r (np.ndarray): the system and the weights

    Returns:
        np.ndarray: K, u = -K x

    Raises:
        np.linalg.LinAlgError: R + B'PB is singular
    """
    p = q.copy()
    for _ in range(max_iter):
        pb = p @ b
        k = np.linalg.solve(r + b.T @ pb, b.T @ p @ a)
        p_next = q + a.T @ p @ a - a.T @ pb @ k
        done = np.linalg.norm(p_next - p) < tol
        p = p_next
        if done:
            break
    pb = p @ b
    return np.linalg.solve(r + b.T @ pb, b.T @ p @ a)


def lqi_gains(qx=QX, qi=QI, r=R):
    """Gains of the LQI: the plant with the roll and pitch error integrals

    Args:
        qx (tuple): 5 state weights
        qi (tuple): 2 integral weights
        r (float): torque weight, above 0

    Returns:
        tuple: (Kx 3x5, Ki 3x2, Ku 3x3 on the torque of the measured mass positions)

    Raises:
        ValueError: a weight is negative or not finite, or r is not above 0
    """
    weights = (*qx, *qi)
    if not (r > 0 and math.isfinite(r)) or not all(w >= 0 and math.isfinite(w) for w in weights):
        raise ValueError(f"weights qx {qx} qi {qi} r {r}: expected r above 0, the others 0 or more")
    ac = np.zeros((10, 10))  # attitude 5, error integrals 2, mass torque 3
    ac[:5, :5] = (AD_OP - np.eye(5)) / PLANT_T
    ac[2:5, 7:] = np.diag(INVERSE_INERTIA)
    ac[5, 0] = ac[6, 1] = 1.0
    bc = np.zeros((10, 3))
    bc[7:] = np.eye(3)
    ad, bd, _, _, _ = cont2discrete((ac, bc, np.eye(10), np.zeros((10, 3))), PLANT_T)
    bd /= PLANT_T
    ad[:, 7:] -= bd  # constant-speed ramp from measured torque to target torque
    k = solve_dare(ad, bd, np.diag([*weights, 0, 0, 0]), r * np.eye(3))
    if not np.all(np.isfinite(k)):
        raise ValueError(f"weights qx {qx} qi {qi} r {r} give no usable gains")
    return k[:, :5], k[:, 5:7], k[:, 7:]


class MassBalanceLQI:
    """The LQI loop, one step per PLANT_T s. No I/O: the caller gives the
    measurements and sends the targets."""

    def __init__(self, d_start, qx=QX, qi=QI, r=R, du_max=DU_MAX, d_track_tol=D_TRACK_TOL):
        """
        Args:
            d_start (list): the 4 mass positions now (m)
            qx, qi, r: weights, see lqi_gains
            du_max (float): m, the most a mass target moves per step
            d_track_tol (float): m, a mass this far from its target holds the targets

        Raises:
            ValueError: bad weights
        """
        self.kx, self.ki, self.ku = lqi_gains(qx, qi, r)
        self.du_max, self.d_track_tol = du_max, d_track_tol
        self.x_est = np.zeros(5)
        self.p_kf = np.eye(5) * KF_P0
        self.e_int = np.zeros(2)
        self.d_cmd = np.clip(np.asarray(d_start, float), D_MIN, D_MAX)  # last targets
        self.d_running = self.d_cmd - D0_CENTER
        self.cycle = 0

    def _filter(self, y):
        """One Kalman step on the measured state, an estimate that diverged is
        thrown away and the old one kept"""
        x_pred = AD_OP @ self.x_est
        p_pred = AD_OP @ self.p_kf @ AD_OP.T + KF_Q
        gain = p_pred @ np.linalg.inv(p_pred + KF_R)
        x_new = x_pred + gain @ (y - x_pred)
        p_new = p_pred - gain @ (p_pred + KF_R) @ gain.T
        diverged = (
            not np.all(np.isfinite(x_new))
            or max(abs(x_new[0]), abs(x_new[1])) > KF_MAX_ANGLE
            or (self.cycle > 0 and max(abs(x_new[0] - self.x_est[0]), abs(x_new[1] - self.x_est[1])) > KF_MAX_JUMP)
        )
        if not diverged:
            self.x_est, self.p_kf = x_new, p_new

    def step(self, d_meas, rates_and_angles, setpoint=(0.0, 0.0), dt=PLANT_T):
        """One LQI step

        Args:
            d_meas (list): the 4 mass positions (m)
            rates_and_angles (list): roll, pitch (rad), x, y, z rate (rad/s)
            setpoint (tuple): roll, pitch to hold (rad)
            dt (float): s since the last step, for the error integral

        Returns:
            tuple: (the 4 mass targets (m), True when the targets moved,
                False when a mass was more than d_track_tol from its last
                target and the targets were held)
        """
        self._filter(np.asarray(rates_and_angles, float))
        tracking = np.max(np.abs(np.asarray(d_meas, float) - self.d_cmd)) <= self.d_track_tol
        self.cycle += 1
        if not tracking:
            return self.d_cmd.copy(), False
        e = self.x_est[:2] - np.asarray(setpoint, float)
        mass_torque = TORQUE_SCALE * ALLOCATION @ (np.asarray(d_meas, float) - D0_CENTER)
        u = -self.kx @ self.x_est - self.ki @ self.e_int - self.ku @ mass_torque
        d_sol = np.linalg.pinv(ALLOCATION) @ (u / TORQUE_SCALE)
        current = np.asarray(d_meas, float) - D0_CENTER
        delta = d_sol - current
        self.d_running = current + delta * min(1.0, self.du_max / max(np.max(np.abs(delta)), 1e-12))

        self.d_cmd = np.clip(self.d_running + D0_CENTER, D_MIN, D_MAX)
        if np.max(np.abs(d_sol - (self.d_cmd - D0_CENTER))) <= 1e-9:
            self.e_int += dt * e  # freeze while travel speed or rail limits prevent the requested torque
        return self.d_cmd.copy(), bool(tracking)


# --- MPC run mode (mpc_loop.rs, mpc_model.rs, mpc/) ---

PLANT_T_MPC = 2.0  # s between MPC steps, hardcoded in MainConstantTs11.m
INIT_MIN_D_MPC = 0.01  # m, the app refuses to start with a mass below it (mpc_loop INIT_MIN_D)
MPC_WEIGHTS = {  # TuneWeights::default(), the Tuning tab values the rig ran with
    "q": (50.0, 50.0, 25.0, 25.0, 50.0),  # roll, pitch, x, y, z rate
    "qi": (0.3, 0.3),
    "qd": 5.0,  # on the 4 mass positions
    "r": 400.0,  # on the target changes
    "du_max": MASS_TRAVEL_SPEED * PLANT_T_MPC,
    "d_track_tol": D_TRACK_TOL,
}
MPC_KF_R = np.eye(5) * 10.0  # the MPC loop's measurement noise (the LQI one has 1)
N_MPC = 5  # horizon, both presets
# per preset: R0 z offset of the platform CoM. Post balance also
# hardcodes its weights (ModelInit_PostBalance.m) and ignores the weights given
PRESET_MODEL_INIT = {"r0z": 0.0}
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
    """Jacobians of the attitude plant at zero angle and the masses at d_op

    Args:
        d_op (list): the 4 mass positions (m)
        r0z (float): platform CoM z offset (m)

    Returns:
        tuple: (A_op 5x5, E_op 5x4), continuous time
    """
    a = _A_BASE + np.tensordot(np.asarray(d_op, float), _A_D, axes=1) + r0z * _A_R0Z
    return a, _E_OP.copy()


def mpc_model(d_op, post_balance=False, weights=None):
    """The 11 state model [attitude 5; integral error 2; mass positions 4] and
    the MPC tuning. The continuous plant includes mass velocity as input;
    after discretization v = (target - measured position) / PLANT_T_MPC.

    Args:
        d_op (list): the 4 mass positions (m) to linearize at
        post_balance (bool): the XY pre-balanced preset
        weights (dict, optional): keys of MPC_WEIGHTS, missing ones take the
            default, ignored by the post balance preset

    Returns:
        dict: ad, bd, gd, q, r, pf, n, du_max, d_track_tol

    Raises:
        ValueError: unusable weights
    """
    preset = PRESET_POST_BALANCE if post_balance else PRESET_MODEL_INIT
    a, e = mpc_linearize(d_op, preset["r0z"])
    ac = np.zeros((11, 11))
    ac[:5, :5] = a
    ac[:5, 7:] = e
    ac[5, 0] = ac[6, 1] = 1.0
    bc = np.zeros((11, 6))  # 4 mass velocities, 2 attitude references
    bc[range(7, 11), range(4)] = 1.0
    bc[5, 4] = bc[6, 5] = -1.0
    ad, inputs, _, _, _ = cont2discrete((ac, bc, np.eye(11), np.zeros((11, 6))), PLANT_T_MPC)
    bd, gd = inputs[:, :4] / PLANT_T_MPC, inputs[:, 4:]
    ad[:, 7:] -= bd
    if post_balance:
        q = np.diag([100.0, 100.0, 50.0, 50.0, 25.0, 0.3, 0.3, 15.0, 15.0, 15.0, 15.0])
        return dict(ad=ad, bd=bd, gd=gd, q=q, r=np.eye(4) * 150.0, pf=q * 5.0,
                    n=N_MPC, du_max=MPC_WEIGHTS["du_max"], d_track_tol=D_TRACK_TOL)
    w = {**MPC_WEIGHTS, **(weights or {})}
    nums = (*w["q"], *w["qi"], w["qd"])
    if (len(w["q"]) != 5 or len(w["qi"]) != 2
            or not all(math.isfinite(v) and v >= 0 for v in nums)
            or not all(math.isfinite(w[k]) and w[k] > 0 for k in ("r", "du_max", "d_track_tol"))):
        raise ValueError(f"weights {w}: expected q 5 and qi 2 values, 0 or more, qd 0 or more, "
                         "r, du_max and d_track_tol above 0")
    q = np.diag([*w["q"], *w["qi"], *[w["qd"]] * 4])
    return dict(ad=ad, bd=bd, gd=gd, q=q, r=np.eye(4) * w["r"], pf=q * 0.3,
                n=N_MPC, du_max=w["du_max"], d_track_tol=w["d_track_tol"])


def batch_mats(ad, bd, gd, horizon, x0, ref, u_prev):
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
    return dict(gamma=gamma, d=d, d0=d0, x_free=x_free)


def solve_qp(model, x0, ref, u_prev, dmin, dmax, extra=None):
    """Constrained batch MPC (ConstrainedBatchMPC11AbsLag_dU.m) with Clarabel.
    R penalizes the target changes, the targets stay between dmin and dmax.

    Args:
        model (dict): see mpc_model
        x0, ref, u_prev (np.ndarray): 11 states, the setpoint, the last targets
        dmin, dmax (np.ndarray): bounds of one target
        extra (tuple, optional): (a_ineq, b_ineq, a_eq, b_eq) on the stacked targets

    Returns:
        tuple: (the first targets, True when solved, False when the QP failed
            and the last targets came back)
    """
    ad, bd, gd = model["ad"], model["bd"], model["gd"]
    n_mpc = model["n"]
    mats = batch_mats(ad, bd, gd, n_mpc, x0, ref, u_prev)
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
    a_in, b_in = (np.zeros((0, nu)), np.zeros(0))
    if extra is not None:
        a_in, b_in, a_eq, b_eq = extra
    a_all = np.vstack([a_eq, a_in, np.eye(nu), -np.eye(nu)])
    b_all = np.concatenate([b_eq, b_in, np.tile(dmax, n_mpc), -np.tile(dmin, n_mpc)])
    cones = []
    if len(b_eq):
        cones.append(clarabel.ZeroConeT(len(b_eq)))
    cones.append(clarabel.NonnegativeConeT(len(b_all) - len(b_eq)))
    settings = clarabel.DefaultSettings()
    settings.verbose = False
    settings.max_iter = 500
    try:
        solver = clarabel.DefaultSolver(sp.triu(sp.csc_matrix(h)).tocsc(), f, sp.csc_matrix(a_all),
                                        b_all, cones, settings)
        sol = solver.solve()
    except Exception:  # the Rust falls back to the last targets too
        return np.asarray(u_prev, float).copy(), False
    x = np.asarray(sol.x)
    ok = (sol.status in (clarabel.SolverStatus.Solved, clarabel.SolverStatus.AlmostSolved)
          and np.all(np.isfinite(x)))
    return (x[:bd.shape[1]].copy(), True) if ok else (np.asarray(u_prev, float).copy(), False)


class MassBalanceMPC:
    """The MPC loop, one step per PLANT_T_MPC s. No I/O: the caller gives the
    measurements and sends the targets. The model is linearized once at
    the starting positions and discretized at the actual control period."""

    def __init__(self, d_start, post_balance=False, weights=None):
        """
        Args:
            d_start (list): the 4 mass positions now (m)
            post_balance (bool): the XY pre-balanced preset (the app's checkbox)
            weights (dict, optional): keys of MPC_WEIGHTS, None for all defaults

        Raises:
            ValueError: bad weights
        """
        d0 = saturate_d(d_start)
        self.model = mpc_model(d0, post_balance, weights)
        self.d_init = d0  # keepZ holds sum(d) at sum(d0) for the whole run
        self.d_cmd = d0.copy()  # last targets
        self.x_est = np.zeros(5)
        self.p_kf = np.eye(5) * KF_P0
        self.e_int = np.zeros(2)
        self.cycle = 0
        self.exitflag = 0  # 1 solved, -1 QP failed, -99 targets held

    def _filter(self, y, d_meas):
        """One Kalman step, an estimate that diverged is thrown away"""
        a = self.model["ad"][:5, :5]
        x_pred = a @ self.x_est + (self.model["ad"][:5, 7:] + self.model["bd"][:5]) @ d_meas
        p_pred = a @ self.p_kf @ a.T + KF_Q
        s = p_pred + MPC_KF_R
        gain = p_pred @ np.linalg.inv(s)
        x_new = x_pred + gain @ (y - x_pred)
        p_new = p_pred - gain @ s @ gain.T
        diverged = (
            not np.all(np.isfinite(x_new))
            or max(abs(x_new[0]), abs(x_new[1])) > KF_MAX_ANGLE
            or (self.cycle > 0 and max(abs(x_new[0] - self.x_est[0]), abs(x_new[1] - self.x_est[1])) > KF_MAX_JUMP)
        )
        if not diverged:
            self.x_est, self.p_kf = x_new, p_new

    def _solve(self, d_meas, setpoint):
        """The QP with the rate limit and keepZ on top (MainConstantTs11.m)"""
        mdl, n = self.model, self.model["n"]
        x11 = np.concatenate([self.x_est, self.e_int, d_meas])
        mats = batch_mats(mdl["ad"], mdl["bd"], mdl["gd"], n, x11, setpoint, self.d_cmd)
        a_ineq = np.vstack([mats["d"], -mats["d"]])
        b_ineq = np.concatenate([mats["d0"] + mdl["du_max"], -mats["d0"] + mdl["du_max"]])
        # The first target must also be reachable from the measured position.
        first = np.eye(4, 4 * n)
        a_ineq = np.vstack([a_ineq, first, -first])
        b_ineq = np.concatenate([b_ineq, d_meas + mdl["du_max"], -d_meas + mdl["du_max"]])
        zsel = np.kron(np.eye(n), np.ones((1, 4)))  # sum of the 4 masses per horizon step
        cdbar = np.kron(np.eye(n), np.hstack([np.zeros((4, 7)), np.eye(4)]))
        a_eq = zsel @ cdbar @ mats["gamma"]
        b_eq = np.full(n, self.d_init.sum()) - zsel @ cdbar @ mats["x_free"]
        return solve_qp(mdl, x11, setpoint, self.d_cmd, np.full(4, D_MIN), np.full(4, D_MAX),
                        (a_ineq, b_ineq, a_eq, b_eq))

    def step(self, d_meas, rates_and_angles, setpoint=(0.0, 0.0), dt=PLANT_T_MPC):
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
        setpoint = np.asarray(setpoint, float)
        self._filter(np.asarray(rates_and_angles, float), d_meas)
        if np.max(np.abs(d_meas - self.d_cmd)) > self.model["d_track_tol"]:
            u, solved, self.exitflag = self.d_cmd, False, -99
        else:
            integral = self.e_int.copy()
            self.e_int += dt * (self.x_est[:2] - setpoint)
            u, solved = self._solve(d_meas, setpoint)
            if not solved:
                self.e_int = integral
            self.exitflag = 1 if solved else -1
        self.d_cmd = saturate_d(u)
        self.cycle += 1
        return self.d_cmd.copy(), bool(solved)
