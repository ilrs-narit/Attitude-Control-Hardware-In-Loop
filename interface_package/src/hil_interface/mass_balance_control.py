"""Automatic mass balancing (AMB) controller: LQI on roll and pitch, the 4
masses as actuators. A port of the LQI run mode of the mass-balance repo
(github.com/ratchanonth60/mass-balance, crates/io/src/lqi_loop.rs and
crates/control), which ports the MATLAB AutoMass_MPC.mlapp the rig ran with.
Kept as close to it as the math allows, quirks included:

    - the gains come from a model discretized at Ts = 1 s, the loop integrates
      the error with its real period (PLANT_T, 3.25 s)
    - the gains use the InitLQR.m geometry, the allocation the ModelInit.m one
    - only the Pinv mass solver, the QP one is not ported

Positions are m along each rail from the zero of the servo encoders (power
on or home), the masses work between D_MIN and D_MAX around D0_CENTER.
"""

import math

import numpy as np

D_MIN = 0.001  # m, rail limits the controller keeps the masses in
D_MAX = 0.495
D0_CENTER = 0.20  # m, the nominal mass position the offsets are around
PLANT_T = 3.25  # s between steps, the plantT of Ctrl_LQR.mat
TORQUE_SCALE = 0.25  # the LQR output is divided by it before the allocation

# the weights the rig ran with: the Tuning tab defaults of AutoMass_MPC.mlapp
QX = (50.0, 50.0, 25.0, 25.0, 50.0)  # roll, pitch, x rate, y rate, z rate
QI = (0.3, 0.3)  # roll, pitch error integrals
R = 400.0  # torque penalty, the same for the 3 axes
DU_MAX = 0.010  # m, the most a mass target moves per step
D_TRACK_TOL = 0.030  # m, a mass this far from its last target holds the targets

# LQI plant (InitLQR.m): roll, pitch, x rate, y rate, z rate, Ts = 1 s
AD_OP = np.array([
    [1.0, 0.0, 1.0, 0.0, 0.0],
    [0.0, 1.0, 0.0, 1.0, 0.0],
    [0.0, 0.0, 1.0, 0.0, 0.0],
    [0.0, 0.0, 0.0, 1.0, 0.0],
    [0.0, 0.0, 0.0, 0.0, 1.0],
])
BD_OP = np.array([
    [2.705427342557101e-1, 0.0, 0.0],
    [0.0, 2.705427342557101e-1, 0.0],
    [5.410854685114203e-1, 0.0, 0.0],
    [0.0, 5.410854685114203e-1, 0.0],
    [0.0, 0.0, 3.3386701143894276e-1],
])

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
        tuple: (Kx 3x5, Ki 3x2)

    Raises:
        ValueError: a weight is negative or not finite, or r is not above 0
    """
    weights = (*qx, *qi)
    if not (r > 0 and math.isfinite(r)) or not all(w >= 0 and math.isfinite(w) for w in weights):
        raise ValueError(f"weights qx {qx} qi {qi} r {r}: expected r above 0, the others 0 or more")
    ad = np.eye(7)
    ad[:5, :5] = AD_OP
    ad[5, 0] = ad[6, 1] = 1.0  # Cz * Ts with Ts = 1
    bd = np.zeros((7, 3))
    bd[:5] = BD_OP
    k = solve_dare(ad, bd, np.diag(weights), r * np.eye(3))
    if not np.all(np.isfinite(k)):
        raise ValueError(f"weights qx {qx} qi {qi} r {r} give no usable gains")
    return k[:, :5], k[:, 5:]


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
        self.kx, self.ki = lqi_gains(qx, qi, r)
        self.du_max, self.d_track_tol = du_max, d_track_tol
        self.x_est = np.zeros(5)
        self.p_kf = np.eye(5) * KF_P0
        self.e_int = np.zeros(2)
        self.d_running = np.zeros(4)  # the offsets the rate limit moves, around D0_CENTER
        self.d_cmd = np.clip(np.asarray(d_start, float), D_MIN, D_MAX)  # last targets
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
        e = self.x_est[:2] - np.asarray(setpoint, float)
        self.e_int += dt * e
        u = -self.kx @ self.x_est - self.ki @ self.e_int  # torque
        d_sol = np.linalg.pinv(ALLOCATION) @ (u / TORQUE_SCALE)
        self.d_running += np.clip(d_sol - self.d_running, -self.du_max, self.du_max)

        tracking = np.max(np.abs(np.asarray(d_meas, float) - self.d_cmd)) <= self.d_track_tol
        if tracking:
            self.d_cmd = np.clip(self.d_running + D0_CENTER, D_MIN, D_MAX)
        self.cycle += 1
        return self.d_cmd.copy(), bool(tracking)
