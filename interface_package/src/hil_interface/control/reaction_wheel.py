"""Attitude control for the reaction wheel rig: PD, LQR, online MPC and explicit MPC."""
import hashlib
import math
from datetime import datetime, timezone
from itertools import product
from pathlib import Path

import control as ct
import numpy as np
import quaternion

# saved explicit MPC solutions (PWA), see save_exmpc and tools/build_exmpc.py
EXMPC_DIR = Path(__file__).with_name("exmpc_solutions")
# the arrays of a saved PWA: critical region k is region_A[rows k] @ x <= region_b[rows k],
# rows k = region_rows[k]:region_rows[k + 1], with u0 = region_law[k] @ [x, 1] there
PWA_KEYS = ("region_A", "region_b", "region_rows", "region_law", "state_max")


# H and F come from the Riccati solver: the same settings give values that
# differ in about the 12th digit between machines (Accelerate on a Mac,
# OpenBLAS on Linux), so a saved problem is compared with this tolerance
EXMPC_RTOL = 1e-9


def exmpc_matches(saved, H, F, u_min, u_max, N, wheel_mask):
    """True when a saved PWA solves this problem: the same horizon, limits and
    wheels, and a condensed cost (so the model, sampling rate and weights)
    equal to EXMPC_RTOL"""
    if int(saved["N"]) != N or not np.array_equal(saved["wheel_mask"], wheel_mask):
        return False
    if not (np.array_equal(saved["u_min"], u_min) and np.array_equal(saved["u_max"], u_max)):
        return False
    if saved["H"].shape != np.shape(H) or saved["F"].shape != np.shape(F):
        return False
    return all(np.allclose(saved[key], value, rtol=EXMPC_RTOL, atol=EXMPC_RTOL * np.abs(value).max())
               for key, value in (("H", H), ("F", F)))


def solve_exmpc_pwa(H, F, u_min, u_max, state_max, nu):
    """Solves min 0.5 U'HU + (F'x)'U, u_min <= U <= u_max for every
    -state_max <= x <= state_max with pdaqp (needs its Julia runtime).
    Only the critical regions are kept: pdaqp's search tree takes minutes and
    grows to hundreds of thousands of nodes, one check of all regions at once
    (evaluate_pwa) takes about a millisecond.

    Returns:
        dict: the PWA as plain arrays, see PWA_KEYS. Only u0, the first nu
            outputs (the torques applied now), is kept
    """
    from pdaqp import MPQP

    n = H.shape[0]
    A_in = np.vstack([np.eye(n), -np.eye(n)])
    b_in = np.concatenate([np.tile(u_max, n // nu), -np.tile(u_min, n // nu)])
    problem = MPQP(H, np.zeros(n), F.T, A_in, b_in, np.zeros((2 * n, F.shape[0])),
                   -state_max, state_max, out_inds=list(range(nu)))
    problem.solve()
    regions = problem.CRs
    return {
        "region_A": np.vstack([np.asarray(cr.Ath, float) for cr in regions]),
        "region_b": np.concatenate([np.asarray(cr.bth, float).ravel() for cr in regions]),
        "region_rows": np.cumsum([0] + [len(np.ravel(cr.bth)) for cr in regions]),
        "region_law": np.array([np.asarray(cr.z, float).reshape(nu, -1) for cr in regions]),
        "state_max": np.asarray(state_max, float),
    }


def save_exmpc(folder, pwa, H, F, u_min, u_max, Q_matrix, R_matrix, N, sf, wheel_mask):
    """Writes a PWA from solve_exmpc_pwa with the problem it solves (see
    exmpc_matches) to folder/exmpc_N<N>_<settings hash>.npz

    Returns:
        Path: the file written
    """
    folder = Path(folder)
    folder.mkdir(parents=True, exist_ok=True)
    settings = hashlib.sha256()
    for array in (Q_matrix, R_matrix, u_min, u_max, wheel_mask, [N, sf]):
        settings.update(np.asarray(array, float).tobytes())  # operator inputs, exact on every machine
    path = folder / f"exmpc_N{N}_{settings.hexdigest()[:12]}.npz"
    np.savez_compressed(
        path, H=np.asarray(H, float), F=np.asarray(F, float), u_min=np.asarray(u_min, float),
        u_max=np.asarray(u_max, float), Q=np.asarray(Q_matrix, float), R=np.asarray(R_matrix, float),
        N=N, sampling_frequency=sf, wheel_mask=np.asarray(wheel_mask, float),
        solved_at=np.array(datetime.now(timezone.utc).isoformat(timespec="seconds")), **pwa)
    return path


def evaluate_pwa(pwa, state):
    """u0 of a saved PWA at this state. A state outside the solved box is
    clipped to its edge first. Takes the region the state is in; on a shared
    edge, or in a gap of rounding size between regions, the one it is least
    outside of

    Returns:
        np.ndarray: the first wheel torques of the plan [Nm]
    """
    x = np.clip(state, -pwa["state_max"], pwa["state_max"])
    outside = pwa["region_A"] @ x - pwa["region_b"]
    worst = np.maximum.reduceat(outside, pwa["region_rows"][:-1])
    law = pwa["region_law"][np.argmin(worst)]
    return law[:, :-1] @ x + law[:, -1]


class ReactionWheelControl:
    """Attitude controllers for the 4 reaction wheel pyramid.

    The state is x = [q_e.x, q_e.y, q_e.z, w_e.x, w_e.y, w_e.z]: the vector part
    of the attitude error quaternion and the rate error, both in the body frame,
    with the textbook convention q_e = conj(q_d) * q_c and w_e = w_c - w_d
    (Wie, Markley), so the error dynamics are q_e_dot = 0.5 * w_e and
    J w_e_dot = body torque.
    Every controller returns the 4 wheel torques [Nm] to command the motors.
    The body gets the opposite of the motor torque: body torque = -map_matrix @ u.
    """
    def __init__(self, sf = 100):
        """Set the rig constants, build the torque mapping and set the default PD gains.

        Args:
            sf: sampling frequency [Hz] the controllers run at.
        """
        self._beta = np.deg2rad(32)
        self._Ixx = 2.9953719874
        self._Iyy = 2.8885735238
        self._Izz = 4.6605057746
        self._nx = 6
        self._nu = 4 
        self._wheel_mask = np.ones(4)
        self.sampling_frequency = sf
        self._map_matrix = self._torque_mapping_cal()
        self._pinv_map_matrix = np.linalg.pinv(self._map_matrix)
        self.PD_gain_setter(0.5, 0.5, 0.5, 1, 1, 1)

    @property
    def wheel_axes(self):
        """Positive wheel spin axes as columns in the body frame."""
        return self._map_matrix.copy()

    @property
    def inertia_matrix(self):
        """Nominal platform inertia tensor in kg·m²."""
        return np.diag([self._Ixx, self._Iyy, self._Izz])

    def _torque_mapping_cal(self):
        """Build the 3x4 matrix that maps the motor torques to the torque on the wheels.

        Wheels sit in a pyramid tilted by beta = 36 deg. The body gets the
        opposite: body torque = -map_matrix @ wheel torques.
        """
        cos_beta = math.cos(self._beta)
        sin_beta = math.sin(self._beta)

        # 3x4 pyramid mapping: wheel torque = map_matrix @ motor torques, body torque = -wheel torque
        return np.array(
            [
                [-cos_beta, 0, cos_beta, 0],
                [0, -cos_beta, 0, cos_beta],
                [sin_beta, sin_beta, sin_beta, sin_beta],
            ]
        )

    def use_wheels(self, wheels):
        """Splits the body torque over these wheels only, the others get 0.
        Any 3 of the 4 pyramid wheels still reach all 3 axes. The PD uses
        this split; LQR, MPC and exMPC zero the other wheels' columns of B.

        Args:
            wheels (tuple): wheel numbers 1-4 to use
        """
        mask = np.array([k + 1 in wheels for k in range(self._nu)], float)
        self._wheel_mask = mask
        self._pinv_map_matrix = np.linalg.pinv(self._map_matrix * mask) * mask[:, None]

    def _inverse_torque_map(self, T_x, T_y, T_z):
        """Split a body torque over the 4 wheels.

        Uses the pseudo-inverse of the mapping, which gives the smallest wheel torques
        that make the requested body torque.

        Args:
            T_x, T_y, T_z: body torque [Nm].

        Returns:
            The 4 wheel torques [Nm].
        """
        torque_axis = np.array([T_x, T_y, T_z])

        return self._pinv_map_matrix @ torque_axis
    
    def _error_calculation(self, q_c, w_c, q_d, w_d):
        """Attitude and rate error from the current state to the desired state.

        Args:
            q_c: current attitude (np.quaternion, body to reference).
            w_c: current body rate [rad/s], 3 values in the body frame.
            q_d: desired attitude (np.quaternion).
            w_d: desired rate [rad/s], 3 values in the desired frame.

        Returns:
            q_e: error quaternion conj(q_d) * q_c, the current attitude seen from the
                desired one, taking the short way (q_e.w >= 0).
            w_e: rate error w_c - w_d in the body frame, 3 values [rad/s].
        """
        q_e = (q_d.conjugate() * q_c).normalized()
        if q_e.w < 0:
            q_e = -q_e  
        w_e = np.asarray(w_c, float) - quaternion.rotate_vectors(q_e.conjugate(), np.asarray(w_d, float))
        return q_e, w_e
    
    # === Control system === 
    def PD_gain_setter(self, omega_x, omega_y, omega_z, zeta_x, zeta_y, zeta_z):
        """Set the PD gains from the natural frequency and damping of each axis.

        Each axis gets kp = omega^2 * I and kd = 2 * zeta * omega * I, so for small
        errors it behaves like a second-order system with natural frequency omega
        and damping zeta. __init__ sets omega = 0.5 and zeta = 1 on every axis,
        call it to change them.

        Args:
            omega_x, omega_y, omega_z: natural frequency [rad/s].
            zeta_x, zeta_y, zeta_z: damping ratio (1 = critically damped).
        """
        self._kp_x = (omega_x**2) * self._Ixx
        self._kd_x = 2 * zeta_x * omega_x * self._Ixx 
        
        self._kp_y = (omega_y**2) * self._Iyy
        self._kd_y = 2 * zeta_y * omega_y * self._Iyy 

        self._kp_z = (omega_z**2) * self._Izz
        self._kd_z = 2 * zeta_z * omega_z * self._Izz 
    
    def PD_controller(self, q_c, w_c, q_d, w_d):
        """Quaternion PD controller, with the gains from PD_gain_setter.

        Args:
            q_c, w_c, q_d, w_d: current and desired state, see _error_calculation.

        Returns:
            The 4 wheel torques [Nm], not limited (the low-level limits them).
        """
        q_e, w_e = self._error_calculation(q_c, w_c, q_d, w_d)
        
        # textbook PD on the body: body torque = -kp * q_e - kd * w_e
        t_x = -2.0 * (q_e.w * q_e.x * self._kp_x) - (w_e[0] * self._kd_x)
        t_y = -2.0 * (q_e.w * q_e.y * self._kp_y) - (w_e[1] * self._kd_y)
        t_z = -2.0 * (q_e.w * q_e.z * self._kp_z) - (w_e[2] * self._kd_z)

        # the body gets the opposite of the motor torque, so command the opposite
        torque_axis = self._inverse_torque_map(-t_x, -t_y, -t_z)
        return torque_axis
        
    def LQR_gain_calculation(self, Q_matrix, R_matrix):
        """Discretize the model and solve the discrete LQR.

        The model is linearized for small errors (q_e_dot = 0.5 * w_e) and discretized
        with zero-order hold at sampling_frequency.

        Args:
            Q_matrix: 6x6 state weight.
            R_matrix: 4x4 wheel torque weight.

        Returns:
            K: 4x6 LQR gain, for LQR_controller.
            P: 6x6 Riccati solution, used as the MPC terminal cost.
            Ad, Bd: discrete model matrices.
        """
        A = np.zeros([6, 6])
        A[0, 3] = 0.5
        A[1, 4] = 0.5
        A[2, 5] = 0.5

        # J w_e_dot = body torque = -map_matrix @ u
        inertia = np.array([self._Ixx, self._Iyy, self._Izz])
        B = np.zeros([6, 4])
        B[3:6, :] = -self._map_matrix / inertia[:, None]
        B *= self._wheel_mask

        sys_c = ct.ss(A, B, np.eye(6), np.zeros((6,4)))
        sys_d = ct.c2d(sys_c, 1/self.sampling_frequency, method="zoh")
        
        Ad = sys_d.A
        Bd = sys_d.B
        K, P, _ = ct.dlqr(Ad, Bd, Q_matrix, R_matrix)   # P is also the MPC terminal cost

        return K, P, Ad, Bd
    
    def LQR_controller(self, q_c, w_c, q_d, w_d, lqr_gain):
        """LQR state feedback u = -K x.

        Args:
            q_c, w_c, q_d, w_d: current and desired state, see _error_calculation.
            lqr_gain: K from LQR_gain_calculation.

        Returns:
            The 4 wheel torques [Nm], not limited (the low-level limits them).
        """
        q_e, w_e = self._error_calculation(q_c, w_c, q_d, w_d)
        state = np.concatenate([[q_e.x, q_e.y, q_e.z], w_e])
        return -lqr_gain @ state
    
    def _condensed_matrices(self, Ad, Bd, Q_matrix, R_matrix, P, N):
        """Build the condensed MPC cost over N steps.

        Stacks the predictions as X = phi @ x0 + gamma @ U, and weights them with
        Q_bar = diag(Q, ..., Q, P) and R_bar = diag(R, ..., R).

        Args:
            Ad, Bd: discrete model matrices.
            Q_matrix, R_matrix: state and wheel torque weights.
            P: terminal cost.
            N: horizon length in steps.

        Returns:
            H: 2 * (gamma' Q_bar gamma + R_bar), the quadratic cost.
            F: 2 * phi' Q_bar gamma, so the linear cost is g = F' x0.
        """
        phi = np.zeros(((N + 1) * self._nx, self._nx))
        phi[0:self._nx, :] = np.eye(self._nx)
        Apow = np.eye(self._nx)
        for k in range(1, N + 1):
            Apow = Ad @ Apow
            phi[k * self._nx:(k + 1) * self._nx, :] = Apow
         
        gamma = np.zeros(((N + 1) * self._nx, N * self._nu))
        for k in range(1, N + 1):
            Ap = np.eye(self._nx)
            for j in range(k):
                col = k - 1 - j
                gamma[k * self._nx:(k + 1) * self._nx, col * self._nu:(col + 1) * self._nu] = Ap @ Bd
                Ap = Ap @ Ad

        Q_bar = np.zeros(((N + 1) * self._nx, (N + 1) * self._nx))
        for k in range(N):
            Q_bar[k * self._nx:(k + 1) * self._nx, k * self._nx:(k + 1) * self._nx] = Q_matrix
        Q_bar[N * self._nx:(N + 1) * self._nx, N * self._nx:(N + 1) * self._nx] = P

        R_bar = np.zeros((N * self._nu, N * self._nu))
        for k in range(N):
            R_bar[k * self._nu:(k + 1) * self._nu, k * self._nu:(k + 1) * self._nu] = R_matrix
            
        H = 2*(np.transpose(gamma) @ Q_bar @ gamma + R_bar)
        F = 2*np.transpose(phi) @ Q_bar @ gamma
        return H, F

    def MPC_formulation(self, Q_matrix, R_matrix, N, u_max=0.05, u_min=-0.05):
        """Set up the online MPC, solved with ProxQP at every step.

        Builds the condensed QP once: min 0.5 U'HU + g'U with u_min <= U <= u_max,
        where U holds the N future wheel torques. Only g changes at each step.
        Call it once before MPC_controller.

        Args:
            Q_matrix: 6x6 state weight.
            R_matrix: 4x4 wheel torque weight.
            N: horizon length in steps.
            u_max, u_min: wheel torque limits [Nm], +-0.05 by default. One value
                for all wheels or 4 values, one per wheel. Change them later
                with MPC_set_input_limits.
        """
        import proxsuite

        _, P, Ad, Bd = self.LQR_gain_calculation(Q_matrix, R_matrix)
        H, F = self._condensed_matrices(Ad, Bd, Q_matrix, R_matrix, P, N)
        u_min, u_max = self._input_limits(u_max, u_min)

        # ==== QP Formulation ====
        n = N * self._nu
        self._F = F
        self._mpc_N = N
        self.QP = proxsuite.proxqp.dense.QP(n, 0, n)    # n variables, 0 equality, n inequality constraints
        self.QP.settings.eps_abs = 1e-9
        self.QP.settings.eps_rel = 1e-9
        self._mpc_bounds = (u_min, u_max)
        self.QP.init(H, np.zeros(n), None, None,          # H, g (set at each step), no A, b
                     np.eye(n), np.tile(u_min, N), np.tile(u_max, N))   # u_min <= U <= u_max

    def _input_limits(self, u_max, u_min):
        """Check the wheel torque limits and expand them to one value per wheel.

        Args:
            u_max, u_min: one value for all wheels or 4 values, one per wheel [Nm].

        Returns:
            u_min, u_max: 4 values each.
        """
        u_max, u_min = np.asarray(u_max, float), np.asarray(u_min, float)
        if u_max.shape not in ((), (self._nu,)) or u_min.shape not in ((), (self._nu,)):
            raise ValueError("input limits must be one value or 4 values, one per wheel")
        u_max = np.broadcast_to(u_max, (self._nu,)).copy()
        u_min = np.broadcast_to(u_min, (self._nu,)).copy()
        if not (np.all(np.isfinite(u_max)) and np.all(np.isfinite(u_min))):
            raise ValueError("input limits must be finite")
        if np.any(u_min > u_max):
            raise ValueError("u_min must not be above u_max")
        return u_min, u_max

    def MPC_set_input_limits(self, u_max, u_min):
        """Change the wheel torque limits of the online MPC.

        Only the bounds of the QP change, so it is cheap and can be called at any
        step. The next MPC_controller call uses the new limits. Call
        MPC_formulation first.

        Args:
            u_max, u_min: wheel torque limits [Nm]. One value for all wheels or
                4 values, one per wheel.
        """
        if not hasattr(self, 'QP'):
            raise ValueError("call MPC_formulation before MPC_set_input_limits")
        u_min, u_max = self._input_limits(u_max, u_min)
        self.QP.update(l=np.tile(u_min, self._mpc_N), u=np.tile(u_max, self._mpc_N))
        self._mpc_bounds = (u_min, u_max)

    def exMPC_formulation(self, Q_matrix, R_matrix, state_max=None, N=3, u_max=0.05, u_min=-0.05,
                          solution_dir=None, solve=True):
        """Set up the explicit MPC: the same QP as MPC_formulation, solved ahead
        of time for every state as a piecewise affine (PWA) law.

        N = 1 is solved here in NumPy (3^4 active sets, exact, any state).
        N > 1 uses a PWA saved by save_exMPC in solution_dir when one matches
        this model, weights, horizon and limits (no Julia needed). Otherwise,
        with solve=True, pdaqp solves it for -state_max <= state <= state_max
        and the result is saved there for the next time; it can take minutes.

        Args:
            Q_matrix: 6x6 state weight.
            R_matrix: 4x4 wheel torque weight.
            state_max: 6 values, the largest state a new solution covers.
            N: horizon length in steps, 3 by default.
            u_max, u_min: wheel torque limits [Nm], +-0.05 by default.
            solution_dir: folder of saved PWA files, EXMPC_DIR by default.
            solve: False raises FileNotFoundError instead of running pdaqp.

        Raises:
            FileNotFoundError: no saved PWA matches and solve is False.
        """
        _, P, Ad, Bd = self.LQR_gain_calculation(Q_matrix, R_matrix)
        H, F = self._condensed_matrices(Ad, Bd, Q_matrix, R_matrix, P, N)
        for name in ('_explicit_regions', '_pwa'):
            self.__dict__.pop(name, None)
        self.exmpc_horizon, self.exmpc_file = N, None  # the file of the PWA in use, None for N = 1

        if N == 1:
            # Four box-constrained inputs have only 3^4 active sets: exact affine laws, no Julia runtime.
            self._explicit_regions = []
            for active in product((-1, 0, 1), repeat=4):
                active = np.asarray(active)
                fixed, free = np.flatnonzero(active), np.flatnonzero(active == 0)
                k, c = np.zeros((4, 6)), np.zeros(4)
                c[fixed] = np.where(active[fixed] < 0, u_min, u_max)
                if len(free):
                    hff = H[np.ix_(free, free)]
                    k[free] = -np.linalg.solve(hff, F.T[free])
                    c[free] = -np.linalg.solve(hff, H[np.ix_(free, fixed)] @ c[fixed])
                gradient_k, gradient_c = H @ k + F.T, H @ c
                a = np.vstack([k[free], -k[free], -gradient_k[fixed] * (-active[fixed])[:, None]])
                b = np.r_[u_max - c[free], c[free] - u_min, gradient_c[fixed] * (-active[fixed])]
                self._explicit_regions.append((a, b, k, c))
            return

        u_min, u_max = self._input_limits(u_max, u_min)
        folder = Path(solution_dir) if solution_dir is not None else EXMPC_DIR
        for path in sorted(folder.glob("*.npz")) if folder.is_dir() else []:
            with np.load(path) as saved:
                if exmpc_matches(saved, H, F, u_min, u_max, N, self._wheel_mask):
                    self._pwa = {key: saved[key] for key in PWA_KEYS}
                    self.exmpc_file = path
                    return
        if not solve:
            raise FileNotFoundError(f"no saved explicit MPC for these weights, N={N} and limits in {folder}")
        if state_max is None:
            raise ValueError("state_max is needed to solve a new explicit MPC")
        self._pwa = solve_exmpc_pwa(H, F, u_min, u_max, np.asarray(state_max, float), self._nu)
        self.exmpc_file = save_exmpc(folder, self._pwa, H, F, u_min, u_max, Q_matrix, R_matrix, N,
                                     self.sampling_frequency, self._wheel_mask)

    def MPC_controller(self, q_c, w_c, q_d, w_d):
        """Solve the online MPC for the current state.

        Args:
            q_c, w_c, q_d, w_d: current and desired state, see _error_calculation.

        Returns:
            The first 4 wheel torques of the plan [Nm], within the MPC_formulation limits.
        """
        q_e, w_e = self._error_calculation(q_c, w_c, q_d, w_d)
        state = np.concatenate([[q_e.x, q_e.y, q_e.z], w_e])
        self.QP.update(g=self._F.T @ state)
        self.QP.solve()
        result = np.asarray(self.QP.results.x[:self._nu])
        if "SOLVED" not in str(self.QP.results.info.status) or not np.all(np.isfinite(result)):
            raise ValueError("MPC solver did not converge")
        return np.clip(result, *self._mpc_bounds) * self._wheel_mask

    def exMPC_controller(self, q_c, w_c, q_d, w_d):
        """Look up the explicit MPC for the current state.

        States outside -state_max..state_max are clipped to the edge of the solved range.

        Args:
            q_c, w_c, q_d, w_d: current and desired state, see _error_calculation.

        Returns:
            The first 4 wheel torques of the plan [Nm], within the exMPC_formulation limits.
        """
        q_e, w_e = self._error_calculation(q_c, w_c, q_d, w_d)
        state = np.concatenate([[q_e.x, q_e.y, q_e.z], w_e])
        if hasattr(self, '_explicit_regions'):
            for a, b, k, c in self._explicit_regions:
                if np.all(a @ state <= b + 1e-9):
                    return (k @ state + c) * self._wheel_mask
            raise ValueError("no explicit MPC region for the measured state")
        if not hasattr(self, '_pwa'):
            raise ValueError("call exMPC_formulation before exMPC_controller")
        return evaluate_pwa(self._pwa, state) * self._wheel_mask
    
