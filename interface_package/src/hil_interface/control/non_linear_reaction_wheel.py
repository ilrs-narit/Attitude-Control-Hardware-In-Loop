import casadi as ca
import numpy as np
import control as ct
import quaternion


class NonLinearReactionWheelControl:
    _NMPC_LIMIT_OFF = 1e6           # finite stand-in for an np.inf (switched off) NMPC limit

    def __init__(self, Q=None, R=None, tau_max=0.5, Ts=0.01,
                 omega_max=6000 * 2 * np.pi / 60, nmpc_N=20, nmpc_dt=0.1):
        # ================= SHARED: physical properties and limits =================
        self._beta = np.deg2rad(32)     # [rad] wheel tilt angle
        self._Jxx = 2.9953719874        # [kg*m^2] satellite inertia
        self._Jyy = 2.8885735238
        self._Jzz = 4.6605057746
        self._Jw = 3.123618e-3          # [kg*m^2] wheel inertia about its spin axis
        self.tau_max = tau_max          # [N*m] wheel torque limit
        self.omega_max = omega_max      # [rad/s] wheel speed limit (NMPC: h_max = Jw * omega_max)
        self.Ts = Ts                    # [s] control sample time; None = continuous-time SDRE

        # ================= SDRE only =================
        self._build_sdre_model()        # self.f, self.A_func, self.B
        self.Q = np.diag([10.0, 10.0, 10.0, 5.0, 5.0, 5.0])
        self.R = np.eye(4)
        self.SDRE_Gain_setter(Q, R)     # validate and apply user weights, if given

        # ================= NMPC only (problem built on the first NMPC call) =================
        self.nmpc_N = nmpc_N            # horizon length [steps]
        self.nmpc_dt = nmpc_dt          # prediction step [s]
        self.nmpc_terminal_scale = 10.0
        # NMPC weights (can be changed between calls)
        self.nmpc_w_q = 200.0                               # attitude error
        self.nmpc_Q_w = np.array([50.0, 50.0, 50.0])        # body rate error (diagonal)
        self.nmpc_R = np.array([1.0, 1.0, 1.0, 1.0])        # wheel torque (diagonal)
        self.nmpc_w_h = 1e-3                                # wheel momentum
        # NMPC-only constraints (np.inf = off); set with NMPC_Constraint_setter.
        # tau_max and omega_max above are the shared limits.
        self.nmpc_w_max = np.full(3, np.inf)    # [rad/s] body rate limit per axis
        self.nmpc_du_max = np.full(4, np.inf)   # [N*m] max torque change per step, per wheel
        self.nmpc_ok = True             # False when the last NMPC solve did not converge
        self.nmpc_X = None              # predicted state trajectory from the last solve
        self._nmpc = None

    # ======================================================================
    # SHARED physics: used by both the SDRE model and the NMPC model
    # ======================================================================

    @staticmethod
    def _quaternion_rate(q_w, q_x, q_y, q_z, w):
        """Quaternion kinematics q_dot = 0.5 * q (x) [0, w].

        Returns:
            (q_w_dot, q_x_dot, q_y_dot, q_z_dot) as CasADi expressions.
        """
        w_x, w_y, w_z = w[0], w[1], w[2]
        q_w_dot = 0.5 * (-(w_x * q_x) - (w_y * q_y) - (w_z * q_z))
        q_x_dot = 0.5 * ((w_x * q_w) + (w_z * q_y) - (w_y * q_z))
        q_y_dot = 0.5 * ((w_y * q_w) - (w_z * q_x) + (w_x * q_z))
        q_z_dot = 0.5 * ((w_z * q_w) + (w_y * q_x) - (w_x * q_y))
        return q_w_dot, q_x_dot, q_y_dot, q_z_dot

    def _body_rate_dot(self, w, h, u):
        """Body angular acceleration for the 4-wheel pyramid (tilt beta).

        Args:
            w: body rate [w_x, w_y, w_z] [rad/s].
            h: wheel momenta [h_1..h_4] [N*m*s].
            u: wheel torques [tau_1..tau_4] [N*m].

        Returns:
            3x1 CasADi expression [w_x_dot, w_y_dot, w_z_dot].
        """
        cosb, sinb = np.cos(self._beta), np.sin(self._beta)
        Jxx, Jyy, Jzz = self._Jxx, self._Jyy, self._Jzz
        w_x, w_y, w_z = w[0], w[1], w[2]
        h_one, h_two, h_three, h_four = h[0], h[1], h[2], h[3]
        tau_one, tau_two, tau_three, tau_four = u[0], u[1], u[2], u[3]
        tau_x, tau_y, tau_z = 0.0, 0.0, 0.0     # external disturbance torque
        h_sum = h_one + h_two + h_three + h_four

        w_x_dot = (1/Jxx) * (tau_x
                             + (cosb * (tau_one - tau_three))
                             - (w_y * w_z * (Jzz - Jyy))
                             - ((w_y * sinb * h_sum) + (w_z * cosb * (h_two - h_four))))

        w_y_dot = (1/Jyy) * (tau_y
                             + (cosb * (tau_two - tau_four))
                             - (w_z * w_x * (Jxx - Jzz))
                             - (-(w_z * cosb * (h_one - h_three)) - (w_x * sinb * h_sum)))

        w_z_dot = (1/Jzz) * (tau_z
                             - (sinb * (tau_one + tau_two + tau_three + tau_four))
                             - (w_x * w_y * (Jyy - Jxx))
                             - (-(w_x * cosb * (h_two - h_four)) + (w_y * cosb * (h_one - h_three))))

        return ca.vertcat(w_x_dot, w_y_dot, w_z_dot)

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

    # ======================================================================
    # SDRE only
    # ======================================================================

    def _build_sdre_model(self):
        """SDRE model: 6 states, wheel momentum h as a measured parameter.

        x = [q_x, q_y, q_z, w_x, w_y, w_z] (error quaternion vector part, body rate).
        q_w is not a state: q_w = sqrt(1 - |q_v|^2), valid for q_w >= 0 (short-way error).
        Builds self.f(x, u, h), self.A_func(x, h) and the constant self.B.
        """
        self.x = ca.SX.sym('x', 6)      # state
        self.u = ca.SX.sym('u', 4)      # wheel torques
        self.h = ca.SX.sym('h', 4)      # wheel momentum (measured parameter)

        q_x, q_y, q_z = self.x[0], self.x[1], self.x[2]
        w = self.x[3:6]
        q_w = ca.sqrt(ca.fmax(0.0, 1.0 - q_x**2 - q_y**2 - q_z**2))

        _, q_x_dot, q_y_dot, q_z_dot = self._quaternion_rate(q_w, q_x, q_y, q_z, w)
        w_dot = self._body_rate_dot(w, self.h, self.u)

        self.x_dot = ca.vertcat(q_x_dot, q_y_dot, q_z_dot, w_dot)
        self.f = ca.Function('f', [self.x, self.u, self.h], [self.x_dot])

        # B: x_dot is linear in u, so the Jacobian is exact (and constant)
        B_expr = ca.jacobian(self.x_dot, self.u)

        # A(x, h): x_dot has terms linear and quadratic in w.
        #   0.5 * (Jw(w) + Jw(0)) @ w == x_dot (with u = 0) exactly.
        Jw = ca.jacobian(self.x_dot, w)
        Jw0 = ca.substitute(Jw, w, ca.DM.zeros(3))
        A_expr = ca.horzcat(ca.SX.zeros(6, 3), 0.5 * (Jw + Jw0))

        self.A_func = ca.Function('A_matrix', [self.x, self.h], [A_expr])
        self.B = np.array(ca.Function('B_matrix', [self.x, self.h], [B_expr])(np.zeros(6), np.zeros(4)))

    def SDRE_Gain_setter(self, Q=None, R=None):
        """Set the LQR weights used by the SDRE law.

        Args:
            Q: state weight, 6x6 matrix or 6 diagonal values; None keeps the current one.
            R: input weight, 4x4 matrix or 4 diagonal values; None keeps the current one.

        Raises:
            ValueError: wrong shape, Q not symmetric positive semi-definite,
                or R not symmetric positive definite.
        """
        if Q is not None:
            Q = np.array(Q, dtype=float)    # copy, so later caller edits don't leak in
            if Q.ndim == 1:
                Q = np.diag(Q)
            if Q.shape != (6, 6):
                raise ValueError(f"Q must be 6x6 (or 6 diagonal values), got {Q.shape}")
            if not np.allclose(Q, Q.T) or np.linalg.eigvalsh(Q).min() < -1e-12:
                raise ValueError("Q must be symmetric positive semi-definite")
            self.Q = Q
        if R is not None:
            R = np.array(R, dtype=float)
            if R.ndim == 1:
                R = np.diag(R)
            if R.shape != (4, 4):
                raise ValueError(f"R must be 4x4 (or 4 diagonal values), got {R.shape}")
            if not np.allclose(R, R.T) or np.linalg.eigvalsh(R).min() <= 0:
                raise ValueError("R must be symmetric positive definite")
            self.R = R

    def SDRE_controller(self, q_c, w_c, q_d, w_d, h_c):
        """Wheel torque command from the SDRE law u = -K(x, h) x.

        Args:
            q_c: current attitude (np.quaternion).
            w_c: current body rate [rad/s], 3 values in the body frame.
            q_d: desired attitude (np.quaternion).
            w_d: desired rate [rad/s], 3 values in the desired frame.
            h_c: current wheel momenta [N*m*s], 4 values.

        Returns:
            u: wheel torques [N*m], 4 values, clipped to +/- tau_max.
        """
        q_e, w_e = self._error_calculation(q_c, w_c, q_d, w_d)
        q_v = np.array([q_e.x, q_e.y, q_e.z])
        h_c = np.asarray(h_c, float)

        # Error state the controller drives to zero
        x_e = np.hstack([q_v, w_e])

        # Evaluate A at the current state (gyroscopic terms use the true body rate)
        x_eval = np.hstack([q_v, np.asarray(w_c, float)])
        A = np.array(self.A_func(x_eval, h_c))

        # Solve the Riccati equation for this A and apply u = -K x
        if self.Ts is None:
            K, _, _ = ct.lqr(A, self.B, self.Q, self.R)             # continuous-time SDRE
        else:
            A_d, B_d = self._zero_order_hold(A, self.B, self.Ts)
            K, _, _ = ct.dlqr(A_d, B_d, self.Q * self.Ts, self.R * self.Ts)   # discrete-time SDRE
        u = -K @ x_e

        return np.clip(u, -self.tau_max, self.tau_max)

    @staticmethod
    def _zero_order_hold(A, B, Ts):
        """Exact discretisation of x_dot = A x + B u with u held constant over Ts."""
        n, m = B.shape
        sys_c = ct.ss(A, B, np.eye(n), np.zeros((n, m)))
        sys_d = ct.c2d(sys_c, Ts, method='zoh')
        return np.asarray(sys_d.A), np.asarray(sys_d.B)

    # ======================================================================
    # NMPC only
    # ======================================================================

    def NMPC_Constraint_setter(self, tau_max=None, omega_max=None, w_max=None, du_max=None):
        """Set the NMPC constraints. None keeps the current value.

        Takes effect on the next NMPC_controller call, with no rebuild.

        Args:
            tau_max: wheel torque limit [N*m], > 0. Shared: SDRE clips to it too.
            omega_max: wheel speed limit [rad/s], > 0. Shared. Gives h_max = J_w * omega_max.
            w_max: body rate limit [rad/s], one value or 3 (per axis); np.inf turns it off.
            du_max: max change of each wheel torque per nmpc_dt step [N*m], one value
                or 4 (per wheel); np.inf turns it off. The first step is measured
                from the torque applied on the previous call.

        Raises:
            ValueError: a value is not positive, is NaN, is the wrong size, or
                tau_max / omega_max is infinite.
        """
        def check(name, value, size, allow_inf):
            arr = np.array(value, dtype=float)
            try:
                arr = np.broadcast_to(arr, (size,)).copy()
            except ValueError:
                raise ValueError(f"{name} must be one value or {size} values, got shape {arr.shape}")
            if np.any(np.isnan(arr)) or np.any(arr <= 0):
                raise ValueError(f"{name} must be > 0, got {value}")
            if not allow_inf and np.any(np.isinf(arr)):
                raise ValueError(f"{name} must be finite, got {value}")
            return arr

        if tau_max is not None:
            self.tau_max = float(check('tau_max', tau_max, 1, False)[0])
        if omega_max is not None:
            self.omega_max = float(check('omega_max', omega_max, 1, False)[0])
        if w_max is not None:
            self.nmpc_w_max = check('w_max', w_max, 3, True)
        if du_max is not None:
            self.nmpc_du_max = check('du_max', du_max, 4, True)

    def NMPC_controller(self, q_c, w_c, q_d, w_d, h_c):
        """Wheel torque command from nonlinear MPC (CasADi Opti + IPOPT).

        Predicts nmpc_N steps of nmpc_dt with the full nonlinear model (attitude,
        body rate and wheel momentum) and returns the first torque of the plan.
        Hard constraints (set with NMPC_Constraint_setter):
            |tau_i| <= tau_max, |h_i| <= J_w * omega_max,
            |w| <= w_max (per axis), |tau_i[k+1] - tau_i[k]| <= du_max.
        The optimisation problem is built on the first call.

        Args:
            q_c: current attitude (np.quaternion).
            w_c: current body rate [rad/s], 3 values in the body frame.
            q_d: desired attitude (np.quaternion), held constant over the horizon.
            w_d: desired rate [rad/s], 3 values in the desired frame.
            h_c: current wheel momenta [N*m*s], 4 values.

        Returns:
            u: wheel torques [N*m], 4 values, clipped to +/- tau_max.
            self.nmpc_ok is False when IPOPT did not converge on this call.
        """
        if self._nmpc is None:
            self._build_nmpc()
        nm = self._nmpc

        q_c_arr = quaternion.as_float_array(q_c.normalized())   # [w, x, y, z]
        q_d_arr = quaternion.as_float_array(q_d.normalized())
        x0 = np.hstack([q_c_arr, np.asarray(w_c, float), np.asarray(h_c, float)])

        # Desired rate in the body frame (same convention as _error_calculation)
        q_e, _ = self._error_calculation(q_c, w_c, q_d, w_d)
        w_d_body = quaternion.rotate_vectors(q_e.conjugate(), np.asarray(w_d, float))

        opti = nm['opti']
        opti.set_value(nm['X0'], x0)
        opti.set_value(nm['q_ref'], q_d_arr)
        opti.set_value(nm['w_ref'], w_d_body)
        opti.set_value(nm['w_q'], self.nmpc_w_q)
        opti.set_value(nm['Q_w'], self.nmpc_Q_w)
        opti.set_value(nm['R'], self.nmpc_R)
        opti.set_value(nm['w_h'], self.nmpc_w_h)
        opti.set_value(nm['tau_max'], self.tau_max)
        opti.set_value(nm['h_max'], self._Jw * self.omega_max)
        # CasADi parameters must be finite: an "off" limit (np.inf) becomes a bound never reached
        opti.set_value(nm['w_max'], np.minimum(self.nmpc_w_max, self._NMPC_LIMIT_OFF))
        opti.set_value(nm['du_max'], np.minimum(self.nmpc_du_max, self._NMPC_LIMIT_OFF))
        opti.set_value(nm['u_prev'], nm['u_prev_value'])

        if nm['X_guess'] is None:
            nm['X_guess'] = np.tile(x0, (self.nmpc_N + 1, 1)).T
        else:
            nm['X_guess'][:, 0] = x0
        opti.set_initial(nm['X'], nm['X_guess'])
        opti.set_initial(nm['U'], nm['U_guess'])

        try:
            sol = opti.solve()
            X, U = sol.value(nm['X']), sol.value(nm['U'])
            self.nmpc_ok = True
        except RuntimeError:
            # Not converged: use the last iterate, or the shifted old plan if that is not finite
            X, U = opti.debug.value(nm['X']), opti.debug.value(nm['U'])
            self.nmpc_ok = False
            if not (np.all(np.isfinite(U)) and np.all(np.isfinite(X))):
                X, U = nm['X_guess'], nm['U_guess']

        # Warm start for the next call: shift by the number of horizon steps that
        # elapse between calls (0 when the controller runs faster than nmpc_dt)
        s = 1 if self.Ts is None else min(int(round(self.Ts / self.nmpc_dt)), self.nmpc_N)
        nm['X_guess'] = np.hstack([X[:, s:], np.repeat(X[:, -1:], s, axis=1)])
        nm['U_guess'] = np.hstack([U[:, s:], np.repeat(U[:, -1:], s, axis=1)])
        self.nmpc_X = X

        u = np.clip(U[:, 0], -self.tau_max, self.tau_max)
        if self.nmpc_ok:                # an unconverged plan was never applied by the node
            nm['u_prev_value'] = u      # reference for the torque rate limit on the next call
        return u

    def NMPC_reset(self):
        """Forget the warm start and the previous torque, for a new goal."""
        if self._nmpc is not None:
            self._nmpc.update(X_guess=None, U_guess=np.zeros((4, self.nmpc_N)), u_prev_value=np.zeros(4))

    def _build_nmpc(self):
        """Build the NMPC optimisation problem once (called on the first NMPC_controller call)."""
        N, dt = self.nmpc_N, self.nmpc_dt

        # NMPC model: 11 states, all 4 quaternion components (smooth, no sqrt)
        # and wheel momentum h as a state (h_dot = u), so wheel-speed limits can be enforced.
        # x = [q_w, q_x, q_y, q_z, w_x, w_y, w_z, h_1..h_4], u = wheel torques
        x = ca.SX.sym('x', 11)
        u = ca.SX.sym('u', 4)
        q_w, q_x, q_y, q_z = x[0], x[1], x[2], x[3]
        w = x[4:7]
        h = x[7:11]

        q_dot = self._quaternion_rate(q_w, q_x, q_y, q_z, w)     # shared
        w_dot = self._body_rate_dot(w, h, u)                     # shared
        x_dot = ca.vertcat(*q_dot, w_dot, u)                     # h_dot = u
        f = ca.Function('f_full', [x, u], [x_dot])

        # RK4 step with the torque held constant over dt
        k1 = f(x, u)
        k2 = f(x + dt/2 * k1, u)
        k3 = f(x + dt/2 * k2, u)
        k4 = f(x + dt * k3, u)
        F = ca.Function('F', [x, u], [x + dt/6 * (k1 + 2*k2 + 2*k3 + k4)])

        opti = ca.Opti()
        X = opti.variable(11, N + 1)
        U = opti.variable(4, N)
        X0 = opti.parameter(11)
        q_ref = opti.parameter(4)
        w_ref = opti.parameter(3)
        w_q = opti.parameter()
        Q_w = opti.parameter(3)     # diagonal
        R = opti.parameter(4)       # diagonal
        w_h = opti.parameter()
        # Constraint limits as parameters, so NMPC_Constraint_setter needs no rebuild
        tau_max = opti.parameter()
        h_max = opti.parameter()
        w_max = opti.parameter(3)
        du_max = opti.parameter(4)
        u_prev = opti.parameter(4)  # torque applied on the previous call

        def stage(k):
            att = 1 - ca.dot(X[0:4, k], q_ref)**2           # same for q and -q: no unwinding
            dw = X[4:7, k] - w_ref
            return w_q * att + ca.dot(Q_w, dw**2)

        J = 0
        for k in range(N):
            J += stage(k) + ca.dot(R, U[:, k]**2) + w_h * ca.sumsqr(X[7:11, k])
        J += self.nmpc_terminal_scale * stage(N)
        opti.minimize(J)

        opti.subject_to(X[:, 0] == X0)
        for k in range(N):
            opti.subject_to(X[:, k + 1] == F(X[:, k], U[:, k]))
        # Constraints. State limits start at k = 1: X[:, 0] is the measurement.
        for k in range(N):
            opti.subject_to(opti.bounded(-tau_max, U[:, k], tau_max))               # wheel torque
            opti.subject_to(opti.bounded(-h_max, X[7:11, k + 1], h_max))            # wheel speed
            opti.subject_to(opti.bounded(-w_max, X[4:7, k + 1], w_max))             # body rate
            du = U[:, k] - (u_prev if k == 0 else U[:, k - 1])
            opti.subject_to(opti.bounded(-du_max, du, du_max))                      # torque rate

        opti.solver('ipopt',
                    {'print_time': False, 'ipopt.print_level': 0, 'ipopt.sb': 'yes'},
                    {'max_iter': 100, 'tol': 1e-6, 'warm_start_init_point': 'yes'})

        self._nmpc = dict(opti=opti, X=X, U=U, X0=X0, q_ref=q_ref, w_ref=w_ref,
                          w_q=w_q, Q_w=Q_w, R=R, w_h=w_h,
                          tau_max=tau_max, h_max=h_max, w_max=w_max, du_max=du_max,
                          u_prev=u_prev, u_prev_value=np.zeros(4),
                          X_guess=None, U_guess=np.zeros((4, N)))

# EOF
