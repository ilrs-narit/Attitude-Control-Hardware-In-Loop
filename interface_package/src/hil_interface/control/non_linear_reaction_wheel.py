import casadi as ca
import numpy as np
import control as ct
import quaternion


class NonLinearReactionWheelControl:
    def __init__(self, Q=None, R=None, tau_max=0.5, Ts=0.01):
        self._beta = np.deg2rad(32)
        self._Jxx = 2.9953719874
        self._Jyy = 2.8885735238
        self._Jzz = 4.6605057746
        cosb, sinb = np.cos(self._beta), np.sin(self._beta)

        self.x = ca.SX.sym('x', 6)      # state
        self.u = ca.SX.sym('u', 4)      # wheel torques
        self.h = ca.SX.sym('h', 4)      # wheel momentum (measured parameter)

        q_x, q_y, q_z = self.x[0], self.x[1], self.x[2]
        w_x, w_y, w_z = self.x[3], self.x[4], self.x[5]
        h_one, h_two, h_three, h_four = self.h[0], self.h[1], self.h[2], self.h[3]

        q_w = ca.sqrt(ca.fmax(0.0, 1.0 - q_x**2 - q_y**2 - q_z**2))

        tau_one, tau_two, tau_three, tau_four = self.u[0], self.u[1], self.u[2], self.u[3]

        tau_x, tau_y, tau_z = 0.0, 0.0, 0.0

        # Total wheel momentum
        h_sum = h_one + h_two + h_three + h_four

        # === State space derivation (your equations, unchanged) ===

        # Quaternion kinematics
        q_x_dot = 0.5 * ((w_x * q_w) + (w_z * q_y) - (w_y * q_z))
        q_y_dot = 0.5 * ((w_y * q_w) - (w_z * q_x) + (w_x * q_z))
        q_z_dot = 0.5 * ((w_z * q_w) + (w_y * q_x) - (w_x * q_y))

        # Body angular acceleration
        w_x_dot = (1/self._Jxx) * (tau_x
                              - (cosb * (tau_one - tau_three))
                              - (w_y * w_z * (self._Jzz - self._Jyy))
                              - ((w_y * sinb * h_sum) - (w_z * cosb * (h_two - h_four))))

        w_y_dot = (1/self._Jyy) * (tau_y
                              - (cosb * (tau_two - tau_four))
                              - (w_z * w_x * (self._Jxx - self._Jzz))
                              - ((w_z * cosb * (h_one - h_three)) - (w_x * sinb * h_sum)))

        w_z_dot = (1/self._Jzz) * (tau_z
                              - (sinb * (tau_one + tau_two + tau_three + tau_four))
                              - (w_x * w_y * (self._Jyy - self._Jxx))
                              - ((w_x * cosb * (h_two - h_four)) - (w_y * cosb * (h_one - h_three))))

        # State derivative vector
        self.x_dot = ca.vertcat(q_x_dot, q_y_dot, q_z_dot, w_x_dot, w_y_dot, w_z_dot)
        self.f = ca.Function('f', [self.x, self.u, self.h], [self.x_dot])

        # === SDRE matrices, built once ===
        w = self.x[3:6]

        # B: x_dot is linear in u, so the Jacobian is exact (and constant)
        B_expr = ca.jacobian(self.x_dot, self.u)

        # A(x, h): x_dot has terms linear and quadratic in w.
        #   0.5 * (Jw(w) + Jw(0)) @ w == x_dot (with u = 0) exactly.
        Jw = ca.jacobian(self.x_dot, w)
        Jw0 = ca.substitute(Jw, w, ca.DM.zeros(3))
        A_expr = ca.horzcat(ca.SX.zeros(6, 3), 0.5 * (Jw + Jw0))

        self.A_func = ca.Function('A_matrix', [self.x, self.h], [A_expr])
        self.B = np.array(ca.Function('B_matrix', [self.x, self.h], [B_expr])(np.zeros(6), np.zeros(4)))

        # === Tuning ===
        self.Q = np.diag([10.0, 10.0, 10.0, 5.0, 5.0, 5.0])
        self.R = np.eye(4)
        self.SDRE_Gain_setter(Q, R)     # validate and apply user weights, if given
        self.tau_max = tau_max          # wheel torque limit [N*m]
        self.Ts = Ts                    # control sample time [s]; None = continuous-time SDRE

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


    def NMPC_controller(self, q_c, w_c, q_d, w_d, h_c):








    @staticmethod
    def _zero_order_hold(A, B, Ts):
        """Exact discretisation of x_dot = A x + B u with u held constant over Ts."""
        n, m = B.shape
        sys_c = ct.ss(A, B, np.eye(n), np.zeros((n, m)))
        sys_d = ct.c2d(sys_c, Ts, method='zoh')
        return np.asarray(sys_d.A), np.asarray(sys_d.B)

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

# EOF
