import casadi as ca
import numpy as np
import scipy
import control as ct

## === Property ===

# Intertia Property
j_xx = 2.9904       # [kg/m^2] Satellite inertia in x axis 
j_yy = 2.8937       # [kg/m^2] Satellite inertia in y axis
j_zz = 4.6603       # [kg/m^2] Satellite inertia in z axis

j_w = 3.123618e-3   # [kg/m^2] Reaction wheel intertia in z axis

# Torque mapping property
beta = np.deg2rad(32)                   # [rad] Tilt angle of reaction wheel
cosb, sinb = np.cos(beta), np.sin(beta) # cos and sin beta angle

# symbol 

x = ca.SX.sym('x', 11)  # State symbol
u = ca.SX.sym('u' , 4)  # Control input symbol

# === State declaration ===

q_w, q_x, q_y, q_z = x[0], x[1], x[2], x[3]
w_x, w_y, w_z = x[4], x[5], x[6]
h_one, h_two, h_three, h_four = x[7], x[8], x[9], x[10]

# Control input declaration
tau_one, tau_two, tau_three, tau_four = u[0], u[1], u[2], u[3]

# External disturbance torque on body [N*m] (zero = no disturbance)
tau_x, tau_y, tau_z = 0.0, 0.0, 0.0

# Total wheel momentum
h_sum = h_one + h_two + h_three + h_four

# === State space derivation ===

# Quaternion kinematics
q_w_dot = 0.5 * (-(w_x * q_x) - (w_y * q_y) - (w_z * q_z))
q_x_dot = 0.5 * ((w_x * q_w) + (w_z * q_y) - (w_y * q_z))
q_y_dot = 0.5 * ((w_y * q_w) - (w_z * q_x) + (w_x * q_z))
q_z_dot = 0.5 * ((w_z * q_w) + (w_y * q_x) - (w_x * q_y))

# Body angular acceleration
w_x_dot = (1/j_xx) * (tau_x
                      - (cosb * (tau_one - tau_three))
                      - (w_y * w_z * (j_zz - j_yy))
                      - ((w_y * sinb * h_sum) - (w_z * cosb * (h_two - h_four))))

w_y_dot = (1/j_yy) * (tau_y
                      - (cosb * (tau_two - tau_four))
                      - (w_z * w_x * (j_xx - j_zz))
                      - ((w_z * cosb * (h_one - h_three)) - (w_x * sinb * h_sum)))

w_z_dot = (1/j_zz) * (tau_z
                      - (sinb * (tau_one + tau_two + tau_three + tau_four))
                      - (w_x * w_y * (j_yy - j_xx))
                      - ((w_x * cosb * (h_two - h_four)) - (w_y * cosb * (h_one - h_three))))

# Reaction wheel momentum
h_one_dot   = tau_one
h_two_dot   = tau_two
h_three_dot = tau_three
h_four_dot  = tau_four

# State derivative vector
x_dot = ca.vertcat(q_w_dot, q_x_dot, q_y_dot, q_z_dot,
                   w_x_dot, w_y_dot, w_z_dot,
                   h_one_dot, h_two_dot, h_three_dot, h_four_dot)

# Dynamics function: x_dot = f(x, u)
f = ca.Function('f', [x, u], [x_dot], ['x', 'u'], ['x_dot'])


# === Linearization ===
A_expr = ca.jacobian(x_dot, x)
B_expr = ca.jacobian(x_dot, u)

A_func = ca.Function('A_matrix', [x, u], [A_expr])
B_func = ca.Function('B_matrix', [x, u], [B_expr])

x_ss = np.array([1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
u_ss = np.array([0.0, 0.0, 0.0, 0.0])

A_lin = A_func(x_ss, u_ss)
B_lin = B_func(x_ss, u_ss)

print("Linearization A matrix")
print(A_lin)

print("Linearization B matrix")
print(B_lin)

# python control lib state space 
A = np.array(A_lin.full())
B = np.array(B_lin.full())
n, m = B.shape
C = np.eye(n)
D = np.zeros((n,m))
c_sys = ct.ss(A, B, C, D)

# === Discretization ===
dt = 0.1
d_sys = ct.c2d(c_sys, dt, method='zoh')

# === DARE calculation ===

Q = np.array([10.0, 10.0, 10.0, 10.0, 5.0, 5.0, 5.0, 0.0, 0.0, 0.0, 0.0])
R = np.array([5.0, 5.0, 5.0, 5.0])

K, _, _ = ct.dlqr(d_sys, Q, R)

# EOF
