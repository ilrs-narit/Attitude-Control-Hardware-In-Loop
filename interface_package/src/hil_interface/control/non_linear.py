import casadi as ca
import numpy as np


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

X = ca.SX.sym('x', 11)  # State symbol
U = ca.SX.sym('u' , 4)  # Control input symbol

# EOF
