import math

import control
import numpy as np

# === Constant ===

# kIxx = 2.9953719874;
# kIyy = 2.8885735238;
# kIzz = 4.6605057746;
# BETA = 36;
# kMpcUMax = 0.05;


class ReactionWheelControl:
    def __init__(self, beta, Ixx, Iyy, Izz, umax):
        self._beta = self._deg_to_rad(beta)
        self._Ixx = Ixx
        self._Iyy = Iyy
        self._Izz = Izz
        self.umax = umax
        self._map_matrix = self._torque_mapping_cal()
        self._pinv_map_matrix = np.linalg.pinv(self._map_matrix)

    def _deg_to_rad(self, deg):
        return math.radians(deg)

    def _torque_mapping_cal(self):
        cos_beta = math.cos(self._beta)
        sin_beta = math.sin(self._beta)

        # 3x4 pyramid mapping: body torque = map_matrix @ wheel torques
        return np.array(
            [
                [cos_beta, 0, -cos_beta, 0],
                [0, cos_beta, 0, -cos_beta],
                [sin_beta, sin_beta, sin_beta, sin_beta],
            ]
        )

    def _inverse_torque_map(self, T_x, T_y, T_z):
        torque_axis = np.array([T_x, T_y, T_z])

        return self._pinv_map_matrix @ torque_axis
