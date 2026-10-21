import control
import numpy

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

    def _deg_to_rad(self, deg):
        return deg * (3.14159265358979323846 / 180.0)

    def _torque_mapping(self):
        pass
