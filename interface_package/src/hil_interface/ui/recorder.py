"""Records the rig to a CSV file on the machine running the UI, no Qt.

One row per Attitude message (200 Hz), with the newest message of every other
stream at that moment. Lines starting with # are comments (the settings at the
start): pandas.read_csv(path, comment="#"), MATLAB readtable(path,
"CommentStyle", "#"). A gap in seq is a message lost on the way to the UI.
"""

import csv
import datetime
import math
import pathlib
import tempfile
import threading
import time

LOG_DIR = pathlib.Path.home() / "hil_logs"
NAN4 = (math.nan,) * 4

COLUMNS = (
    "t_rig_s",  # header.stamp of the Attitude message: when the rig read the sensors, rig clock
    "t_ui_s",  # when the UI got it, this machine's clock
    "seq",
    "roll_deg", "pitch_deg", "yaw_deg",
    "x_rate_dps", "y_rate_dps", "z_rate_dps",
    "q_w", "q_x", "q_y", "q_z",
    "rw_state", "rw_controller", "rw_holding",
    "goal_roll_deg", "goal_pitch_deg", "goal_yaw_deg",
    "torque_x_Nm", "torque_y_Nm", "torque_z_Nm",  # on the body, commanded
    "u1_Nm", "u2_Nm", "u3_Nm", "u4_Nm",  # commanded per wheel
    "rw1_rpm", "rw2_rpm", "rw3_rpm", "rw4_rpm",
    "rw1_torque_Nm", "rw2_torque_Nm", "rw3_torque_Nm", "rw4_torque_Nm",  # measured, Km * current
    "rw1_power_W", "rw2_power_W", "rw3_power_W", "rw4_power_W",  # v_in * input current
    "mass1_m", "mass2_m", "mass3_m", "mass4_m",
    "amb_state", "amb_setpoint_roll_deg", "amb_setpoint_pitch_deg",
    "amb_target1_m", "amb_target2_m", "amb_target3_m", "amb_target4_m",
    # SDRE / NMPC only, NaN otherwise: last solve, 1 while it is over the solver period, overruns of the goal
    "rw_solve_ms", "rw_solver_overrun", "rw_solver_overruns",
)


def make_row(t_ui, att, tele, masses, rw, rw_goal_deg, amb, amb_setpoint_deg):
    """One CSV row. NaN or "" where a stream has nothing yet

    Args:
        t_ui (float): s, time.time() when the UI got att
        att (hardware_pb2.Attitude): the row's message
        tele (hardware_pb2.RWTele or None): newest wheel telemetry
        masses (hardware_pb2.MassDistance or None): newest mass positions
        rw (tuple or None): (state name, controller name, rw_control_pb2.RWStatus) of a running RW goal
        rw_goal_deg (tuple): roll, pitch, yaw the RW goal drives to, deg
        amb (tuple or None): (state name, amb_control_pb2.AMBStatus) of a running AMB goal
        amb_setpoint_deg (tuple): roll, pitch the AMB goal holds, deg

    Returns:
        list: in the order of COLUMNS
    """
    deg = math.degrees
    row = [att.header.stamp.ToNanoseconds() / 1e9, t_ui, att.header.seq,
           deg(att.roll), deg(att.pitch), deg(att.yaw),
           deg(att.x_rate), deg(att.y_rate), deg(att.z_rate),
           att.q_w, att.q_x, att.q_y, att.q_z]
    if rw is None:
        row += ["STOP", "", ""] + [math.nan] * 3 + [math.nan] * 3 + list(NAN4)
    else:
        name, controller, status = rw
        u = tuple(status.wheel_torques) if len(status.wheel_torques) == 4 else NAN4
        row += [name, controller, int(status.holding), *rw_goal_deg,
                status.torque_x, status.torque_y, status.torque_z, *u]
    motors = tele.motors if tele is not None and len(tele.motors) == 4 else None
    row += [m.rpm for m in motors] if motors else list(NAN4)
    row += [m.torque for m in motors] if motors else list(NAN4)
    row += [m.power for m in motors] if motors else list(NAN4)
    row += [masses.dist_one, masses.dist_two, masses.dist_three, masses.dist_four] if masses else list(NAN4)
    if amb is None:
        row += ["STOP", math.nan, math.nan] + list(NAN4)
    else:
        name, status = amb
        targets = tuple(status.targets) if len(status.targets) == 4 else NAN4
        row += [name, *amb_setpoint_deg, *targets]
    if rw is not None and rw[1] in ("SDRE", "NMPC"):
        status = rw[2]
        row += [1000 * status.solve_time, int(status.solver_overrun), status.solver_overruns]
    else:
        row += [math.nan] * 3
    return row


class Recorder:
    """A CSV file being written, thread safe: start and stop on the Qt
    thread, write from the attitude stream thread"""

    def __init__(self):
        self.lock = threading.Lock()
        self.file = None
        self.writer = None
        self.path = None
        self.rows = 0
        self.started = None  # time.monotonic of start

    @property
    def recording(self):
        return self.file is not None

    def start(self, notes, directory=LOG_DIR):
        """Opens a new file named after the time now and writes the header

        Args:
            notes (list): (name, value) pairs, written as # comment lines
            directory (pathlib.Path): where the file goes, made if missing

        Returns:
            pathlib.Path: the new file
        """
        directory = pathlib.Path(directory)
        directory.mkdir(parents=True, exist_ok=True)
        now = datetime.datetime.now()
        file = tempfile.NamedTemporaryFile(mode="w", prefix=f"{now:%Y-%m-%d_%H%M%S}_",
                                           suffix=".csv", dir=directory, delete=False, newline="")
        path = pathlib.Path(file.name)
        try:
            file.write(f"# HIL rig recording, started {now.isoformat(timespec='seconds')}\n")
            for name, value in notes:
                file.write(f"# {name}: {value}\n")
            writer = csv.writer(file)
            writer.writerow(COLUMNS)
        except OSError:
            file.close()
            raise
        with self.lock:
            self.file, self.writer, self.path = file, writer, path
            self.rows, self.started = 0, time.monotonic()
        return path

    def write(self, row):
        """One row, nothing when not recording"""
        with self.lock:
            if self.writer is not None:
                self.writer.writerow(row)
                self.rows += 1

    def stop(self):
        """Closes the file

        Returns:
            tuple: (path, rows) of the file, (None, 0) when not recording
        """
        with self.lock:
            file, path, rows = self.file, self.path, self.rows
            self.file = self.writer = None
        if file is None:
            return None, 0
        file.close()
        return path, rows
