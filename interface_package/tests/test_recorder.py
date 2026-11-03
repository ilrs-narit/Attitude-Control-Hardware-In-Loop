"""Tests for hil_interface/ui/recorder.py: the CSV a recording writes

    python -m unittest tests/test_recorder.py -v
"""

import csv
import datetime
import math
import pathlib
import tempfile
import threading
import unittest
from unittest import mock

from hil_interface.grpc_gen import amb_control_pb2, hardware_pb2, rw_control_pb2
from hil_interface.ui.recorder import COLUMNS, Recorder, make_row


def attitude(seq):
    att = hardware_pb2.Attitude(roll=math.radians(1), pitch=math.radians(-2), yaw=math.radians(30),
                                z_rate=math.radians(5), q_w=1.0)
    att.header.seq = seq
    att.header.stamp.FromNanoseconds(1_700_000_000_500_000_000)
    return att


def read(path):
    """(comment lines, header, rows) of a recording"""
    lines = pathlib.Path(path).read_text().splitlines()
    comments = [line for line in lines if line.startswith("#")]
    table = list(csv.reader(line for line in lines if not line.startswith("#")))
    return comments, table[0], table[1:]


class TestRecorder(unittest.TestCase):
    def setUp(self):
        self.dir = tempfile.TemporaryDirectory()
        self.addCleanup(self.dir.cleanup)
        self.recorder = Recorder()

    def test_sessions_started_at_the_same_instant_keep_both_files(self):
        instant = datetime.datetime(2026, 11, 3, 12, 0, 0)
        with mock.patch("hil_interface.ui.recorder.datetime.datetime") as clock:
            clock.now.return_value = instant
            first = self.recorder.start([], self.dir.name)
            self.recorder.write(["first run"])
            self.recorder.stop()
            second = self.recorder.start([], self.dir.name)
            self.recorder.write(["second run"])
            self.recorder.stop()
        self.assertNotEqual(first, second)
        self.assertEqual(read(first)[2], [["first run"]])
        self.assertEqual(read(second)[2], [["second run"]])

    def test_rows_without_goals_or_telemetry(self):
        path = self.recorder.start([("PD gains", "wn 0.5")], self.dir.name)
        self.recorder.write(make_row(10.0, attitude(7), None, None, None, (0, 0, 0), None, (0.41, 0.3)))
        self.assertEqual(self.recorder.stop(), (path, 1))
        comments, header, rows = read(path)
        self.assertIn("# PD gains: wn 0.5", comments)
        self.assertEqual(tuple(header), COLUMNS)
        row = dict(zip(header, rows[0]))
        self.assertEqual(len(rows[0]), len(COLUMNS))
        self.assertEqual(row["seq"], "7")
        self.assertAlmostEqual(float(row["t_rig_s"]), 1_700_000_000.5)
        self.assertAlmostEqual(float(row["yaw_deg"]), 30.0)
        self.assertAlmostEqual(float(row["z_rate_dps"]), 5.0)
        self.assertEqual((row["rw_state"], row["amb_state"]), ("STOP", "STOP"))
        self.assertEqual(row["u1_Nm"], "nan")
        self.assertEqual(row["mass4_m"], "nan")

    def test_rows_with_every_stream(self):
        tele = hardware_pb2.RWTele(motors=[hardware_pb2.RWMotor(motor_id=k, rpm=100 * k, torque=0.001 * k)
                                           for k in range(1, 5)])
        masses = hardware_pb2.MassDistance(dist_one=0.1, dist_two=0.2, dist_three=0.3, dist_four=0.4)
        rw = rw_control_pb2.RWStatus(state=rw_control_pb2.RW_HOVER, controller=rw_control_pb2.RW_LQR, holding=True,
                                     torque_z=-0.01, wheel_torques=[0.01, -0.02, 0.03, -0.04])
        amb = amb_control_pb2.AMBStatus(state=amb_control_pb2.AMB_BALANCE, targets=[0.2, 0.21, 0.22, 0.23])
        path = self.recorder.start([], self.dir.name)
        self.recorder.write(make_row(10.0, attitude(1), tele, masses, ("HOVER", "LQR", rw), (0.0, 0.0, 0.0),
                                     ("BALANCE", amb), (0.41, 0.3)))
        self.recorder.stop()
        _, header, rows = read(path)
        row = dict(zip(header, rows[0]))
        self.assertEqual((row["rw_state"], row["rw_controller"], row["rw_holding"]), ("HOVER", "LQR", "1"))
        self.assertEqual([float(row[f"u{k}_Nm"]) for k in range(1, 5)], [0.01, -0.02, 0.03, -0.04])
        self.assertEqual(float(row["rw3_rpm"]), 300.0)
        self.assertAlmostEqual(float(row["rw2_torque_Nm"]), 0.002)
        self.assertEqual(float(row["mass2_m"]), 0.2)
        self.assertEqual((row["amb_state"], float(row["amb_setpoint_roll_deg"])), ("BALANCE", 0.41))
        self.assertEqual(float(row["amb_target4_m"]), 0.23)

    def test_write_after_stop_and_from_threads(self):
        path = self.recorder.start([], self.dir.name)
        row = make_row(0.0, attitude(1), None, None, None, (0, 0, 0), None, (0, 0))
        threads = [threading.Thread(target=lambda: [self.recorder.write(row) for _ in range(100)]) for _ in range(4)]
        for thread in threads:
            thread.start()
        for thread in threads:
            thread.join()
        self.assertEqual(self.recorder.stop(), (path, 400))
        self.recorder.write(row)  # not recording: nothing, no error
        self.assertEqual(self.recorder.stop(), (None, 0))
        self.assertEqual(len(read(path)[2]), 400)


if __name__ == "__main__":
    unittest.main()
