"""Host camera tests, run from simulation/controller with the MuJoCo dependencies."""
import unittest
from pathlib import Path
from unittest.mock import patch
from grid_model import Predictor

import cv2
import numpy as np

from grid_view import locate
from grid_servo import correction
import run as simulator


class VisualServoTest(unittest.TestCase):
    def setUp(self):
        path = Path("../../tests/fixtures/grid_yaw_plus.png")
        self.frame = cv2.imdecode(np.frombuffer(path.read_bytes(), np.uint8), 1)[:, :, ::-1]

    def test_fit_and_missing_landmarks(self):
        pose, error = locate(self.frame)
        self.assertEqual(pose, (60, 370.75, 1))
        self.assertLess(error, 0.4)
        self.assertIsNone(locate(np.zeros_like(self.frame)))

    def test_fractional_pose(self):
        path = Path("../../tests/fixtures/grid_fractional.png")
        frame = cv2.imdecode(np.frombuffer(path.read_bytes(), np.uint8), 1)
        pose, _ = locate(frame[:, :, ::-1])
        self.assertEqual(pose, (62.5, 370.75, 0.5))

    def test_transient_cyan_motion_between_commands(self):
        model = Predictor(60, 370.75, 0)
        index = 12 + 7 * model.cyan[0]
        initial = model.d.qpos[index]
        offsets = iter([0.0] * 9 + [0.0011] + [0.0] * 10)

        def spike(_, data):
            data.qpos[index] = initial + next(offsets)

        with patch("grid_model.mj.mj_step", side_effect=spike):
            model.run([(1, 0, 0, 0)])
        self.assertEqual(model.d.qpos[index], initial)
        self.assertAlmostEqual(model.peak, 1.1)

    def test_steer_and_brake(self):
        self.assertEqual(correction(self.frame, self.frame)[:2], (0, 0))
        shifted = np.roll(self.frame, (8, -10), axis=(0, 1))
        v, w, seen = correction(self.frame, shifted)
        self.assertLess(v, 0)
        self.assertGreater(w, 0)
        self.assertGreaterEqual(seen, 2)
        self.assertIsNone(correction(self.frame, np.zeros_like(self.frame)))
        self.assertIsNone(correction(self.frame, np.roll(self.frame, 40, axis=1)))

    @unittest.skipUnless(Path("firmware/visual_grid").exists(), "historical --corner command test only")
    def test_no_latched_motor_command(self):
        for command in ("-", "@stop", "@100,25,0"):
            car = simulator.TripTest()
            car.program = Path("firmware/test.exe").resolve()
            car.setUp()
            try:
                car.send(cmd="r4")
                car.trip_team = "RED"
                car.send(obs=(0, -1, 249, 0, simulator.m.HAZARD, 0), cmd="@0,-51,0", ms=20)
                self.assertEqual((car.step, car.w), ("BREAK_CLUSTER", -51))
                car.send(cmd=command, ms=20)
                self.assertEqual((car.step, car.v, car.w), ("HOLD", 0, 0))
            finally:
                car.doCleanups()
