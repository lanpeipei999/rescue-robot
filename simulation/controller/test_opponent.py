"""Exercise the opponent paint and rails through the actual simulated camera."""
import operator
import unittest
from math import radians

import cv2
from referee import BAYS
from run import ReplayFrame, appearance, camera_view, m, make, mj, scene


class OpponentTest(unittest.TestCase):
    def test_blue_bay_warning_before_boundary(self):
        pts, _, _, _ = scene("grid1", .5, 0)
        model, data, _ = make(pts)
        appearance(model, pts)
        renderer = mj.Renderer(model, 480, 640)
        self.addCleanup(renderer.close)
        left, right, _, front = BAYS[1]
        data.qpos[:2] = [(left + right) / 2000, (front + 450) / 1000]
        data.qpos[3:7] = [0, 0, 0, 1]
        data.qpos[11] = radians(106)
        mj.mj_forward(model, data)
        for pitch in (12, 32):
            with self.subTest(pitch=pitch):
                renderer.update_scene(data)
                rgb = camera_view(renderer, data, data.xmat[1].reshape(3, 3), radians(pitch))
                frame = ReplayFrame.__new__(ReplayFrame)
                frame.bgr = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
                frame.lab = cv2.cvtColor(frame.bgr, cv2.COLOR_BGR2LAB)
                self.assertTrue(m.opponent_close(frame, "RED"))
                self.assertFalse(m.opponent_close(frame, "BLUE"))
                lock = m.GreenLock()
                lock.mixed = 32 if pitch == 32 else True
                flags = m.observe(frame, lock, "RED", 100, operator.sub)[4]
                self.assertTrue(flags & m.OPPONENT)
