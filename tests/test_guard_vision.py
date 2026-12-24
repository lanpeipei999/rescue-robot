"""Regress colour evidence and signed recapture through the native controller."""
from pathlib import Path
import tempfile
import unittest

from test_green_negatives import ReplayFrame, cv2
import test_green_mission as replay

m = replay.m


def inspect(*patches):
    frame = ReplayFrame(Path(__file__).parent / "fixtures/shopb_down.png")
    for x, rgb in patches:
        frame.bgr[290:328, x:x+32] = rgb[::-1]
    frame.lab = cv2.cvtColor(frame.bgr, cv2.COLOR_BGR2LAB)
    return m.deep_inspection(frame, "RED")


@unittest.skipIf(cv2 is None, "OpenCV is required for image replay")
class GuardVisionTest(unittest.TestCase):
    def test_dark_reference_needs_both_shoulders(self):
        frame = ReplayFrame(Path(__file__).parent / "fixtures/shopb_down.png")
        for sign in (-1, 1):
            frame.bgr[:] = 150
            for d,y in ((135,112),(145,119),(155,125),(165,134)):
                frame.bgr[y,320+sign*d] = 55
                frame.bgr[y,320-sign*d] = 55
                frame.bgr[y-60,320+sign*d] = 20
            self.assertTrue(m.guard_down(frame))
            frame.bgr[134+40,320+sign*165] = 55
            self.assertFalse(m.guard_down(frame))
            frame.bgr[134+40,320+sign*165] = 150
            frame.bgr[134,320-sign*165] = 150
            self.assertFalse(m.guard_down(frame))

    def test_foreign_objects_reject_and_report_side(self):
        for colour in [(15,15,15), (245,124,24), (99,166,201)]:
            for x, side in [(145,-1), (440,1)]:
                with self.subTest(colour=colour, x=x):
                    self.assertEqual(inspect((x,colour)), (1, side, 0, 0, m.WAIT | m.MULTI, 0))

    def test_partially_occluded_pyramid_vetoes_probe(self):
        frame = ReplayFrame(Path(__file__).parent / "fixtures/shopb_down.png")
        # A small triangular sliver next to the near green. Most of the
        # pyramid is hidden by the cube, so a large area cutoff misses it.
        for j in range(15):
            frame.bgr[204+j, 210:211+j//2] = (16,16,16)
        frame.lab = cv2.cvtColor(frame.bgr, cv2.COLOR_BGR2LAB)
        self.assertEqual(m.deep_inspection(frame,"RED")[4], m.WAIT | m.MULTI)

    def test_ambiguous_sides_and_second_green_reject_without_hint(self):
        cyan = (99,166,201)
        self.assertEqual(inspect((145,cyan), (440,cyan)), replay.MULTIPLE)
        self.assertEqual(inspect((295,cyan)), replay.MULTIPLE)
        self.assertEqual(inspect((145,(80,190,30))), replay.MULTIPLE)

    def test_highlight_restores_only_an_existing_outline(self):
        frame = ReplayFrame(Path(__file__).parent / "fixtures/shopb_diagonal.png")
        # A diagonal dark face on its own retains the shorter original silhouette.
        original = m.deep_inspection(frame, "RED")
        self.assertEqual(original[4], m.TARGET | m.SEATED | m.DEEP)
        self.assertLess(original[3], 24000)
        # Reduce glare on a strip of the top, leaving a bright hole in the outline.
        strip = frame.bgr[:,305:325]
        strip[cv2.inRange(strip, (0,100,0), (105,255,130)) > 0] = (66,155,68)
        frame.lab = cv2.cvtColor(frame.bgr, cv2.COLOR_BGR2LAB)
        inspected = m.deep_inspection(frame, "RED")
        self.assertEqual(inspected[4], m.TARGET | m.SEATED | m.DEEP)
        self.assertGreater(inspected[3], 27000)

    def test_back_off_then_turn_away_from_obstruction(self):
        with tempfile.TemporaryDirectory() as tmp:
            program = replay.trip_harness(Path(tmp))
            for x, side in [(145,-1), (440,1)]:
                with self.subTest(x=x):
                    trip = replay.TripTest()
                    trip.program = program
                    trip.setUp()
                    try:
                        trip.start()
                        trip.enter_guide()
                        trip.until(replay.SEAT, "SEAT", limit=3)
                        trip.until((1,12,-50,32000,m.TARGET | m.SEATED | m.DEEP,0), "PROBE")
                        trip.send(inspect((x,(99,166,201))), yaw=35)
                        self.assertEqual((trip.step, trip.claw), ("RETRY", replay.CLAW_OPEN_US))
                        trip.stop_check()
                        for _ in range(12):
                            trip.send(replay.EMPTY)
                            if trip.v < 0:
                                break
                        self.assertLess(trip.v, 0)
                        for _ in range(4):
                            trip.send(replay.EMPTY, delta=-25)
                        self.assertEqual(trip.heading, 35 + side*140)
                        self.assertGreater(trip.w * side, 0)
                    finally:
                        trip.doCleanups()
