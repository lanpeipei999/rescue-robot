"""Ground-edge target selection and the two native scan views."""
import operator
from pathlib import Path
import tempfile
import unittest

import test_green_mission as replay
import test_hold_guard
from test_green_negatives import ReplayFrame, cv2

m = replay.m
GREEN = (75, 168, 65)
CYAN = (99, 166, 201)


def view(*patches):
    import numpy as np
    frame = ReplayFrame.__new__(ReplayFrame)
    frame.bgr = np.full((480, 640, 3), 165, dtype=np.uint8)
    for x, bottom, size, rgb in patches:
        frame.bgr[bottom-size:bottom, x:x+size] = rgb[::-1]
    frame.lab = cv2.cvtColor(frame.bgr, cv2.COLOR_BGR2LAB)
    return frame


@unittest.skipIf(cv2 is None, "OpenCV is required for image replay")
class PickupViewTest(unittest.TestCase):
    def test_pickup_view_changes_invalidate_previous_measurement(self):
        tracker = m.GreenLock()
        tracker.select_view("DEEP")
        tracker.delivery_view = "ZONE"
        for command, pitch in [("FAN", 12), ("PAD", 32), ("TRACK", 0)]:
            tracker.pick_lock = (0, 300)
            tracker.select_view(command)
            self.assertEqual(tracker.pick_pitch, pitch)
            self.assertIsNone(tracker.pick_lock)
            self.assertIsNone(tracker.delivery_view)
            self.assertFalse(tracker.mixed or tracker.deep or tracker.edge or tracker.wing)
            self.assertFalse(tracker.looking_up or tracker.guide_view)

    def test_rim_can_select_a_supported_end_but_never_bypass_the_mouth(self):
        t = m.GreenLock()
        pair = view((262,330,58,GREEN), (320,330,58,GREEN))
        t.select_view("FAN")
        self.assertFalse(m.pickup_view(pair,t,"RED")[4] & m.PICK)
        t.select_view("RIM")
        obs = m.pickup_view(pair,t,"RED")
        self.assertEqual(obs[4], m.TARGET | m.PICK)
        self.assertGreater(abs(obs[1]), 15)
        t.select_view("TIP")
        self.assertIsNone(t.pick_lock)
        green = (262,400,110,GREEN)
        self.assertEqual(m.pickup_view(view(green,(285,460,70,CYAN)),t,"RED")[4], m.HAZARD)
        self.assertEqual(m.pickup_view(view(green,(217,375,10,(16,16,16))),t,"RED"), replay.EMPTY)
        t.select_view("PAD")
        self.assertFalse(t.rim)

    def test_only_existing_far_lock_can_follow_the_green_above_row_65(self):
        t = m.GreenLock()
        for mode in ("PAD", "TIP"):
            t.select_view(mode)
            clipped = view((297,79,41,GREEN))
            self.assertEqual(m.pickup_view(clipped,t,"RED"),replay.EMPTY)
            self.assertEqual(m.pickup_view(view((297,81,41,GREEN)),t,"RED")[2],482)
            self.assertEqual(m.pickup_view(clipped,t,"RED")[2],488)
            # A nearby cyan always vetoes the lock, even in the extended ROI.
            blocked = view((297,79,41,GREEN),(285,460,70,CYAN))
            self.assertEqual(m.pickup_view(blocked,t,"RED")[4],m.HAZARD)

    def test_tilt_snapshot_used_only_for_matching_tip_and_never_bypasses_cyan(self):
        t = m.GreenLock()
        t.select_view("RIM")
        t.pick_lock = (0,205)
        t.select_view("KEEP")
        t.pick_lock = (110,600)  # a 12 degree projection during servo travel
        t.select_view("KEEP")
        t.select_view("TIP")
        self.assertEqual(t.handoff, (0,205))
        self.assertIsNone(t.pick_lock)
        self.assertEqual(m.pickup_view(view((425,250,64,GREEN)),t,"RED"),replay.EMPTY)
        blocked = view((288,250,64,GREEN),(285,460,70,CYAN))
        self.assertEqual(m.pickup_view(blocked,t,"RED")[4],m.HAZARD)
        self.assertEqual(m.pickup_view(view((288,250,64,GREEN)),t,"RED")[1:3],(0,205))
        self.assertIsNone(t.handoff)
        t.select_view("RIM")
        t.pick_lock = (-30,185)
        t.select_view("KEEP")
        t.select_view("TRACK")
        self.assertIsNone(t.handoff)

    def test_clear_side_and_tracking_in_ground_units(self):
        tracker = m.GreenLock()
        tracker.select_view("FAN")
        frame = view((218,330,48,GREEN), (430,330,48,GREEN), (160,330,45,CYAN))
        obs = m.observe(frame, tracker, "RED", 0, operator.sub)
        x,y = m.ground_mm(454,330,12)
        self.assertEqual(obs, (1,round(x),round(y),48*48,m.PICK | m.TARGET,0))
        # A new, more central object must not replace the tracked edge.
        moved = view((290,330,48,GREEN), (424,330,48,GREEN))
        obs = m.pickup_view(moved, tracker, "RED")
        self.assertEqual(obs[1], round(m.ground_mm(448,330,12)[0]))
        self.assertEqual(tracker.pick_lock, obs[1:3])
        self.assertEqual(m.pickup_view(view((40,330,48,GREEN)), tracker, "RED"), replay.EMPTY)

    def test_locked_pad_rechecks_neighbours_and_thin_black_tip(self):
        green = (262,450,110,GREEN)
        for other in ((105,465,70,GREEN), (0,460,160,GREEN), (217,375,10,(16,16,16)),
                      (407,463,55,(245,124,24))):
            with self.subTest(other=other):
                tracker = m.GreenLock()
                tracker.select_view("PAD")
                self.assertEqual(m.pickup_view(view(green),tracker,"RED")[4],
                                 m.PICK | m.TARGET | m.PICK_NEAR)
                self.assertEqual(m.pickup_view(view(green,other),tracker,"RED"), replay.EMPTY)
                outside = (0,450,70,(16,16,16))
                self.assertEqual(m.pickup_view(view(green,outside),tracker,"RED")[4],
                                 m.PICK | m.TARGET | m.PICK_NEAR)

    def test_central_cyan_veto_during_near_tracking(self):
        tracker = m.GreenLock()
        tracker.select_view("PAD")
        green = (262,400,110,GREEN)
        self.assertEqual(m.pickup_view(view(green),tracker,"RED")[4],
                         m.PICK | m.TARGET | m.PICK_NEAR)
        for x in (285, 303):
            frame = view(green, (x,460,70,CYAN))
            self.assertEqual(m.pickup_view(frame,tracker,"RED"), (0,0,0,0,m.HAZARD,0))


    def test_cut_clear_is_specific_to_downward_cut_view(self):
        tracker = m.GreenLock()
        tracker.select_view("CUT")
        center = view((273,454,95,CYAN))
        side = view((518,454,95,CYAN))
        self.assertEqual(m.observe(center,tracker,"RED",0,operator.sub),
                         (0,0,0,0,m.HAZARD,0))
        self.assertEqual(m.observe(side,tracker,"RED",100,operator.sub),
                         (0,0,0,0,m.CUT_CLEAR,0))
        tracker.select_view("FAN")
        self.assertNotEqual(m.observe(side,tracker,"RED",200,operator.sub)[4], m.CUT_CLEAR)


class PickupControlTest(unittest.TestCase):
    def test_rim_commands_and_native_recovery(self):
        reader = m.CommandReader()
        for command in ("RIM", "TIP", "KEEP"):
            body = "C,%s,42" % command
            self.assertEqual(reader.feed("$" + body + "*" + m.checksum(body)), [(command,42)])
        test_hold_guard.GuardTest().run_guard(
            "-I.", "-DBAY_LAUNCH_X_MM=-150", "-DBAY_LAUNCH_Y_MM=-800",
            "-DZONE_FIRST_RPM=30", source="../../tests/test_native_search.c")

    def enter_native_cut(self, trip):
        trip.send(cmd="r4", ms=20)
        trip.trip_team = "RED"
        trip.send((0,0,0,0,m.HAZARD,0), ms=20)
        self.assertEqual(trip.gaze, "MIX")
        aim = (0,8,120,2450,m.CLUSTER | m.SCATTER,0)
        for _ in range(20):
            trip.send(aim)
            trip.stop_check()
            self.assertEqual(trip.claw, replay.CLAW_OPEN_US)
            if trip.gaze == "CUT":
                break
        self.assertEqual((trip.step, trip.gaze, trip.actual_pitch),
                         ("BREAK_CLUSTER", "CUT", replay.LOW_SCAN_US))
        # A late MIX frame cannot authorize the push.
        trip.send(aim)
        trip.stop_check()
        trip.send((0,0,0,0,m.CUT_CLEAR,0))
        self.assertGreater(trip.v, 0)

    def test_correct_lateral_offset_before_lowering(self):
        with tempfile.TemporaryDirectory() as tmp:
            trip = replay.TripTest()
            trip.program = replay.trip_harness(Path(tmp))
            trip.setUp()
            try:
                self.enter_native_cut(trip)
                trip.send((0,0,0,0,m.HAZARD,0))
                for _ in range(10):
                    trip.send(replay.EMPTY, delta=-30)
                for _ in range(12):
                    if trip.gaze == "FAN":
                        break
                    trip.send(replay.EMPTY)
                target = (1,0,170,4500,m.TARGET | m.PICK,0)
                trip.until(target, "APPROACH")
                for _ in range(12):
                    trip.send(target)
                    if trip.gaze == "PAD":
                        break
                self.assertEqual(trip.gaze, "PAD")
                near = m.TARGET | m.PICK | m.PICK_NEAR
                for dx in (-13,-13,-13,14,9):
                    self.assertEqual(trip.send((1,dx,84,24000,near,0)), "APPROACH")
                    self.assertEqual((trip.v, trip.claw), (0, replay.CLAW_OPEN_US))
                    self.assertLess(dx * trip.w, 0)
                trip.until((1,-8,84,24000,near,0), "SEAT")
                self.assertEqual(trip.gaze, "DEEP")
            finally:
                trip.doCleanups()

    def test_stop_for_pitch_switch_and_reject_target_jump(self):
        with tempfile.TemporaryDirectory() as tmp:
            trip = replay.TripTest()
            trip.program = replay.trip_harness(Path(tmp))
            trip.setUp()
            try:
                self.enter_native_cut(trip)
                trip.send((0,0,0,0,m.HAZARD,0))
                trip.stop_check()
                for _ in range(10):
                    trip.send(replay.EMPTY, delta=-30)
                for _ in range(12):
                    trip.send(replay.EMPTY)
                    if trip.gaze == "FAN":
                        break
                self.assertEqual((trip.gaze, trip.pitch), ("FAN", replay.CENTER_US))
                target = (1,0,235,4500,m.TARGET | m.PICK,0)
                trip.until(target, "APPROACH")
                for _ in range(12):
                    trip.send(target)
                    trip.stop_check()
                    self.assertEqual(trip.claw, replay.CLAW_OPEN_US)
                    if trip.gaze == "PAD":
                        break
                self.assertEqual((trip.gaze, trip.actual_pitch), ("PAD", replay.LOW_SCAN_US))
                trip.send(target)
                trip.stop_check()
                self.assertEqual(trip.claw, replay.CLAW_OPEN_US)
                jumped = (1,-140,235,5100,m.TARGET | m.PICK | m.PICK_NEAR,0)
                self.assertEqual(trip.send(jumped), "RELOCATE")
                self.assertEqual(trip.claw, replay.CLAW_OPEN_US)
            finally:
                trip.doCleanups()
