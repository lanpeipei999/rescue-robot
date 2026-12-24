"""Host replay of camera evidence through the compiled F407 mission controller."""
import operator
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import Mock, patch

from test_k230_uart import build_harness, FIRMWARE
from test_green_negatives import ReplayFrame

sys.path.insert(0, str(FIRMWARE.parent / "k230"))
try:
    import k230_green_mission as m
finally:
    sys.path.pop(0)


class Blob:
    def __init__(self, x, y, w, h, count=None):
        self.box = x, y, w, h
        self.count = w * h if count is None else count

    def rect(self):
        return self.box

    def pixels(self):
        return self.count

    def cx(self):
        return m.center(self.box)[0]

    def cy(self):
        return m.center(self.box)[1]


class Field:
    """Two colored floors, a divider and front rail with a green block on top."""
    def __init__(self, team="RED", block=(100, 260, 40, 40), clipped=False):
        self.team = team
        self.block = Blob(*block) if block else None
        self.rail = self.divider = True
        self.bays = [Blob(70, 194, 240, 205), Blob(326, 194, 240, 205)]
        if clipped:
            self.bays = [Blob(90, 194, 278, 205), Blob(389, 194, 251, 205)]

    def find_blobs(self, thresholds, **kwargs):
        if thresholds == [m.GREEN]:
            return [self.block] if self.block is not None else []
        return self.bays if thresholds == m.ZONE_COLORS[self.team] else []

    def get_pixel(self, x, y):
        assert 0 <= x < 640 and 0 <= y < 480
        if self.rail and 399 <= y < 430:
            return 154, 22, 159
        for b in [self.block] + self.bays:
            if b is None:
                continue
            a, c, w, h = b.rect()
            if a <= x < a + w and c <= y < c + h:
                if b is self.block:
                    return 65, 162, 64
                return (200, 65, 50) if self.team == "RED" else (27, 82, 176)
        return (33, 28, 22) if self.divider else (180, 180, 180)


class ShopBFrameTest(unittest.TestCase):
    def frame(self, key):
        return ReplayFrame(Path(__file__).parent / ("fixtures/shopb_"+key+".png"))

    def test_mixed_view_uses_cut_only_after_request(self):
        frame = self.frame("corner")
        tracker = m.GreenLock()
        self.assertEqual(m.observe(frame, tracker, "RED", 0, operator.sub)[4], m.HAZARD)
        tracker.mixed = True
        track, dx, distance, pixels, flags, _ = m.observe(frame, tracker, "RED", 100, operator.sub)
        self.assertEqual((track, flags), (0, m.CLUSTER | m.SCATTER))
        self.assertTrue(75 <= abs(distance) <= 225)
        self.assertGreater(pixels, 240)

    def test_mixed_candidates_prefer_clear_side(self):
        left, right = Blob(180,260,55,58), Blob(385,260,55,58)
        cyan = Blob(115,260,55,58)
        frame = Mock()
        frame.find_blobs.side_effect = lambda labs, **kw: [cyan] if labs == [m.LIGHT_BLUE] else []
        for candidates in ([left,right],[right,left]):
            self.assertEqual(m.mixed_field(frame, candidates, candidates), (right,None))

    def test_dark_neighbour_enables_distant_narrow_cut_without_orange(self):
        frame = Mock()
        dark = Blob(255,234,40,33)
        frame.find_blobs.side_effect = lambda labs, **kw: [dark] if labs == [(0,14,-10,10,-10,10)] else []
        narrow = Blob(292,210,58,38)
        target, cut = m.mixed_field(frame, [narrow], [])
        self.assertIsNone(target)
        self.assertEqual(cut[4], m.CLUSTER | m.SCATTER)
        self.assertTrue(450 < 2*abs(cut[2]) <= 750)
        self.assertEqual(m.mixed_field(frame, [narrow], [], pitch=32), (None,None))

    def test_clear_side_at_both_scan_pitches(self):
        left,right = Blob(155,260,55,58),Blob(435,260,55,58)
        frame = Mock()
        cyan = Blob(102,260,55,58)
        frame.find_blobs.side_effect = lambda labs, **kw: [cyan] if labs == [m.LIGHT_BLUE] else []
        for pitch in (12,32):
            self.assertEqual(m.mixed_field(frame,[left,right],[left,right],pitch), (right,None))

    def test_far_pair_cannot_confirm_delivery(self):
        frame = self.frame("far_pair")
        lock = m.GreenLock()
        lock.set_gaze(True)
        zone = m.observe_zone(frame, "RED", None, lock)
        self.assertIsNotNone(zone)
        self.assertFalse(zone[1])
        lock.delivery_view = "DROP"
        self.assertIsNone(m.observe_zone(frame, "RED", None, lock))
        self.assertIsNone(m.distant_pair(Field(), [(246,212,77,4),(345,215,101,5)]))

    def test_inward_edge_and_corner_veto(self):
        obs = m.wing_observation(self.frame("wing"), "RED", -1)
        self.assertEqual(obs[4], m.WING)
        self.assertLess(abs(obs[1]+41), 4)
        self.assertLess(abs(obs[2]-156), 6)
        frame = self.frame("corner")
        self.assertEqual(m.corner_hint(frame)[0], -1)
        self.assertEqual(m.observe(frame, m.GreenLock(), "RED", 0, operator.sub)[4], m.HAZARD)

    def test_raised_guard_clearance(self):
        for name, expected in (("blocked",1), ("clear",0)):
            frame = self.frame(name)
            blobs = m.green_blobs(frame)[0]
            target = max(blobs, key=lambda b:b.pixels())
            self.assertEqual(m.guard_blocker(frame,target,blobs), expected)

    def test_deep_foreign_and_second_green_veto(self):
        import cv2
        for rgb in ((15,15,15), (245,124,24), (99,166,201), (80,190,30)):
            with self.subTest(rgb=rgb):
                frame = self.frame("down")
                frame.bgr[290:328,145:177] = rgb[::-1]
                frame.lab = cv2.cvtColor(frame.bgr, cv2.COLOR_BGR2LAB)
                self.assertEqual(m.deep_inspection(frame, "RED")[4], m.WAIT | m.MULTI)

    def test_deep_shadow_requires_complete_silhouette(self):
        obs = m.deep_inspection(self.frame("shadow"), "RED")
        self.assertEqual(obs[4], m.TARGET | m.SEATED | m.DEEP)
        self.assertGreater(obs[3], 35000)
        self.assertEqual(m.deep_inspection(self.frame("clipped"), "RED")[4], m.WAIT)

    def test_closed_guard_and_rotated_cube(self):
        self.assertFalse(m.guard_down(self.frame("tipped")))
        for name in ("down", "diagonal"):
            self.assertEqual(m.deep_inspection(self.frame(name), "RED")[4],
                             m.TARGET | m.SEATED | m.DEEP)


class DistantGreenTest(unittest.TestCase):
    def test_shopb_vision_source(self):
        self.assertEqual(Path(m.__file__).resolve(), (FIRMWARE.parent/"k230/k230_green_mission.py").resolve())
        self.assertFalse((FIRMWARE.parents[1]/"vision/k230/k230_green_mission.py").exists())

    def test_cyan_is_not_an_opponent_floor(self):
        for name in ("blue0", "blue69", "cyan_grid"):
            frame = ReplayFrame(Path(__file__).parent / ("fixtures/"+name+".png"))
            self.assertFalse(m.opponent_close(frame, "RED"))
        self.assertEqual(m.observe(frame, m.GreenLock(), "RED", 0, operator.sub)[4], m.HAZARD)
        self.assertTrue(m.opponent_close(Field("BLUE"), "RED"))

    def test_measured_corridor_and_clipping(self):
        self.assertIsNone(m.ground_mm(320,479,36))
        self.assertIsNone(m.ground_mm(320,10,12))
        self.assertGreater(abs(m.ground_mm(61,349,12)[0]),85)
        self.assertLess(abs(m.ground_mm(353,405,12)[0]),85)
        row = [Blob(269,261,49,49),Blob(322,261,49,49)]
        self.assertTrue(m.row_endpoint(row[1],row))
        self.assertFalse(m.row_endpoint(row[1],row+[Blob(375,261,49,49)]))
        self.assertFalse(m.row_endpoint(row[1],[row[1],Blob(110,261,49,49)]))

    def test_deep_recheck_requires_unique_face(self):
        frame = ReplayFrame(Path(__file__).parent/"fixtures/deep_single.png")
        lock = m.GreenLock()
        lock.deep = True
        self.assertEqual(m.observe(frame,lock,"RED",0,operator.sub)[4], m.DEEP|m.TARGET|m.SEATED)
        lock.set_gaze(True)
        self.assertFalse(lock.deep)
        field = Field("RED", None)
        field.find_blobs = lambda t, **kw: [Blob(160,155,155,105),Blob(315,155,155,105)] if t==[m.GREEN] else []
        self.assertEqual(m.deep_inspection(field,"RED")[4],m.WAIT|m.MULTI)


    def test_partial_top_edge_is_not_a_second_face(self):
        face = Blob(219,309,153,101,13738)
        self.assertTrue(m.in_guide(face,[face,Blob(255,226,59,2,60)],False,m.OPEN_GUIDE_ROI,True))
        for height, pixels, expected in ((2,99,True),(2,180,False),(7,130,False)):
            edge = Blob(263,226,98,height,pixels)
            self.assertEqual(m.in_guide(face,[face,edge],False,m.OPEN_GUIDE_ROI,True),expected)

    def test_turn_side_requires_prior_look_and_one_face(self):
        frame = ReplayFrame(Path(__file__).parent / "fixtures/turn_side.png")
        lock = m.GreenLock()
        lock.set_gaze(False)
        self.assertFalse(m.observe(frame, lock, "RED", 0, operator.sub)[4] & m.SEATED)
        lock.set_gaze(True)
        lock.set_gaze(False)
        obs = m.observe(frame, lock, "RED", 100, operator.sub)
        self.assertEqual(obs[4], m.TARGET | m.SEATED)
        self.assertGreaterEqual(obs[1], 145)
        side = Blob(400, 330, 200, 150)
        self.assertIs(m.guard_side_face([side]), side)
        self.assertIsNone(m.guard_side_face([side, Blob(60, 330, 160, 150)]))

    def test_shopb_compact_face_rejects_neighbour_and_clipping(self):
        face = Blob(246,294,148,99,13207)
        self.assertTrue(m.in_guide(face,[face,Blob(259,215,122,2,124)]))
        self.assertFalse(m.in_guide(face,[face,Blob(151,300,85,95)]))
        self.assertFalse(m.shopb_face(Blob(246,381,148,99,13207)))
        self.assertFalse(m.shopb_face(Blob(110,294,148,99,13207)))

    def test_shopb_distant_floor_is_look_only(self):
        field = Field("RED", None)
        field.bays = [Blob(150,391,138,8), Blob(300,391,138,8)]
        lock = m.GreenLock()
        self.assertIsNone(m.observe_zone(field,"RED",None,lock))
        lock.set_gaze(True)
        self.assertEqual(m.observe_zone(field,"RED",None,lock),(-101,False))
        field.divider=False
        self.assertIsNone(m.observe_zone(field,"RED",None,lock))
        field.divider=True
        lock.delivery_view="ZONE"
        self.assertIsNone(m.observe_zone(field,"RED",None,lock))

    def test_top_pair_split_and_choose_nearer_center(self):
        frame = ReplayFrame(Path(__file__).parent / "fixtures/top_pair_2300.jpg")
        tracker = m.GreenLock()
        for tick in range(0, 800, 100):
            obs = m.observe(frame, tracker, "DIRECT", tick, operator.sub)
            self.assertEqual(len(tracker.front_pair), 2)
            left, right = tracker.front_pair
            self.assertLess(left.cx(), 220)
            self.assertGreater(right.cx(), 360)
            if tick >= 200:
                self.assertEqual(obs[4], m.TARGET | m.MULTI)
                self.assertTrue(40 < obs[1] < 100)
        tracker = m.GreenLock(checking=True)
        self.assertEqual(m.observe(frame, tracker, "DIRECT", 0, operator.sub)[4], m.WAIT)

    def test_entry_geometry_and_local_fill(self):
        for x in (181,220,260):
            b = Blob(x,258,200,210,30000)
            self.assertTrue(m.reaches_mouth(b,m.GUIDE_ROI))
            self.assertTrue(m.in_guide(b,[b,Blob(505,245,125,180)]))
            sparse = Blob(x,258,200,210,16000)
            self.assertFalse(m.in_guide(sparse,[sparse,Blob(505,245,125,180)]))
        self.assertFalse(m.reaches_mouth(Blob(295,104,179,227),m.GUIDE_ROI))
        self.assertFalse(m.reaches_mouth(Blob(390,205,200,200),m.GUIDE_ROI))

    def test_front_pair_independent_faces(self):
        frame = ReplayFrame(Path(__file__).parent / "fixtures/near_faces_2200.jpg")
        tracker = m.GreenLock()
        for tick in (0,100,200,300):
            obs = m.observe(frame,tracker,"DIRECT",tick,operator.sub)
            self.assertEqual(len(tracker.front_pair),2)
        self.assertEqual(obs[4],m.MULTI|m.TARGET)
        self.assertTrue(80 <= obs[1] <= 100)

    def test_stagger_is_two_even_if_connected(self):
        tracker = m.GreenLock()
        for img in ("near_faces_2200","stagger_2200"):
            frame = ReplayFrame(Path(__file__).parent / ("fixtures/"+img+".jpg"))
            for _ in range(3):
                result = m.observe(frame,tracker,"DIRECT",0,operator.sub)
            self.assertEqual(result[4],65)
        self.assertLess(abs(result[1]),20)
        self.assertLess(result[3],45000)
        frame = ReplayFrame(Path(__file__).parent / "fixtures/stagger_2300.jpg")
        check = m.GreenLock(checking=True)
        for i in range(5):
            self.assertFalse(m.observe(frame,check,"DIRECT",100*i,operator.sub)[4] & m.SEATED)

    def test_outer_left_cannot_inflate_guide_measurement(self):
        frame = ReplayFrame(Path(__file__).parent / "fixtures/outer_left_2300.jpg")
        tracker = m.GreenLock(checking=True)
        for i in range(8):
            obs = m.observe(frame,tracker,"DIRECT",100*i,operator.sub)
            if i >= 2:
                self.assertEqual(obs[4], m.SEATED|m.TARGET)
                self.assertTrue(-42 < obs[1] < -20)
                self.assertTrue(41000 < obs[3] < 53000)
        for photo in ("touching_light_seam_2300","touching_green_2300"):
            frame = ReplayFrame(Path(__file__).parent / ("fixtures/"+photo+".jpg"))
            self.assertIsNone(m.guide_component(frame,m.green_blobs(frame)[0][0],m.GUIDE_ROI))

    def test_closed_claw_photo_is_seated_with_static_roi(self):
        frame = ReplayFrame(Path(__file__).parent / "fixtures/solo_closed.jpg")
        green, _ = m.green_blobs(frame)
        target = max(green, key=lambda b: b.pixels())
        self.assertTrue(m.in_guide(target, green))
        for other in (Blob(252, 300, 17, 30), Blob(348, 320, 40, 40)):
            self.assertFalse(m.in_guide(target, green + [other]))

    def test_no_seam_is_not_a_single_or_a_push(self):
        frame = Mock()
        frame.find_blobs.return_value = [Blob(90, 0, 398, 232, 77000)]
        for stripe in (0, 50):
            frame.get_pixel.side_effect = lambda x,y: (15, 35 if abs(x-290)<stripe else 150, 20)
            tracker = m.GreenLock()
            for tick in range(0, 600, 100):
                self.assertEqual(m.observe(frame, tracker, "DIRECT", tick, operator.sub)[4], m.WAIT)

    def test_near_clusters_may_touch_sides_or_bottom_only(self):
        for x, y in ((0, 200), (440, 200), (220, 400), (0, 400)):
            frame = Mock()
            frame.find_blobs.return_value = [Blob(x, y, 200, 80, 15000)]
            obs = m.observe(frame, m.GreenLock(), "DIRECT", 0, operator.sub)
            self.assertEqual(obs[4], m.CLUSTER)
            self.assertFalse(m.is_cluster(Blob(x, y, 200, 80, 14999)))
        self.assertFalse(m.is_cluster(Blob(0, 120, 200, 79)))
        self.assertFalse(m.is_cluster(Blob(0, 0, 200, 80)))
        self.assertFalse(m.is_cluster(Blob(0, 200, 440, 80)))
        self.assertFalse(m.is_cluster(Blob(0, 200, 300, 200, 15000)))
        self.assertTrue(m.is_cluster(Blob(1, 200, 60, 24)))

    def test_all_teams_select_clear_cube_over_centred_pair(self):
        for team in ("RED", "BLUE", "DIRECT"):
            with self.subTest(team=team):
                frame, tracker = Mock(), m.GreenLock()
                pair = [Blob(294, 230, 50, 50), Blob(346, 230, 50, 50)]
                clear = Blob(135, 225, 48, 48)
                frame.get_pixel.return_value = (100, 100, 100)
                frame.find_blobs.side_effect = lambda colors, **kw: (
                    [] if colors in m.ZONE_COLORS.values() else pair + [clear])
                for t in (0, 100, 200):
                    result = m.observe(frame, tracker, team, t, operator.sub)
                self.assertEqual(result[1], clear.cx() - 320)
                self.assertTrue(result[4] & m.TARGET)

    def test_direct_prefers_front_corner_in_two_by_four(self):
        frame, tracker = Mock(), m.GreenLock()
        frame.find_blobs.return_value = [Blob(x, y, 40, 40)
            for x in (237,279,321,363) for y in (210,252)]
        for t in (0,100,200):
            result = m.observe(frame, tracker, "DIRECT", t, operator.sub)
        self.assertEqual((abs(result[1]), result[2]), (63, 32))

    def test_diagonal_cube_remains_locked_through_pitch_sweep(self):
        tracker, frame = m.GreenLock(), Mock()
        # Measured with a 45 degree cube outside the tips, 1900..2300 us.
        clips = [Blob(249, 403, 189, 77, 8500), Blob(248, 308, 193, 172, 24832),
                 Blob(245, 206, 199, 223, 28312), Blob(244, 155, 203, 227, 29426),
                 Blob(239, 89, 214, 235, 31671), Blob(237, 36, 222, 245, 34219),
                 Blob(231, 0, 238, 222, 36510)]
        for b in (clips[0], clips[-1]):
            self.assertFalse(m.is_candidate(b))
            self.assertFalse(m.in_guide(b, [b]))
        self.assertFalse(m.is_candidate(clips[1]))
        self.assertTrue(m.is_candidate(clips[1], allow_bottom=True))
        self.assertTrue(m.in_guide(clips[1], [clips[1]]))
        frame.find_blobs.return_value = [Blob(248, 244, 180, 185, 22500)]
        for i in range(3):
            m.observe(frame, tracker, "DIRECT", i * 100, operator.sub)
        self.assertTrue(tracker.locked)
        for i, b in enumerate(clips):
            if i == 6:
                tracker.set_gaze(False)
            frame.find_blobs.return_value = [b]
            report = m.observe(frame, tracker, "DIRECT", 300 + i * 100, operator.sub)
            self.assertEqual(report[4], m.TARGET, b.rect())
        self.assertLess(report[2], 0)
        self.assertFalse(m.in_guide(Blob(231, 0, 238, 222, 36510), []))

    def test_touching_corners_at_2300(self):
        frame, tracker = Mock(), m.GreenLock()
        frame.find_blobs.return_value = [Blob(212, 191, 219, 231, 44666)]
        for t in (0, 100, 200):
            m.observe(frame, tracker, "DIRECT", t, operator.sub)
        tracker.set_gaze(False)
        merged = Blob(158, 231, 482, 249, 82476)
        left = Blob(161, 385, 232, 65, 14748)
        right = Blob(425, 385, 215, 65, 12649)
        noise = Blob(419, 397, 13, 15, 82)
        for parts in ([left, noise], [Blob(161, 385, 479, 65)],
                      [left, Blob(396, 385, 200, 65)], [left, right, noise]):
            frame.find_blobs.return_value = parts
            self.assertEqual(m.merged_mouth_pair(frame, [merged]), right in parts)
        clipped = [Blob(155, 279, 230, 182, 39000), Blob(385, 228, 255, 252, 43002)]
        self.assertTrue(m.merged_mouth_pair(frame, clipped))
        self.assertFalse(m.merged_mouth_pair(frame, clipped[:1]))
        frame.find_blobs.side_effect = lambda *a, **kw: (
            [right, noise, left] if kw.get("roi") == (0, 385, 640, 65) else [merged])
        for t in (300, 400, 500):
            self.assertEqual(m.observe(frame, tracker, "DIRECT", t, operator.sub), MULTIPLE)
        tracker.carrying = True
        self.assertTrue(m.observe(frame, tracker, "DIRECT", 600, operator.sub)[4] & m.MULTI)

    def test_pair_evidence_outside_dynamic_mouth_is_ignored(self):
        frame = Mock()
        # With static GUIDE_ROI (no white-claw detection), only evidence outside GUIDE_ROI is ignored.
        pair = [Blob(230, 130, 410, 238, 84200)]
        frame.get_pixel.side_effect = lambda x, y: (30, 100, 50) if abs(x - 435) < 4 else (40, 150, 60)
        band = [Blob(161, 385, 232, 65), Blob(425, 385, 215, 65)]
        def detect(colors, **kw):
            return band if "roi" in kw else pair
        frame.find_blobs.side_effect = detect
        self.assertIsNotNone(m.seam_rect(frame, pair, None, True))
        self.assertTrue(m.merged_mouth_pair(frame, [Blob(158, 231, 482, 249, 82476)]))
    def test_backoff_pair_needs_recent_matching_seam(self):
        frame = Mock()
        tracker = m.GreenLock(checking=True)
        def see(t, y, x=230, seam=True):
            frame.find_blobs.return_value = [Blob(x, y, 410, 238, 84200)]
            frame.get_pixel.side_effect = lambda u,v: (
                (30,100,50) if seam and abs(u-x-205)<4 else (40,150,60))
            return m.observe(frame, tracker, "DIRECT", t, operator.sub)[4] & m.MULTI
        self.assertFalse(see(0, 60))
        self.assertTrue(see(100, 130))
        self.assertTrue(see(200, 90))
        self.assertTrue(see(300, 55))
        self.assertFalse(see(400, 55, seam=False))
        self.assertFalse(see(500, 55, x=130))
        self.assertFalse(see(1000, 55))
        for width in (1, 2):
            frame.get_pixel.side_effect = lambda u,v: (
                (30,100,50) if 434 <= u < 434+width else (40,150,60))
            self.assertEqual(m.seam_rect(frame, [Blob(230,130,410,238,84200)],
                                         None, True) is not None, width == 2)

    def test_light_seam_continuity_and_contrast(self):
        frame = Mock()
        pair = [Blob(222, 204, 418, 240, 88900)]
        for level, jump, expected in ((109, 0, True), (113, 0, False), (109, 14, False)):
            def pixel(x, y):
                centre = 433 + (y-258)//11 + jump * (((y-258)//21) % 2)
                return (30, level if abs(x-centre) <= 3 else 140, 50)
            frame.get_pixel.side_effect = pixel
            self.assertEqual(m.dark_seam_pair(frame, pair), expected)
        self.assertFalse(m.dark_seam_pair(frame, [Blob(210, 175, 240, 245)]))

    def test_dark_seam_requires_consistent_green_faces(self):
        frame = Mock()
        pair = [Blob(215, 178, 425, 252, 87046)]
        for dark, expected in (
                (lambda x,y: abs(x-440) <= 4, True),
                (lambda x,y: False, False),
                (lambda x,y: x >= 440, False),
                (lambda x,y: x == 439, False),
                (lambda x,y: abs(x-440) <= 5 and y < 300, False),
                (lambda x,y: abs(x-435-(y-300)//3) <= 5, False)):
            frame.get_pixel.side_effect = lambda x,y: (20,50,30) if dark(x,y) else (40,150,60)
            self.assertEqual(m.dark_seam_pair(frame, pair), expected)
        frame.get_pixel.side_effect = lambda x,y: (40,40,40) if abs(x-440)<6 else (150,150,150)
        self.assertFalse(m.dark_seam_pair(frame, pair))
        frame.get_pixel.reset_mock()
        self.assertFalse(m.dark_seam_pair(frame, [Blob(210,175,240,245)]))
        frame.get_pixel.assert_not_called()

    def test_bench_cubes_and_guide_count(self):
        frame, tracker = Mock(), m.GreenLock()
        single = Blob(212, 191, 219, 231, 44666)
        left = Blob(40, 154, 252, 248, 46219)
        right = Blob(328, 205, 229, 226, 45425)
        far = Blob(354, 289, 14, 14, 135)
        self.assertTrue(m.is_candidate(far))
        self.assertFalse(m.in_guide(Blob(280, 280, 80, 80), []))
        def see(t, *blobs):
            frame.find_blobs.return_value = list(blobs)
            return m.observe(frame, tracker, "DIRECT", t, operator.sub)
        for t in (0, 100, 200):
            result = see(t, single)
        self.assertEqual(result[4], m.TARGET)
        self.assertFalse(see(300, left, right)[4] & m.MULTI)
        tracker.set_gaze(False)
        for t in (400, 500, 600):
            self.assertEqual(see(t, left, right, far),
                             (1, 122, 78, 45425, m.TARGET | m.MULTI, 0))
        frame.get_pixel.return_value = (40,150,60)  # Uniform region, no seam.
        self.assertEqual(see(700, Blob(32, 155, 530, 245)), LOST)
        self.assertEqual(see(800, right), LOST)
        # The old separation override let a 121 px jump bypass the lock gate.
        self.assertEqual(see(900, single), LOST)
        self.assertEqual(tracker.box, right.rect())
        centred = Blob(222, 191, 219, 231, 44666)
        for t in (1000, 1100):
            self.assertEqual(see(t, centred), LOST)
        self.assertEqual(see(1200, centred)[4], m.TARGET | m.SEATED)
        self.assertEqual(see(1300, single, Blob(68, 82, 14, 13))[4], m.TARGET | m.SEATED)

    def test_green_samples_at_the_bottom_edge(self):
        lo_l, hi_l, lo_a, hi_a, lo_b, hi_b = m.GREEN
        for l, a, b in [(19, -15, 6), (31, -24, 21)]:
            self.assertTrue(lo_l <= l <= hi_l and lo_a <= a <= hi_a and lo_b <= b <= hi_b)
        # Only the top of the real cube was visible at this pitch.
        edge = Blob(246, 447, 167, 33, 4960)
        self.assertFalse(m.is_candidate(edge))
        self.assertFalse(m.in_guide(edge, [edge]))

    def test_match_without_box_is_safe(self):
        self.assertIsNone(m.GreenLock().match([Blob(100, 100, 20, 20)]))

    def test_same_size_neighbour_cannot_take_over_after_loss(self):
        tracker = m.GreenLock()
        target = Blob(250, 180, 40, 40)
        neighbour = Blob(350, 180, 40, 40)
        for now in (0, 100, 200):
            tracker.update([target, neighbour], now, operator.sub)
        original = tracker.box
        self.assertIsNone(tracker.update([neighbour], 300, operator.sub))
        self.assertEqual(tracker.box, original)

    def test_merge_then_split_requires_three_frame_reconfirmation(self):
        tracker = m.GreenLock()
        left, right = Blob(220, 180, 40, 40), Blob(380, 180, 40, 40)
        for now in (0, 100, 200):
            tracker.update([left, right], now, operator.sub)
        original = tracker.box
        merged = Blob(220, 180, 200, 40)
        self.assertIsNone(tracker.update([merged], 300, operator.sub))
        self.assertEqual(tracker.box, original)
        self.assertIsNone(tracker.update([left, right], 400, operator.sub))
        self.assertIsNone(tracker.update([left, right], 500, operator.sub))
        self.assertIs(tracker.update([left, right], 600, operator.sub), left)

    def test_small_thresholds_and_light_blue_mark(self):
        tiny = Blob(100, 80, 4, 4, 13)
        accepted = [tiny, Blob(150, 80, 5, 5, 20), Blob(200, 80, 6, 7, 30)]
        rejected = [
            Blob(320, 242, 5, 4, 14),  # Printed mark from light_blue_distractor_001/01.bmp
            Blob(100, 80, 4, 4, 12), Blob(100, 80, 4, 7),
            Blob(100, 80, 3, 5), Blob(636, 80, 4, 4),
        ]
        frame = Mock()
        frame.find_blobs.return_value = accepted + rejected
        self.assertEqual(m.green_blobs(frame)[1], accepted)
        frame.find_blobs.assert_called_once_with([m.GREEN], x_stride=1, y_stride=1, pixels_threshold=13, area_threshold=16)

    def test_tiny_target_cannot_jump_or_count_as_seated(self):
        tracker = m.GreenLock()
        frame = Mock()
        a, b = Blob(280, 120, 4, 4, 13), Blob(310, 120, 4, 4, 13)
        frame.find_blobs.side_effect = [[a], [a], [b], [b], [b], [a], [b], [b], [b]]
        reports = [m.observe(frame, tracker, "DIRECT", i * 40, operator.sub)
                   for i in range(9)]
        self.assertEqual([r[4] for r in reports],
                         [m.WAIT] * 4 + [m.TARGET] + [m.WAIT] * 3 + [m.TARGET])
        self.assertEqual(reports[-1][1:4], (-8, -118, 13))

    def test_only_green_inside_white_claws_counts(self):
        frame = Mock()
        # With static GUIDE_ROI (136..526), outer distractors outside ROI are ignored.
        greens = [Blob(212, 191, 219, 231), Blob(10, 202, 110, 190), Blob(535, 200, 95, 190)]
        frame.find_blobs.side_effect = lambda colors, **kw: greens
        tracker = m.GreenLock(checking=True)
        for i in range(3):
            flags = m.observe(frame, tracker, "DIRECT", i * 100, operator.sub)[4]
            self.assertFalse(flags & m.MULTI)
        self.assertEqual(flags, m.TARGET | m.SEATED)
        greens[:] = [Blob(155, 210, 160, 170), Blob(325, 210, 160, 170)]
        self.assertEqual(m.observe(frame, tracker, "DIRECT", 300, operator.sub), MULTIPLE)
    def test_new_specks_do_not_obstruct_the_guide(self):
        gx, gy, _, _ = m.GUIDE_ROI
        target = Blob(212, 191, 219, 231, 44666)
        self.assertTrue(m.in_guide(target, [target, Blob(gx + 3, gy + 3, 7, 7),
                                           Blob(gx + 3, gy + 9, 10, 10, 59)]))
        self.assertFalse(m.in_guide(target, [target, Blob(gx + 3, gy + 3, 10, 10, 60)]))

    def test_preview_requires_three_consecutive_tiny_hits(self):
        a, b = Blob(310, 120, 4, 4, 13), Blob(340, 120, 5, 5, 21)
        large = Blob(110, 190, 20, 20)
        frames = [[a], [a], [], [a], [a], [a], [b], [b], [b], [large, b], [a]]
        expected = [None, None, None, None, None, a, None, None, b, large, None]
        clock, system, frame = Mock(), Mock(), Mock()
        clock.ticks_diff = operator.sub
        clock.ticks_ms.side_effect = range(0, (len(frames) + 1) * m.SEND_MS, m.SEND_MS)
        system.exitpoint.side_effect = [None] * len(frames) + [StopIteration, None]
        frame.find_blobs.side_effect = frames
        modules = {f"media.{name}": Mock() for name in ("display", "media", "sensor")}
        modules["media.sensor"].Sensor.return_value.snapshot.return_value = frame
        packets = []
        with patch.dict(sys.modules, modules), patch.object(m, "os", system), \
                patch.object(m, "time", clock), patch.object(m, "gc", Mock()), \
                patch.object(m, "open_uart", return_value=(lambda: None, packets.append)):
            with self.assertRaises(StopIteration):
                m.run()
        self.assertEqual(packets, [m.preview_frame(i, b, 1) for i, b in enumerate(expected)])


class CameraTest(unittest.TestCase):
    def test_commands(self):
        reader = m.CommandReader()
        body = "C,BLUE,2147483647"
        packet = "$%s*%s\n" % (body, m.checksum(body))
        self.assertEqual(reader.feed(b"$C,RED,42*ZZ\nnoise$C,BL"), [])
        self.assertEqual(reader.feed(packet[5:].encode() + packet.encode()),
                         [("BLUE", 2147483647)] * 2)
        self.assertEqual(reader.feed("$C,DIR"), [])
        self.assertEqual(reader.feed("ECT,17*" + m.checksum("C,DIRECT,17")), [("DIRECT", 17)])
        body = "C,CHECK_BLUE,18"
        self.assertEqual(reader.feed("$" + body + "*" + m.checksum(body)), [("CHECK_BLUE", 18)])
        self.assertEqual(reader.feed("$C,DIRECT,0*" + m.checksum("C,DIRECT,0")), [])

    def test_first_delivery_view_evidence(self):
        for team in ("RED", "BLUE"):
            with self.subTest(team=team):
                t = m.GreenLock()
                field = Field(team, (0, 0, 0, 0))
                field.bays = [Blob(225, 180, 190, 190), Blob(431, 180, 190, 190)]
                t.delivery_view = "ZONE"
                with patch.object(m, "ZONE_FRONT_TRIGGER_Y", 371):
                    self.assertEqual(m.observe_delivery(field, t, team)[4], m.ZONE | m.ZONE_CLEAR)
                with patch.object(m, "ZONE_FRONT_TRIGGER_Y", 370):
                    self.assertEqual(m.observe_delivery(field, t, team)[4],
                                     m.ZONE | m.ZONE_CLEAR | m.ZONE_NEAR)
                field.block = Blob(280, 230, 72, 72)
                self.assertEqual(m.observe_delivery(field, t, team)[4], m.ZONE)
                t.delivery_view = "DROP"
                self.assertEqual(m.observe_delivery(field, t, team)[4], m.ZONE | m.DROP_OK)
                field.block = Blob(280, 315, 72, 72)
                self.assertFalse(m.observe_delivery(field, t, team)[4] & m.DROP_OK)
                t.delivery_view = "EMPTY"
                self.assertFalse(m.observe_delivery(field, t, team)[4] & m.MOUTH_EMPTY)
                field.block = Blob(210, 220, 200, 220)
                self.assertFalse(m.observe_delivery(field, t, team)[4] & m.MOUTH_EMPTY)
                field.block = None
                self.assertEqual(m.observe_delivery(field, t, team)[4], m.MOUTH_EMPTY)

    def test_lock_occlusion_and_expiry(self):
        a, b = Blob(295, 150, 40, 40), Blob(390, 185, 84, 84)
        lock = m.GreenLock()
        def see(t, *targets):
            return lock.update(targets, t, operator.sub)
        for t in (0, 50):
            self.assertIsNone(see(t, b, a))
        self.assertIs(see(100, b, a), a)
        self.assertIsNone(see(140, b))
        self.assertIsNone(see(200, b, a))
        self.assertIsNone(see(270, b, a))
        self.assertIs(see(330, b, a), a)
        self.assertIsNone(see(400, a, Blob(309, 164, 40, 40)))
        self.assertIsNone(see(600, b))
        self.assertIsNone(see(1850, a))
        self.assertIsNone(see(1900, a))
        self.assertFalse(lock.expired)
        self.assertIsNone(see(1901, a))
        self.assertTrue(lock.expired)
        self.assertIsNone(see(2000, a))

    def test_pan_pitch_and_reacquire_after_a_miss(self):
        tracker = m.GreenLock()
        small = Blob(300, 150, 20, 20)
        for t in (0, 40, 80):
            tracker.update([small], t, operator.sub)
        moved = Blob(350, 150, 20, 20)
        self.assertIs(tracker.update([moved], 120, operator.sub), moved)
        self.assertIsNone(tracker.update([], 160, operator.sub))
        # A 45 px pitch jump with a 2:1 scale change. One miss restarts the streak.
        pitched = Blob(340, 185, 40, 40)
        for t, blobs in [(220, [pitched]), (260, [pitched]), (300, []),
                         (1480, [pitched]), (1550, [pitched])]:
            self.assertIsNone(tracker.update(blobs, t, operator.sub))
            self.assertEqual((tracker.lost_since, tracker.box), (160, moved.rect()))
        self.assertIs(tracker.update([pitched], 1660, operator.sub), pitched)
        self.assertIsNone(tracker.lost_since)
        self.assertIsNone(tracker.update([Blob(500, 185, 40, 40)], 1700, operator.sub))

    def test_neighbour_cannot_take_over_during_pan(self):
        tracker = m.GreenLock()
        a, b = Blob(310, 150, 16, 16), Blob(337, 150, 16, 16)
        for now in (0, 35, 70):
            tracker.update([a, b], now, operator.sub)
        self.assertTrue(tracker.locked)
        self.assertIs(tracker.update([b, a], 90, operator.sub), a)
        # The nearer of the two previous positions is the competitor's.
        self.assertIsNone(tracker.update([Blob(329, 150, 16, 16)], 105, operator.sub))
        self.assertEqual(tracker.box, a.rect())
        for now in (150, 200, 250):
            self.assertIsNone(tracker.update([b], now, operator.sub))
        for now in (300, 350, 400):
            result = tracker.update([a, b], now, operator.sub)
        self.assertIs(result, a)

    def test_foreground_target_pitching_into_spaced_neighbour_keeps_lock(self):
        # Two spaced blocks: foreground target (80x80) below smaller background block (40x40).
        # As gimbal pitches down, target moves up into the background block's previous y
        # while the background block either rises further or leaves the top of the frame.
        tracker = m.GreenLock()
        fg = Blob(264, 260, 80, 80, 5600)
        bg = Blob(284, 195, 40, 40, 1400)
        for now in (0, 100, 200):
            res = tracker.update([bg, fg], now, operator.sub)
        self.assertIs(res, fg)
        # Pitch down: both shift up 45 px; fg lands closer to old bg (215 vs 255) while bg is still visible.
        fg_up = Blob(262, 212, 84, 84, 6200)
        bg_up = Blob(284, 150, 40, 40, 1400)
        self.assertIs(tracker.update([bg_up, fg_up], 300, operator.sub), fg_up)
        # Next pitch down: bg leaves top of frame, fg grows closer to old bg_up position.
        fg_sole = Blob(260, 168, 88, 88, 7160)
        self.assertIs(tracker.update([fg_sole], 400, operator.sub), fg_sole)
        self.assertIsNone(tracker.lost_since)

    def test_first_dip_recovers_one_missing_image_at_each_position(self):
        for ms in (40, 60, 100, 120, 150):
            for miss in range(880 // ms + 1):
                with self.subTest(period=ms, miss=miss):
                    tracker = m.GreenLock()
                    for i in range(-3, max(miss + 4, 1040 // ms + 2)):
                        now = i * ms
                        cy = 380 - min(880, max(now, 0)) * 220 // 880
                        target = Blob(295, cy - 25, 50, 50)
                        other = Blob(350, cy - 32, 64, 64)
                        if now >= 1040 and not tracker.guide_view:
                            tracker.set_gaze(False)
                        previous = tracker.box
                        blobs = [other] if i == miss else [other, target]
                        result = tracker.update(blobs, now, operator.sub)
                        if miss <= i < miss + 3:
                            self.assertIsNone(result)
                            self.assertEqual(tracker.box, previous)
                            self.assertEqual(tracker.lost_since, miss * ms)
                        elif i >= -1:
                            self.assertIs(result, target)
                            self.assertIsNone(tracker.lost_since)
                    self.assertEqual(m.center(tracker.box), (320, 160))
                    self.assertFalse(tracker.expired)

    def test_pitch_recovery_cannot_jump_sideways_or_reassign_the_guide(self):
        for guide, dx, rise, prior in ((False, 17, 100, 50), (False, 0, 151, 100),
                                       (True, 0, 100, 50), (False, 0, 100, 0)):
            with self.subTest(guide=guide, dx=dx, rise=rise):
                tracker = m.GreenLock()
                original = Blob(295, 355, 50, 50)
                for now in (0, 100, 200):
                    tracker.update([original], now, operator.sub)
                if guide:
                    tracker.set_gaze(False)
                self.assertIsNone(tracker.update([], 300, operator.sub))
                for i in (1, 2):
                    interim = Blob(295, 355 - prior * i // 2, 50, 50)
                    self.assertIsNone(tracker.update([interim], 300 + 100 * i, operator.sub))
                    self.assertEqual(tracker.hits, i)
                other = Blob(295 + dx, 355 - rise, 50, 50)
                self.assertIsNone(tracker.update([other], 600, operator.sub))
                self.assertEqual((tracker.box, tracker.lost_since, tracker.hits),
                                 (original.rect(), 300, 0))

    def test_seat_and_merged_rows(self):
        a = Blob(212, 191, 219, 231, 44666)
        self.assertTrue(m.in_guide(a, [a]))
        self.assertTrue(m.in_guide(Blob(268, 210, 200, 200), []))
        self.assertFalse(m.in_guide(Blob(295, 210, 200, 200), []))
        self.assertFalse(m.in_guide(a, [a, Blob(356, 295, 42, 42)]))
        self.assertFalse(m.in_guide(Blob(280, 176, 80, 80), []))
        for rejected in (Blob(20, 50, 160, 80), Blob(0, 17, 60, 60),
                         Blob(10, 50, 60, 60, 1500), Blob(80, 70, 5, 5, 19)):
            self.assertFalse(m.is_candidate(rejected))

    def test_escort_snug_against_push_plate_stays_seated(self):
        # 2026-12-14 trial-123629: under 1800 us escort, block pressed against the
        # push plate reaches dy=70..81 and px=45541..48099 without clipping y+h=480.
        tracker, frame = m.GreenLock(), Mock()
        tracker.set_gaze(False)
        snug = [
            Blob(205, 160, 250, 315, 46225),  # bottom=475 (>464), max=315 (>300)
            Blob(215, 169, 230, 310, 46654),  # bottom=479, aspect=1.35
            Blob(215, 170, 230, 310, 46654),  # bottom=480 snug against push plate
            Blob(220, 155, 220, 308, 46129),  # 1800 us side occlusion aspect=1.40
            Blob(195, 134, 270, 335, 48099),  # close snug large box max=335
        ]
        for idx, blob in enumerate(snug):
            self.assertTrue(m.is_candidate(blob, allow_bottom=True), blob.rect())
            self.assertTrue(m.in_guide(blob, [blob]), blob.rect())
            frame.find_blobs.return_value = [blob]
            report = m.observe(frame, tracker, "DIRECT", idx * 100, operator.sub)
            if idx >= 2:
                self.assertEqual(report[4], m.TARGET | m.SEATED, blob.rect())
        # Keep rejecting merged double, over-elongated and far off-centre boxes.
        for bad in (
            Blob(140, 120, 341, 260, 52000),  # max=341 > 340
            Blob(32, 155, 530, 245, 80000),   # merged pair
            Blob(220, 150, 220, 320, 44000),  # aspect=1.455 > 1.45
            Blob(270, 160, 250, 315, 46225),  # dx=+75 > 72
        ):
            self.assertFalse(m.in_guide(bad, [bad]), bad.rect())

    def test_delivery_geometry(self):
        for team in ("RED", "BLUE"):
            with self.subTest(team=team):
                tracker = m.GreenLock()
                def zone(field):
                    return m.observe_zone(field, team, field.block.rect(), tracker)
                self.assertIsNone(zone(Field(team, clipped=True)))
                self.assertEqual(zone(Field(team)), (-130, True))
                self.assertEqual(zone(Field(team, clipped=True)), (-91, True))
                self.assertIsNone(zone(Field("BLUE" if team == "RED" else "RED")))
                for attr in ("divider", "rail"):
                    field = Field(team)
                    setattr(field, attr, False)
                    self.assertIsNone(zone(field))
                for box in [(375, 260, 40, 40), (60, 260, 40, 40),
                            (73, 260, 40, 40), (100, 362, 40, 40),
                            (110, 260, 10, 10), (108, 240, 85, 85)]:
                    result = zone(Field(team, box))
                    self.assertFalse(result and result[1], box)

    def test_observation(self):
        tracker = m.GreenLock()
        field = Field("BLUE")
        field.bays = []
        for t in (0, 50):
            self.assertEqual(m.observe(field, tracker, "BLUE", t, operator.sub)[4], m.WAIT)
        m.observe(field, tracker, "BLUE", 100, operator.sub)
        result = m.observe(Field("BLUE"), tracker, "BLUE", 150, operator.sub)
        self.assertEqual(result, (1, -200, 40, 1600, m.TARGET | m.ZONE | m.INSIDE, -130))

    def test_no_acquisition_inside_either_bay_and_opponent_even_without_block(self):
        for team, opponent in (("BLUE", "RED"), ("RED", "BLUE")):
            for paint in (team, opponent):
                field = Field(paint)
                tracker = m.GreenLock()
                for t in range(0, 600, 100):
                    obs = m.observe(field, tracker, team, t, operator.sub)
                    self.assertEqual(obs[4], m.ZONE if paint == team else m.OPPONENT)
                    self.assertEqual(obs[0], 0)
            field = Field(opponent, None)
            for bottom, area, expected in [(340, 5000, 0), (341, 4499, 0), (341, 4500, 32)]:
                field.bays = [Blob(100, bottom - 50, 100, 50, area)]
                result = m.observe(field, m.GreenLock(), team, 0, operator.sub)
                self.assertEqual(result[4], expected)
            self.assertEqual(m.observe(field, m.GreenLock(), "DIRECT", 0, operator.sub), EMPTY)

    def test_raised_camera_keeps_zone_and_preserves_near_identity(self):
        tracker = m.GreenLock()
        near = Field("RED", (220, 207, 200, 200))
        near.bays = []
        for t in (0, 50, 100):
            result = m.observe(near, tracker, "RED", t, operator.sub)
        self.assertEqual(result[4], m.TARGET)
        tracker.set_gaze(False)
        self.assertTrue(m.observe(near, tracker, "RED", 150, operator.sub)[4] & m.SEATED)
        tracker.set_gaze(True)
        for t in (200, 1200, 5100):
            result = m.observe(Field("RED", None), tracker, "RED", t, operator.sub)
            self.assertEqual(result, (1, 0, 0, 0, m.WAIT | m.ZONE, -130))
        tracker.set_gaze(False)
        for t in (5200, 5300):
            self.assertEqual(m.observe(near, tracker, "RED", t, operator.sub), LOST)
        self.assertTrue(m.observe(near, tracker, "RED", 5400, operator.sub)[4] & m.SEATED)
        self.assertFalse(tracker.expired)

    def test_camera_loop_preview_direct_stop_and_session_change(self):
        # Exercise the production send timer, command handling and lock reset.
        def command(name, token):
            body = f"C,{name},{token}"
            return f"${body}*{m.checksum(body)}\n"

        clock = Mock()
        clock.ticks_diff = operator.sub
        clock.ticks_ms.side_effect = [0, 25, 100, 200, 300, 400, 500, 600, 700, 800]
        system = Mock()
        system.exitpoint.side_effect = [None] * 9 + [StopIteration, None]
        read = Mock(side_effect=[None, None, command("ACK", 0), command("DIRECT", 7),
                                 command("DIRECT", 7), command("STOP", 6), command("GUIDE", 7),
                                 command("DIRECT", 8), command("STOP", 8)])
        packets = []
        frame = Mock()
        block = Blob(220, 220, 200, 200)
        greens = iter([[], [], [block, Blob(15, 15, 10, 10)]] + [[block]] * 6)
        frame.find_blobs.side_effect = lambda colors, **kw: next(greens) if colors == [m.GREEN] else []
        modules = {f"media.{name}": Mock() for name in ("display", "media", "sensor")}
        modules["media.sensor"].Sensor.return_value.snapshot.return_value = frame
        with patch.dict(sys.modules, modules), patch.object(m, "os", system), \
                patch.object(m, "time", clock), patch.object(m, "gc", Mock()), \
                patch.object(m, "open_uart", return_value=(read, packets.append)), \
                patch.object(m, "observe_zone", side_effect=AssertionError("DIRECT scanned zones")):
            with self.assertRaises(StopIteration):
                m.run()
        self.assertEqual(packets, [
            "$V,0,0,0,0,0,0*" + m.checksum("V,0,0,0,0,0,0") + "\n",
            "$V,1,2,0,80,40000,1*" + m.checksum("V,1,2,0,80,40000,1") + "\n",
            m.mission_frame(7, 0, PENDING), m.mission_frame(7, 1, PENDING),
            m.mission_frame(7, 2, (1, 0, 80, 40000, 1, 0)),
            m.mission_frame(7, 3, (1, 0, 80, 40000, 3, 0)),
            m.mission_frame(8, 0, PENDING), m.preview_frame(0, block, 1),
        ])
        colors = [c.kwargs["color"] for c in frame.draw_rectangle.call_args_list
                  if c.args[0] == list(m.GUIDE_ROI)]
        yellow, green = (255, 255, 0), (0, 255, 0)
        self.assertEqual(colors, [yellow, yellow, green, yellow, green])
        labels = [c.args[3] for c in frame.draw_string_advanced.call_args_list]
        self.assertIn("PREVIEW SEARCH dx=0 dy=0 px=0", labels[0])
        self.assertIn("PREVIEW GREEN dx=0 dy=80 px=40000", labels[2])
        self.assertIn("DIRECT IN GUIDE dx=0 dy=80 px=40000", labels[6])

    def test_camera_loop_gaze_commands_are_session_scoped(self):
        def wire(name, token=7):
            body = f"C,{name},{token}"
            return f"${body}*{m.checksum(body)}\n"

        clock = Mock()
        clock.ticks_diff = operator.sub
        clock.ticks_ms.side_effect = [0, 100, 200, 300, 400, 2500, 2600, 2700, 2800, 2900, 3000]
        system = Mock()
        system.exitpoint.side_effect = [None] * 10 + [StopIteration, None]
        read = Mock(side_effect=[wire("RED"), None, wire("LOOK", 6), wire("LOOK"),
                                 wire("GUIDE", 6), wire("GUIDE"), None, None,
                                 wire("TRACK", 6), wire("TRACK")])
        packets = []
        field = Field("RED", (245, 245, 150, 150))
        field.bays = []
        frame = Mock(wraps=field)
        modules = {f"media.{name}": Mock() for name in ("display", "media", "sensor")}
        modules["media.sensor"].Sensor.return_value.snapshot.return_value = frame
        frame.draw_rectangle = frame.draw_cross = frame.draw_string_advanced = Mock()
        with patch.dict(sys.modules, modules), patch.object(m, "os", system), \
                patch.object(m, "time", clock), patch.object(m, "gc", Mock()), \
                patch.object(m, "open_uart", return_value=(read, packets.append)):
            with self.assertRaises(StopIteration):
                m.run()
        seat = (1, 0, 80, 22500, 3, 0)
        raised = (1, 0, 80, 22500, 1, 0)
        observations = [PENDING, PENDING, raised, raised, raised, LOST, LOST, seat, seat, raised]
        self.assertEqual(packets, [m.mission_frame(7, seq, obs)
                                   for seq, obs in enumerate(observations)])


EMPTY = (0, 0, 0, 0, 0, 0)
PENDING = (0, 0, 0, 0, m.WAIT, 0)
LOST = (1, 0, 0, 0, m.WAIT, 0)
MULTIPLE = (1, 0, 0, 0, m.WAIT | m.MULTI, 0)
PAIR = (1, 0, 85, 6600, m.TARGET | m.MULTI, 0)
FAR = (1, 120, 0, 800, m.TARGET, 0)
LARGE = (1, 0, 85, 6600, m.TARGET, 0)
SEAT = (1, 0, 85, 6600, m.TARGET | m.SEATED, 0)
BAY = (1, 0, 85, 6600, m.TARGET | m.SEATED | m.ZONE, 0)
IN = (1, 0, 85, 6600, m.TARGET | m.SEATED | m.ZONE | m.INSIDE, 0)
LEFT = (1, 0, 65, 5100, m.TARGET | m.ZONE | m.INSIDE, 0)
RELEASED = (1, 0, 65, 5100, m.TARGET, 0)
BAY_VISIBLE = (0, 0, 0, 0, m.ZONE, 0)
BAY_CLEAR = (0, 0, 0, 0, m.ZONE | m.ZONE_CLEAR, 0)
BAY_NEAR = (0, 0, 0, 0, m.ZONE | m.ZONE_CLEAR | m.ZONE_NEAR, 0)
BAY_EMPTY = (0, 0, 0, 0, m.MOUTH_EMPTY, 0)
BAY_DROPPED = (0, 0, 0, 0, m.ZONE | m.DROP_OK, 0)
ZONE_ONLY = (1, 0, 0, 0, m.ZONE | m.WAIT, 0)
OPPONENT = (0, 0, 0, 0, m.OPPONENT, 0)
FAR_US, CENTER_US, MID_US, LOW_SCAN_US, GUIDE_US, DOWN_LIMIT_US = 1600, 1700, 1900, 2200, 2300, 2400
CLAW_OPEN_US, CLUSTER_CLAW_US, CLAW_ESCORT_US = 1240, 1660, 1800
MOUTH_US = 2180
GUIDE_SETTLE_MS = 160


def trip_harness(work, defines=()):
    return build_harness(work, "test_green_trip.c",
                         ["mission_core.c", "mission_search.c", "mission_capture.c",
                          "mission_delivery.c", "mission_internal.h",
                          "mission_actions.c", "mission_actions.h",
                          "mission_ctrl.h", "chassis_ctrl.h",
                          "drv_imu.h", "drv_servo.c", "drv_servo.h", "drv_vbat.h",
                          "cli_telemetry.c", "cli_telemetry.h", "drv_wifi.h"],
                         defines=defines)


class NativeFirmwareTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        tmp = tempfile.TemporaryDirectory()
        cls.addClassCleanup(tmp.cleanup)
        cls.program = trip_harness(Path(tmp.name))

    def test_navigation_and_blocked_turn(self):
        subprocess.run([str(self.program), "--check-navigation"], check=True, timeout=10)

    def test_default_deep_confirmation_and_veto(self):
        t = TripTest()
        t.program = self.program
        t.setUp()
        self.addCleanup(t.doCleanups)
        t.start()
        t.enter_guide()
        t.until(SEAT, "SEAT", limit=3)
        self.assertEqual((t.gaze, t.pitch), ("DEEP", 2400))
        t.until((1,12,-50,32000,m.TARGET | m.SEATED | m.DEEP,0), "PROBE")
        self.assertEqual(t.send((1,0,0,0,m.WAIT | m.MULTI,0)), "RETRY")
        self.assertEqual((t.v,t.w,t.claw), (0,0,CLAW_OPEN_US))


class TripTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        tmp = tempfile.TemporaryDirectory()
        cls.addClassCleanup(tmp.cleanup)
        cls.program = trip_harness(Path(tmp.name),
                                    defines=("INSPECTION_US=2300",  # archived GUIDE recordings
                                             "ZONE_FIRST_APPROACH_MM=300",
                                             "ZONE_FIRST_PUSH_MM=85",
                                             "ZONE_FIRST_BACKOFF_MM=150",
                                             "ZONE_FIRST_RPM=22"))

    def setUp(self):
        self.proc = subprocess.Popen([str(self.program)], text=True,
                                     stdin=subprocess.PIPE, stdout=subprocess.PIPE)
        self.seq = 0
        self.session = 0
        self.trip_team = "DIRECT"
        self.camera_view = None
        self.bay_command = None
        self.addCleanup(self.close)

    @property
    def push_claw(self):
        return CLAW_ESCORT_US

    @property
    def cluster_claw(self):
        return CLUSTER_CLAW_US if self.trip_team == "DIRECT" else CLAW_OPEN_US

    @property
    def check_command(self):
        return "CHECK" if self.trip_team == "DIRECT" else "CHECK_" + self.trip_team

    def close(self):
        self.proc.stdin.close()
        self.assertEqual(self.proc.wait(timeout=5), 0)
        self.proc.stdout.close()

    def send(self, obs=None, cmd="-", ms=100, delta=0, yaw=2147483647, wire="-", view="AUTO"):
        if obs is not None:
            if view == "AUTO":
                view = self.camera_view if not obs[0] else None
            wire = m.mission_frame(self.session, self.seq, obs, view).strip()
            self.seq = (self.seq + 1) % 10000
        print(ms, delta, yaw, cmd, wire.strip(), file=self.proc.stdin, flush=True)
        line, recheck, reason = self.proc.stdout.readline().rstrip("\n").split("|", 2)
        self.hold_recheck = bool(int(recheck))
        self.hold_reason = reason
        state = line.split()
        self.assertGreaterEqual(len(state), 19)
        self.mode, self.step = state[:2]
        self.v, self.w, self.claw, self.pitch = map(int, state[2:6])
        (self.yaw, self.zeros, self.heading, self.beep,
         self.delivered, self.retry_limit) = map(int, state[6:12])
        (self.beeps, self.leds, self.selected, self.fault, self.elapsed,
         self.actual_pitch, self.actual_claw) = map(int, state[12:19])
        self.reply = state[19] if len(state) > 19 else ""
        commands = m.CommandReader().feed(self.reply)
        self.gaze = None
        self.bay_command = None
        if commands:
            command, token = commands[0]
            if command in m.DELIVERY_VIEW_BITS:
                self.assertEqual(token, self.session)
                self.camera_view = self.bay_command = command
                return self.step
            if command in ("LOOK", "GUIDE", "DEEP", "LEFT", "RIGHT", "EDGE", "MIX", "MID", "TRACK", "FAN", "PAD", "RIM", "TIP", "KEEP", "CUT"):
                self.assertEqual(token, self.session)
                self.gaze = command
                return self.step
            self.team = command
            self.camera_view = None
            if token != self.session:
                self.seq = 0
            self.session = token
        return self.step

    def start_dense_cut(self):
        self.send(cmd="r4", ms=20)
        self.trip_team = "RED"
        self.send((0,0,0,0,m.HAZARD,0), ms=20)
        self.assertEqual(self.gaze, "MIX")
        obs = (0,8,120,2450,m.CLUSTER|m.SCATTER,0)
        for _ in range(5):
            self.send(obs, ms=100)
            self.assertEqual(self.actual_claw, CLAW_OPEN_US)
        self.assertEqual(self.step, "BREAK_CLUSTER")
        self.assertGreater(self.v, 0)

    def test_dense_cut_forward_veto_and_withdrawal(self):
        self.start_dense_cut()
        hazard = (0,0,0,0,m.HAZARD,0)
        self.send(hazard)
        self.stop_check()
        self.send(hazard)
        self.assertLess(self.v, 0)
        self.send(hazard, delta=-304)
        self.stop_check()
        for _ in range(3):
            self.send(hazard)
        self.assertEqual(self.step, "SEARCH")
        self.assertEqual(self.claw, CLAW_OPEN_US)

    def test_dense_sweep_and_home_reacquisition(self):
        self.start_dense_cut()
        cut = (0,8,120,2450,m.CLUSTER | m.SCATTER,0)
        for _ in range(16):
            self.send(cut, delta=30)
        self.assertEqual((self.v,self.w,self.actual_claw), (10,52,CLAW_OPEN_US))
        self.send(cut,yaw=460,ms=20)
        self.stop_check()
        self.send(cut)
        self.assertLess(self.v, 0)
        for _ in range(9):
            self.send(cut,delta=-30)
        self.stop_check()
        for _ in range(3):
            self.send(cut)
        self.assertEqual((self.step,self.pitch), ("SEARCH",CENTER_US))
        for _ in range(21):
            self.send((0,0,0,0,0,0))
        self.assertEqual(self.pitch, 2200)

    def test_dense_cut_does_not_coast_on_lost_camera(self):
        self.start_dense_cut()
        self.send(ms=160)
        self.assertEqual(self.step, "HOLD")
        self.stop_check()

    def empty_start(self):
        self.assertEqual((self.step, self.team, self.pitch, self.claw),
                         ("SEARCH", "DIRECT", CENTER_US, CLAW_OPEN_US))
        for _ in range(85):
            self.stop_check()
            if (self.actual_pitch, self.actual_claw) == (CENTER_US, CLAW_OPEN_US):
                return
            self.assertEqual(self.send(ms=20), "SEARCH")
        self.fail("Search servos did not settle")

    def check_search_opening(self):
        self.assertEqual((self.step, self.actual_claw, self.claw),
                         ("SEARCH", CLAW_OPEN_US, CLAW_OPEN_US))
        self.stop_check()

    def recover_to_search(self, pitch=None):
        # Recovery can end between two camera reports. Inspect every control tick.
        self.assertIn(self.step, ("UNSTICK", "RELOCATE"))
        for tick in range(180):
            if pitch is not None:
                self.assertEqual(self.pitch, pitch)
            self.assertEqual(self.claw, CLAW_OPEN_US)
            self.send(EMPTY if tick % 5 == 0 else None, ms=20)
            if self.step == "SEARCH":
                break
        self.assertEqual((self.step, self.claw, self.actual_claw),
                         ("SEARCH", CLAW_OPEN_US, CLAW_OPEN_US))
        self.stop_check()

    def start(self, cmd="b4", team="BLUE"):
        self.trip_team = team
        self.send(cmd=cmd, yaw=730)
        if team == "DIRECT":
            self.empty_start()
        else:
            for _ in range(85):
                if (self.actual_pitch, self.actual_claw) == (CENTER_US, CLAW_OPEN_US):
                    break
                self.stop_check()
                self.assertEqual(self.send(ms=20), "SEARCH")
            self.assertEqual((self.actual_pitch, self.actual_claw), (CENTER_US, CLAW_OPEN_US))
        self.stop_check()
        self.assertEqual((self.mode, self.team, self.step), ("MISSION", team, "SEARCH"))
        self.assertEqual((self.yaw, self.pitch, self.claw), (0, CENTER_US, CLAW_OPEN_US))
        self.assertGreater(self.session, 0)

    def stop_check(self):
        self.assertEqual((self.v, self.w), (0, 0))

    def wait_for_guide(self, obs=ZONE_ONLY):
        if self.step == "APPROACH":
            # Observe the exact GUIDE tick, before the next image can count.
            for tick in range(1, 131):
                self.send(obs if tick % 5 == 0 else None, ms=20)
                self.stop_check()
                if self.gaze == "GUIDE":
                    break
                self.assertEqual(self.step, "APPROACH")
            self.assertEqual(self.gaze, "GUIDE")
            self.assertEqual(self.actual_pitch, self.pitch)
            return
        self.assertEqual(self.pitch, GUIDE_US)
        remaining = ((abs(self.actual_pitch - GUIDE_US) + 15) // 16) * 20 + GUIDE_SETTLE_MS
        while remaining > 20:
            ms = min(100, remaining - 20)
            self.send(obs, ms=ms)
            self.assertIsNone(self.gaze)
            self.stop_check()
            remaining -= ms
        self.assertEqual(self.actual_pitch, GUIDE_US)
        self.send(obs, ms=20)
        self.assertEqual(self.gaze, "GUIDE")
        self.stop_check()

    def until(self, obs, phase, limit=20):
        for _ in range(limit):
            if self.send(obs) == phase:
                return
        self.fail(f"Expected {phase}, got {self.step}")

    def follow_to_mouth(self, target_us=MOUTH_US):
        # At restart the camera may still be returning to the search pitch.
        self.until(FAR, "APPROACH", limit=10)
        # The moving cube remains just below centre. Each fresh frame adds 10 us.
        for goal in range(self.pitch + 10, target_us + 1, 10):
            pixels = 6500
            self.assertEqual(self.send((1, 0, 40, pixels, m.TARGET, 0)), "APPROACH")
            self.assertEqual((self.actual_pitch, self.pitch, self.claw), (goal - 10, goal, CLAW_OPEN_US))
            expected = 60 if self.actual_pitch < 1880 else 42 if self.actual_pitch < 2120 else 22
            self.assertEqual((self.v, self.w), (expected, 0))
            self.assertIsNone(self.gaze)
        self.assertEqual(self.pitch, target_us)

    def enter_guide(self, obs=LARGE):
        if self.pitch < MOUTH_US:
            self.follow_to_mouth()
            start_pitch = MOUTH_US
        else:
            self.until(FAR, "APPROACH", limit=10)
            start_pitch = self.actual_pitch
        self.send((1, 0, 0, 6500, m.TARGET, 0))
        self.assertEqual((self.actual_pitch, self.pitch, self.claw), (start_pitch, start_pitch, CLAW_OPEN_US))
        self.stop_check()
        self.assertIsNone(self.gaze)
        self.wait_for_guide(obs)

    def probe(self, start=True, seat=SEAT):
        if start:
            self.start()
        self.enter_guide()
        self.until(seat, "SEAT", limit=3)
        self.assertEqual(self.claw, self.push_claw)
        self.until(seat, "PROBE")
        self.send(seat)
        self.assertGreater(self.v, 0)

    def escort(self, start=True):
        self.probe(start)
        self.send(SEAT, delta=24)
        self.until(SEAT, "FIND_ZONE")
        self.assertEqual((self.pitch, self.gaze), (FAR_US, "LOOK"))
        for _ in range(11):
            self.send(LOST)
        self.assertGreater(self.w, 0)
        self.send((1, 0, 0, 0, m.ZONE | m.WAIT, 56))
        self.assertLess(self.w, 0)
        for _ in range(3):
            self.send(ZONE_ONLY)
            self.stop_check()
        self.wait_for_guide()
        self.assertEqual(self.send(SEAT), "FIND_ZONE")
        self.assertEqual(self.send(SEAT), "FIND_ZONE")
        self.assertEqual(self.send(SEAT), "ESCORT")
        self.assertEqual(self.pitch, MID_US)
        for _ in range(12):
            self.send(BAY_CLEAR)
            if self.v == 22:
                return
        self.fail("Middle bay view did not authorize bounded approach")

    def wait_guard_up(self):
        self.assertEqual(self.claw, CLAW_OPEN_US)
        for _ in range(6):
            self.assertEqual(self.send(BAY_VISIBLE), "ESCORT")
            self.stop_check()
            self.assertGreater(self.actual_claw, CLAW_OPEN_US)

    def release(self, start=True):
        self.escort(start)
        for _ in range(3):
            self.assertEqual(self.send(BAY_NEAR), "ESCORT")
            self.stop_check()
        self.wait_guard_up()
        self.assertEqual(self.send(BAY_VISIBLE), "ESCORT")
        self.assertEqual(self.v, 22)
        self.assertEqual(self.send(BAY_VISIBLE, delta=84), "ESCORT")
        self.assertEqual(self.send(BAY_VISIBLE, delta=1), "RELEASE")
        self.assertEqual(self.claw, CLAW_OPEN_US)
        for _ in range(10):
            self.send(BAY_VISIBLE)
        self.assertLess(self.v, 0)
        self.assertEqual((self.claw, self.actual_claw), (CLAW_OPEN_US, CLAW_OPEN_US))
        self.assertEqual(self.send(BAY_VISIBLE, delta=-150), "VERIFY")
        self.stop_check()

    def backoff(self, pitch=MID_US):
        old, team, zeros = self.session, self.team, self.zeros
        self.assertEqual((self.step, self.claw), ("RETRY", CLAW_OPEN_US))
        for _ in range(4):
            self.send(LOST)
            self.stop_check()
        for _ in range(3):
            self.send(LOST)
        self.assertEqual((self.v, self.w), (-22, 0))
        self.assertEqual((self.claw, self.actual_claw), (CLAW_OPEN_US, CLAW_OPEN_US))
        self.assertEqual(self.send(LOST, delta=-109), "RETRY")
        self.assertEqual(self.send(LOST, delta=-1), "SEARCH")
        self.assertEqual((self.claw, self.actual_claw), (CLAW_OPEN_US, CLAW_OPEN_US))
        self.stop_check()
        self.assertNotEqual(self.session, old)
        self.assertEqual((self.team, self.zeros, self.pitch), (team, zeros, pitch))
        self.send(wire=m.mission_frame(old, 0, SEAT))
        self.assertEqual(self.step, "SEARCH")
        self.stop_check()
        self.send(PENDING)
        self.stop_check()

    def drop(self, next_step="RETRY"):
        phase = self.step
        for obs in (LARGE, LOST, EMPTY):
            self.assertEqual(self.send(obs), phase)
            self.stop_check()
        self.assertEqual(self.send(LOST), next_step)
        self.stop_check()

    def align(self):
        self.probe(start=False)
        self.assertEqual(self.send(SEAT, delta=23), "PROBE")
        self.assertEqual(self.v, 22)
        self.assertEqual(self.send(SEAT, delta=1), "PROBE")
        self.stop_check()
        self.assertEqual(self.send(SEAT), "PROBE")
        self.assertEqual(self.send(SEAT), "ALIGN_DELIVERY")
        self.assertTrue(MOUTH_US <= self.pitch <= GUIDE_US)

    def direct_push(self):
        self.align()
        self.assertEqual(self.send(SEAT, yaw=0), "ESCORT")
        self.assertEqual((self.v, self.w, self.heading), (42, 0, 0))

    def direct_release(self, distance):
        self.assertEqual(self.send(SEAT, delta=distance - 1), "ESCORT")
        self.assertEqual((self.v, self.claw), (42, CLAW_ESCORT_US))
        self.assertEqual(self.send(SEAT, delta=1), "RELEASE")
        self.stop_check()
        self.assertEqual(self.claw, CLAW_OPEN_US)
        for _ in range(6):
            self.send(SEAT)
            self.stop_check()
        self.send(SEAT)
        self.assertEqual((self.v, self.w), (-22, 0))
        self.assertEqual((self.claw, self.actual_claw), (CLAW_OPEN_US, CLAW_OPEN_US))
        self.assertEqual(self.send(RELEASED, delta=-79), "RELEASE")
        self.assertEqual(self.send(RELEASED, delta=-1), "VERIFY")
        self.stop_check()

    def direct_done(self):
        count = self.delivered
        for _ in range(4):
            self.assertEqual(self.send(RELEASED), "VERIFY")
        self.assertEqual(self.send(RELEASED), "TURN_AWAY")
        self.assertEqual((self.beep, self.delivered), (200, count + 1))
        self.assertEqual((self.claw, self.actual_claw), (CLAW_OPEN_US, CLAW_OPEN_US))
        self.stop_check()

    def test_offline_start_stop_and_mode_selection(self):
        for start, stop in (("4", "0"), ("KEY1", "KEY1"), ("n4", "KEY2"), ("N4", "0")):
            with self.subTest(start=start):
                if start in ("n4", "N4"):
                    self.send(cmd="r")
                    self.send(cmd=start[0])
                    self.assertEqual((self.mode, self.selected), ("IDLE", 0))
                self.start(start, "DIRECT")
                token = self.session
                self.send(EMPTY)
                self.assertEqual((self.v, self.w), (0, 38))
                self.send(cmd=stop)
                self.assertEqual((self.mode, self.team, self.session), ("IDLE", "STOP", token))
                self.assertEqual((self.claw, self.pitch), (CLAW_OPEN_US, CENTER_US))
                self.stop_check()
        for cmd, mode in (("1", "VISION"), ("2", "HEADING"), ("3", "TURN90")):
            self.send(cmd=cmd)
            self.assertEqual(self.mode, mode)
            self.send(cmd="KEY1")
            self.assertEqual(self.mode, "IDLE")
            self.stop_check()

    def test_idle_preview_to_legacy_tracking(self):
        self.send(wire=m.preview_frame(0, None, 0))
        self.assertEqual((self.mode, self.reply), ("IDLE", "$C,ACK,0*3A"))
        self.send(cmd="1", wire=m.preview_frame(1, Blob(355, 220, 30, 30), 1))
        self.assertEqual((self.mode, self.v), ("VISION", 60))
        self.assertLess(self.w, 0)
        self.send(wire=m.preview_frame(2, None, 0))
        self.stop_check()

    def test_manual_tracking_respects_down_limit_and_auto_starts_centered(self):
        self.send(cmd="1")
        for i in range(20):
            self.send(wire=m.preview_frame(i, Blob(305, 425, 30, 30), 1))
            self.assertLessEqual(self.pitch, DOWN_LIMIT_US)
        self.assertEqual((self.actual_pitch, self.pitch), (DOWN_LIMIT_US, DOWN_LIMIT_US))
        self.send(cmd="0")
        self.start("KEY1", "DIRECT")
        self.send(EMPTY)
        for _ in range(10):
            if self.actual_pitch == CENTER_US:
                break
            self.stop_check()
            self.send(EMPTY)
        self.assertEqual((self.actual_pitch, self.pitch, self.w), (CENTER_US, CENTER_US, 38))

    def test_key2_team_beeps_slow_led_and_key1_preserves_selection(self):
        self.send(ms=500)
        self.assertEqual((self.selected, self.leds), (0, 4))
        for team, mask, beeps in ((1, 1, 1), (2, 2, 2), (0, 4, 1)):
            before = self.beeps
            self.send(cmd="KEY2", ms=100)
            self.assertEqual((self.mode, self.selected, self.leds), ("IDLE", team, mask))
            self.assertEqual((self.beep, self.beeps), (70, before + 1))
            self.send(ms=400)
            self.assertEqual((self.beeps, self.leds), (before + beeps, 0))
            self.send(ms=500)
            self.assertEqual(self.leds, mask)
        for team in ("RED", "BLUE"):
            self.send(cmd="KEY2")
            self.send(ms=30000)
            self.assertEqual(self.mode, "IDLE")
            self.stop_check()
            self.start("KEY1", team)
            self.assertIn(self.elapsed, range(1800, 3500) if team == "DIRECT" else (100,))
            self.send(cmd="KEY2")
            self.assertEqual((self.mode, self.team), ("IDLE", "STOP"))

    def test_all_teams_search_after_opening_without_forward_launch(self):
        for cmd, team in (("KEY1", "DIRECT"), ("r4", "RED"), ("b4", "BLUE")):
            with self.subTest(team=team):
                self.start(cmd, team)
                self.assertEqual(self.elapsed, 100)
                token = self.session
                for _ in range(32):
                    self.send(EMPTY)
                    self.assertEqual((self.step, self.v, self.w, self.session),
                                     ("SEARCH", 0, 38, token))
                self.send(cmd="0")

    def test_search_waits_for_session_and_stops_on_link_loss(self):
        self.send(cmd="r4")
        for _ in range(12):
            self.send(ms=400)
            self.assertEqual(self.step, "SEARCH")
            self.stop_check()
        self.send(EMPTY)
        token = self.session
        self.assertEqual((self.v, self.w), (0, 38))
        self.send(ms=300)
        self.assertEqual((self.v, self.w), (0, 38))
        self.send(ms=20)
        self.stop_check()
        self.send(ms=400)
        self.assertNotEqual(self.session, token)
        self.send(wire=m.mission_frame(token, 12, EMPTY))
        self.stop_check()
        self.send(EMPTY)
        self.assertEqual((self.v, self.w), (0, 38))

    def test_boot_idle_claw_and_legacy_track_postures(self):
        self.send(ms=20)
        self.assertEqual((self.mode, self.claw, self.actual_claw, self.actual_pitch),
                         ("IDLE", CLAW_OPEN_US, CLAW_OPEN_US, CENTER_US))
        self.send(cmd="1", ms=400)
        self.assertEqual((self.mode, self.claw, self.actual_claw),
                         ("VISION", CLAW_OPEN_US, CLAW_OPEN_US))
        self.send(cmd="0", ms=20)
        self.assertEqual((self.mode, self.claw, self.pitch), ("IDLE", CLAW_OPEN_US, CENTER_US))
        self.send(ms=320)
        self.assertEqual(self.actual_claw, CLAW_OPEN_US)

    def test_first_target_frame_goes_to_approach_with_claw_open(self):
        for cmd in ("KEY1", "4", "r4", "b4"):
            with self.subTest(cmd=cmd):
                self.send(cmd=cmd, ms=20)
                self.check_search_opening()
                self.send(FAR, ms=20)
                self.assertEqual((self.step, self.claw, self.actual_claw),
                                 ("APPROACH", CLAW_OPEN_US, CLAW_OPEN_US))
                self.stop_check()
                self.send(cmd="0")

    def test_search_waits_for_both_servos(self):
        self.send(cmd="e", ms=800)
        for _ in range(8):
            self.send(cmd="d")
        self.assertEqual((self.actual_pitch, self.actual_claw), (CENTER_US + 400, CLAW_ESCORT_US))
        self.send(cmd="4")
        self.empty_start()
        self.send(EMPTY)
        self.assertEqual((self.actual_claw, self.v, self.w), (CLAW_OPEN_US, 0, 38))

    def test_retired_toggle_cannot_restore_forward_launch(self):
        self.send(cmd="xX4", ms=20)
        self.check_search_opening()
        self.send(EMPTY, ms=20)
        self.assertEqual((self.v, self.w, self.actual_claw), (0, 38, CLAW_OPEN_US))

    def test_search_fault_opponent_and_manual_stop_take_priority(self):
        for cmd, event, expected in (("4", "!", "UNSTICK"), ("b4", "zone", "RELOCATE"),
                                     ("4", "zone", "RELOCATE"),
                                     ("r4", "KEY2", "IDLE"), ("4", "0", "IDLE")):
            with self.subTest(cmd=cmd, event=event):
                self.send(cmd=cmd)
                self.check_search_opening()
                for _ in range(10):
                    self.send(EMPTY)
                    if self.w:
                        break
                self.assertEqual((self.step, self.v, self.w), ("SEARCH", 0, 38))
                if event == "zone":
                    self.send(OPPONENT)
                else:
                    self.send(EMPTY, cmd=event)
                if expected == "IDLE":
                    self.assertEqual(self.mode, "IDLE")
                    self.assertEqual((self.pitch, self.claw), (CENTER_US, CLAW_OPEN_US))
                    self.stop_check()
                else:
                    self.assertEqual((self.step, self.fault), (expected, -1))
                    self.assertEqual(self.claw, CLAW_OPEN_US)
                    self.assertLessEqual(self.v, 0)
                    self.recover_to_search()
                    self.send(cmd="0")

    def test_direct_two_deliveries_with_imu_turn_and_check(self):
        self.start("4", "DIRECT")
        self.direct_push()
        self.direct_release(900)
        self.direct_done()
        token = self.session
        self.send(EMPTY, yaw=900)
        self.assertEqual((self.heading, self.v, self.pitch), (1800, 0, GUIDE_US))
        self.assertGreater(self.w, 0)
        self.turn_check()
        for phase in ("CHECK", "CHECK", "SEARCH"):
            self.assertEqual(self.send(EMPTY), phase)
        self.assertNotEqual(token, self.session)
        self.assertEqual((self.zeros, self.delivered), (1, 1))
        for _ in range(3):
            self.send(EMPTY)
            if self.w:
                break
        self.assertEqual((self.actual_pitch, self.w), (LOW_SCAN_US, 38))
        self.direct_push()
        self.direct_release(900)
        self.direct_done()
        self.assertEqual((self.delivered, self.zeros), (2, 1))

    def test_match_clock_expires_during_disconnect_and_tick_wrap(self):
        self.send(cmd="WRAP")
        self.start("4", "DIRECT")
        self.send(EMPTY)
        self.assertGreater(self.w, 0)
        self.direct_push()
        self.assertEqual((self.actual_claw, self.actual_pitch), (CLAW_ESCORT_US, GUIDE_US))
        while self.elapsed + 400 < 179980:
            self.send(ms=400)
            self.stop_check()
        self.send(ms=179980 - self.elapsed)
        self.assertNotEqual(self.step, "DONE")
        self.assertEqual(self.send(ms=20), "DONE")
        self.assertEqual((self.elapsed, self.claw, self.pitch, self.team),
                         (180000, CLAW_OPEN_US, CENTER_US, "STOP"))
        self.send(EMPTY, ms=1600)
        self.assertEqual((self.actual_claw, self.actual_pitch), (CLAW_OPEN_US, CENTER_US))
        self.stop_check()

    def turn_check(self):
        self.send(EMPTY, yaw=1800)
        self.until(EMPTY, "CHECK")
        for _ in range(10):
            self.stop_check()
            if self.team == "CHECK":
                break
            self.send(EMPTY)
        self.assertEqual((self.team, self.actual_pitch, self.actual_claw), ("CHECK", GUIDE_US, CLAW_OPEN_US))

    def test_turn_check_disconnect_times_out_stopped_then_scans_low(self):
        self.start("4", "DIRECT")
        self.direct_push()
        self.direct_release(900)
        self.direct_done()
        self.turn_check()
        for _ in range(25):
            self.send(ms=100)
            self.stop_check()
            if self.step == "SEARCH":
                break
            self.assertEqual(self.step, "CHECK")
        self.assertEqual((self.step, self.team), ("SEARCH", "DIRECT"))
        self.assert_low_sweeps()

    def test_turn_check_single_multi_and_timeout(self):
        for obs, phase in ((SEAT, "SEAT"), (MULTIPLE, "SEPARATE"), (PENDING, "SEARCH")):
            with self.subTest(phase=phase):
                self.start("4", "DIRECT")
                self.direct_push()
                self.direct_release(900)
                self.direct_done()
                self.turn_check()
                self.until(obs, phase, limit=25)
                self.stop_check()
                if phase == "SEAT":
                    self.assertEqual(self.claw, CLAW_ESCORT_US)
                    self.until(SEAT, "PROBE")
                elif phase == "SEPARATE":
                    self.finish_multi_push()
                else:
                    self.assertEqual(self.pitch, LOW_SCAN_US)
                self.send(cmd="0")

    def test_first_delivery_remains_stopped(self):
        self.start("r4", "RED")
        self.release(start=False)
        self.finish_first_bay()
        for _ in range(40):
            self.assertEqual(self.send(EMPTY), "DONE")
            self.stop_check()
        self.assertEqual(self.delivered, 1)

    def test_opponent_interrupts_even_with_no_lock_and_blocks_forward_recovery(self):
        self.start("r4", "RED")
        self.send(EMPTY)
        self.assertEqual(self.send(OPPONENT), "RELOCATE")
        self.assertEqual(self.claw, CLAW_OPEN_US)
        self.stop_check()
        self.send(OPPONENT)
        self.assertEqual((self.v, self.w, self.claw), (-35, 0, CLAW_OPEN_US))
        self.send(OPPONENT, delta=-140)
        self.assertEqual((self.v, self.w), (0, 28))
        for _ in range(10):
            self.send(OPPONENT)
            self.assertEqual((self.v, self.w), (0, 28))
        self.send(EMPTY)
        self.assertEqual((self.v, self.w), (60, 0))
        self.assertEqual(self.send(EMPTY, delta=239), "RELOCATE")
        self.assertEqual((self.claw, self.actual_claw), (CLAW_OPEN_US, CLAW_OPEN_US))
        self.assertEqual(self.send(EMPTY, delta=1), "SEARCH")
        self.assertEqual((self.claw, self.actual_claw), (CLAW_OPEN_US, CLAW_OPEN_US))
        self.escort(start=False)
        self.assertEqual(self.send((1, 0, 85, 6600, 47, 0)), "HOLD")
        self.stop_check()
        self.assertEqual((self.pitch, self.claw, self.delivered), (MID_US, CLAW_ESCORT_US, 0))

    def test_mid_view_never_dips_and_crossing_aborts_on_link_loss(self):
        self.escort()
        for _ in range(22):
            self.assertEqual(self.send(BAY_CLEAR), "ESCORT")
            self.assertEqual((self.v, self.pitch), (22, MID_US))
        for _ in range(3):
            self.send(BAY_NEAR)
        self.wait_guard_up()
        self.send(BAY_VISIBLE)
        self.assertGreater(self.v, 0)
        self.assertEqual(self.send(ms=320), "HOLD")
        self.stop_check()
        self.assertEqual(self.send(BAY_NEAR), "HOLD")
        self.stop_check()

    def test_timeouts_and_stationary_ambiguity_relocate(self):
        self.start("4", "DIRECT")
        self.until(PENDING, "RELOCATE", limit=240)
        self.assertEqual(self.elapsed, 24000)
        self.recover_to_search()
        self.check_search_opening()
        # Move above the GUIDE threshold for the far approach timeout.
        self.until(FAR, "APPROACH")
        far_high = (1, 120, -80, 800, m.TARGET, 0)
        for _ in range(199):
            self.assertEqual(self.send(far_high), "APPROACH")
        self.assertEqual(self.send(FAR), "RELOCATE")
        self.until(EMPTY, "SEARCH", limit=30)
        self.align()
        for _ in range(249):
            self.assertEqual(self.send(SEAT, yaw=-500), "ALIGN_DELIVERY")
        self.assertEqual(self.send(SEAT), "RELOCATE")
        while self.actual_claw != CLAW_OPEN_US:
            self.stop_check()
            self.send(EMPTY)
        for _ in range(8):
            self.send(EMPTY)
            self.assertEqual(self.v, -35)
        self.send(EMPTY)
        self.assertEqual(self.w, 28)
        for _ in range(7):
            self.send(EMPTY)
        self.assertEqual(self.v, 60)
        for _ in range(12):
            self.send(EMPTY)
        self.assertEqual(self.step, "SEARCH")

    def test_direct_alignment_wrap_settle_and_full_distance(self):
        self.start("KEY1", "DIRECT")
        self.align()
        for yaw, turn in [(7200 + 140, -24), (-3600 - 140, 24), (3574, 18), (-3574, -18)]:
            self.assertEqual(self.send(SEAT, yaw=yaw), "ALIGN_DELIVERY")
            self.assertEqual((self.v, self.w, self.pitch), (12, turn, GUIDE_US))
        self.assertEqual(self.send(SEAT, ms=60, yaw=-25), "ALIGN_DELIVERY")
        self.stop_check()
        self.send(SEAT, ms=20, yaw=26)
        self.assertEqual(self.w, -18)
        self.assertEqual(self.send(SEAT, ms=60, yaw=3625), "ALIGN_DELIVERY")
        self.assertEqual(self.send(ms=20), "ESCORT")
        self.stop_check()
        self.send(SEAT, yaw=3608)
        self.assertEqual((self.heading, self.v, self.w), (0, 42, -2))
        self.direct_release(900)
        self.direct_done()

    def stable_direct_escort(self):
        self.start("4", "DIRECT")
        self.direct_push()
        for dx in (2, 4, 5, 4):
            self.assertEqual(self.send((1, dx, 116, 50000, 3, 0)), "ESCORT")
            self.assertEqual(self.v, 42)

    def test_direct_seat_bit_flicker_during_push(self):
        self.stable_direct_escort()
        # 12:15:46 trace, sampled flags/dx only. dy and pixels are synthetic.
        for flags, dx in [(1,4), (1,4), (1,4), (1,4), (3,3), (3,4), (3,3), (1,5), (1,5)]:
            for dy, pixels in ((112, 48000), (120, 52000)):
                obs = (1, dx, dy, pixels, flags, 0)
                self.assertEqual(self.send(obs, delta=14), "ESCORT")
                self.assertEqual((self.v, self.claw), (42, CLAW_ESCORT_US))
        self.assertEqual(self.send(obs, delta=648), "ESCORT")
        self.stop_check()
        self.assertEqual(self.claw, CLAW_ESCORT_US)
        self.assertEqual(self.send((1, 5, 116, 50000, 3, 0)), "RELEASE")

    def test_direct_weak_evidence_has_limits(self):
        weak = (1, 5, 116, 50000, 1, 0)
        for bad in (LOST, EMPTY, MULTIPLE, (1, 44, 116, 50000, 1, 0),
                    (1, 5, 80, 50000, 1, 0), (1, 5, 116, 37000, 1, 0)):
            self.stable_direct_escort()
            self.send(weak)
            self.assertEqual(self.v, 42)
            self.send(bad)
            self.stop_check()
            self.send(cmd="0")
        self.stable_direct_escort()
        self.send(weak)
        self.send(ms=160)
        self.stop_check()
        self.send(cmd="0")
        self.stable_direct_escort()
        self.seq += 1
        self.send(weak)
        self.stop_check()
        self.send(cmd="0")
        self.stable_direct_escort()
        self.send(weak, delta=181)
        self.stop_check()
        self.send(cmd="0")
        self.stable_direct_escort()
        for _ in range(10):
            self.send(weak)
            self.assertEqual(self.v, 42)
        self.until(weak, "RETRY", limit=7)
        self.stop_check()

    def test_missed_grab_then_mid_push_drop_latches(self):
        self.start("4", "DIRECT")
        self.enter_guide()
        self.until(SEAT, "SEAT")
        for _ in range(9):
            self.assertEqual(self.send(LARGE), "SEAT")
        for _ in range(3):
            self.assertEqual(self.send(LOST), "SEAT")
        self.assertEqual(self.send(LOST), "SEAT")
        self.stop_check()
        self.until(EMPTY, "RELOCATE", limit=4)
        self.recover_to_search()
        self.direct_push()
        self.send(SEAT, delta=365)
        self.drop("HOLD")
        for _ in range(8):
            self.assertEqual(self.send(SEAT), "HOLD")
            self.stop_check()
        self.assertEqual(self.delivered, 0)

    def test_direct_retry_before_escort_travel_starts_a_full_push(self):
        self.start("4", "DIRECT")
        self.direct_push()
        self.drop()
        self.backoff(LOW_SCAN_US)
        self.direct_push()
        self.direct_release(900)
        self.direct_done()

    def test_align_loss_requires_four_distinct_consecutive_packets(self):
        self.start("4", "DIRECT")
        self.align()
        self.send(SEAT, yaw=-480, delta=70)
        self.send(LOST)
        self.send(ms=180)
        self.stop_check()
        self.send(LARGE)
        self.send(LOST)
        self.seq += 1
        for _ in range(3):
            self.assertEqual(self.send(LOST), "ALIGN_DELIVERY")
        self.send(SEAT)
        self.assertEqual((self.v, self.w), (12, 24))
        self.drop()
        self.backoff(LOW_SCAN_US)
        self.assertEqual((self.yaw, self.zeros), (-480, 1))
        self.direct_push()
        self.direct_release(900)
        self.direct_done()

    def test_retry_limit_and_reset(self):
        self.start("4", "DIRECT")
        for _ in range(5):
            self.probe(start=False)
            for _ in range(3):
                self.assertEqual(self.send(LOST), "PROBE")
                self.stop_check()
            self.assertEqual(self.send(LOST), "RETRY")
            self.backoff(LOW_SCAN_US)
        self.probe(start=False)
        for _ in range(3):
            self.assertEqual(self.send(LOST), "PROBE")
            self.stop_check()
        self.assertEqual(self.send(LOST), "RELOCATE")
        self.assertEqual(self.retry_limit, 1)
        self.stop_check()
        self.until(EMPTY, "SEARCH", limit=40)
        self.probe(start=False)
        for _ in range(3):
            self.assertEqual(self.send(LOST), "PROBE")
            self.stop_check()
        self.assertEqual(self.send(LOST), "RETRY")

    def test_no_false_direct_done_on_loss_or_drag(self):
        self.start("4", "DIRECT")
        self.direct_push()
        self.direct_release(900)
        for obs in [LOST] * 5 + [LARGE] * 5 + [SEAT] * 5:
            self.assertEqual(self.send(obs), "VERIFY")
        self.until(LOST, "RELOCATE", limit=30)
        self.assertEqual(self.delivered, 0)
        self.stop_check()

    def test_stop_during_push_and_missing_imu(self):
        self.start("KEY1", "DIRECT")
        self.direct_push()
        self.send(cmd="KEY1")
        self.assertEqual((self.mode, self.team, self.claw), ("IDLE", "STOP", CLAW_OPEN_US))
        self.stop_check()
        self.send(cmd="NO_IMU")
        self.assertEqual(self.send(cmd="4"), "HOLD")
        self.stop_check()
        self.send(cmd="0")
        self.assertEqual(self.send(cmd="r4"), "HOLD")
        self.stop_check()
        self.send(cmd="0")
        self.assertEqual(self.send(cmd="b4"), "HOLD")
        self.stop_check()

    def test_restart_waits_for_standard_claw_and_fresh_view(self):
        self.start("4", "DIRECT")
        self.probe(start=False)
        self.send(cmd="KEY2")
        self.send(cmd="KEY1")
        self.empty_start()
        self.assertEqual(self.send(FAR), "APPROACH")

    def test_direct_launch_skips_check(self):
        for cmd in ("4", "KEY1"):
            self.assertEqual(self.send(cmd=cmd, ms=20), "SEARCH")
            self.assertEqual(m.CommandReader().feed(self.reply), [("DIRECT", self.session)])
            self.assertEqual(self.pitch, CENTER_US)
            self.assertEqual(self.send(EMPTY), "SEARCH")
            self.assertEqual((self.v, self.w), (0, 38))
            self.send(cmd="0")
            self.stop_check()

    def test_check_multi_brakes_and_resets_on_non_multi(self):
        self.start("4", "DIRECT")
        self.direct_push()
        self.direct_release(900)
        self.direct_done()
        self.turn_check()
        for obs in (SEAT, SEAT, MULTIPLE, None, PAIR, EMPTY, MULTIPLE, MULTIPLE):
            self.assertEqual(self.send(obs), "CHECK")
            self.stop_check()
            self.assertEqual(self.claw, CLAW_OPEN_US)
        self.assertEqual(self.send(PAIR), "SEPARATE")
        self.finish_multi_push()

    def test_guide_vision_to_controller(self):
        for photo in ("touching_green_2300.jpg", "touching_light_seam_2300.jpg"):
            with self.subTest(photo=photo):
                self.start("4", "DIRECT")
                self.enter_guide()
                self.assertEqual(self.actual_pitch, GUIDE_US)
                tracker = m.GreenLock()
                target = Blob(212, 191, 219, 231, 44666)
                for t in range(0, 300, 100):
                    tracker.update([target], t, operator.sub)
                tracker.set_gaze(False)
                frame = ReplayFrame(Path(__file__).parent / "fixtures" / photo)
                self.send(LARGE)
                self.assertGreater(self.v, 0)
                for i, phase in enumerate(("APPROACH", "APPROACH", "SEPARATE")):
                    obs = m.observe(frame, tracker, "DIRECT", 300 + i*160, operator.sub)
                    self.assertEqual(obs, MULTIPLE)
                    self.assertEqual(self.send(obs, ms=160), phase)
                    self.stop_check()
                    self.assertEqual(self.claw, CLAW_OPEN_US)
                self.finish_multi_push()
                self.send(cmd="0")

    def test_check_empty_ambiguous_and_single_vision(self):
        frame = Mock()
        tracker = m.GreenLock(checking=True)
        for blobs, expected in (([], EMPTY), ([Blob(250,50,60,60)], EMPTY),
                                ([Blob(220,360,200,120)], PENDING)):
            frame.find_blobs.return_value = blobs
            self.assertEqual(m.observe(frame,tracker,"DIRECT",0,operator.sub),expected)
        frame.find_blobs.return_value = [Blob(212,191,219,231,44666)]
        for t, flags in enumerate((m.WAIT,m.WAIT,m.TARGET|m.SEATED)):
            self.assertEqual(m.observe(frame,tracker,"DIRECT",t*100,operator.sub)[4], flags)

    def test_search_stop_and_fault(self):
        self.start()
        self.send(ms=420)
        self.stop_check()
        self.send(EMPTY)
        self.assertEqual((self.v, self.w), (0, 38))
        self.send(PENDING)
        self.stop_check()
        self.send(FAR)
        self.send(FAR, cmd="rnN1euz")
        self.assertEqual((self.team, self.mode, self.v, self.claw), ("BLUE", "MISSION", 0, CLAW_OPEN_US))
        self.assertLess(self.w, 0)
        self.send(LOST)
        self.stop_check()
        self.send(FAR)
        self.assertLess(self.w, 0)
        self.assertEqual(self.send(FAR, cmd="!"), "UNSTICK")
        self.assertEqual((self.fault, self.v, self.w, self.claw), (-1, -35, 0, CLAW_OPEN_US))
        self.send(EMPTY, delta=-139)
        self.assertEqual(self.v, -35)
        self.send(EMPTY, delta=-1)
        self.assertEqual((self.v, self.w), (0, 28))
        for _ in range(4):
            self.assertEqual(self.send(EMPTY), "UNSTICK")
            self.assertEqual(self.claw, CLAW_OPEN_US)
        self.assertEqual(self.send(EMPTY), "SEARCH")
        self.assertEqual((self.claw, self.actual_claw), (CLAW_OPEN_US, CLAW_OPEN_US))
        self.stop_check()
        self.send(cmd="0")
        self.assertEqual((self.mode, self.team), ("IDLE", "STOP"))

    def test_handshake_and_stale_frame(self):
        self.start()
        for _ in range(10):
            self.assertEqual(self.send(ms=400), "SEARCH")
            self.assertIn("$C,BLUE,", self.reply)
            self.stop_check()
        self.seq = 120
        self.send(EMPTY)
        self.assertEqual(self.w, 38)
        old = self.session
        self.assertEqual(self.send(ms=320), "SEARCH")
        self.stop_check()
        self.assertNotEqual(old, self.session)
        self.send(wire=m.mission_frame(old, 121, FAR))
        self.stop_check()
        self.send(ms=300)
        self.assertIn("$C,BLUE,", self.reply)
        self.assertEqual(self.seq, 0)
        self.assertEqual(self.send(FAR), "APPROACH")
        self.send(FAR)
        self.assertLess(self.w, 0)

    def test_unstick_during_disconnect_requires_fresh_frames_before_backup(self):
        self.start("4", "DIRECT")
        self.send(EMPTY)
        self.send(ms=400)
        self.send(ms=400)
        self.assertEqual(self.send(cmd="!"), "UNSTICK")
        self.stop_check()
        for _ in range(4):
            self.send(ms=400)
            self.stop_check()
        for _ in range(9):
            self.send(EMPTY)
            self.assertEqual((self.v, self.w), (-35, 0))
        self.send(EMPTY)
        self.assertEqual((self.v, self.w), (0, 28))
        for _ in range(5):
            self.send(EMPTY)
        self.assertEqual(self.step, "SEARCH")

    def test_retry_stops_on_stale_link_or_backoff_timeout(self):
        for stale in (True, False):
            with self.subTest(stale=stale):
                self.start("4", "DIRECT")
                self.probe(start=False)
                self.until(LOST, "RETRY", limit=4)
                for _ in range(7):
                    self.send(LOST)
                self.assertLess(self.v, 0)
                if stale:
                    self.assertEqual(self.send(ms=320), "RETRY")
                    self.stop_check()
                else:
                    self.until(LOST, "RELOCATE", limit=45)
                    self.assertEqual((self.v, self.w), (-35, 0))
                self.send(cmd="0")

    def test_search_wait_budget_resumes_sweep_and_accepts_target(self):
        self.start("4", "DIRECT")
        for _ in range(12):
            self.assertEqual(self.send(PENDING), "SEARCH")
            self.stop_check()
        self.send(PENDING, ms=80)
        self.stop_check()
        self.send(PENDING, ms=20)
        self.assertEqual((self.v, self.w, self.pitch), (0, 38, CENTER_US))
        for _ in range(84):
            self.assertEqual(self.send(PENDING), "SEARCH")
            self.assertEqual((self.w, self.pitch), (38, CENTER_US))
        self.send(PENDING)
        self.assertEqual(self.pitch, LOW_SCAN_US)
        self.stop_check()
        for _ in range(8):
            self.send(PENDING)
            self.stop_check()
        self.assertEqual(self.send(FAR), "APPROACH")

    def test_scan_switches_after_8500_ms_at_each_pitch_and_stops_on_wait(self):
        self.start()
        # SEARCH now starts on the key event, at mission time zero.
        start = 0
        for pitch, next_pitch in ((CENTER_US, LOW_SCAN_US), (LOW_SCAN_US, CENTER_US)):
            if pitch == LOW_SCAN_US:
                for _ in range(6):
                    self.send(EMPTY)
                    self.stop_check()
            self.send(EMPTY)
            self.assertEqual((self.actual_pitch, self.w), (pitch, 38))
            for _ in range(42):
                self.send(EMPTY, ms=200)
                self.assertEqual((self.pitch, self.w), (pitch, 38))
            self.send(EMPTY, ms=80)
            self.assertEqual((self.pitch, self.w), (pitch, 38))
            self.send(EMPTY, ms=20)
            self.assertEqual(self.pitch, next_pitch)
            self.stop_check()
        for _ in range(6):
            self.send(EMPTY)
            self.stop_check()
        self.send(EMPTY)
        self.assertEqual((self.actual_pitch, self.w), (CENTER_US, 38))
        self.send(PENDING, ms=20)
        self.stop_check()
        while self.elapsed - start < 23980:
            self.assertEqual(self.send(EMPTY, ms=min(200, 23980 - (self.elapsed - start))), "SEARCH")
        self.assertEqual(self.send(EMPTY, ms=20), "RELOCATE")
        self.stop_check()
        self.send(cmd="0")
        self.send(cmd="r4")
        self.assertEqual((self.team, self.pitch), ("RED", CENTER_US))
        for _ in range(10):
            self.send(EMPTY)
            if self.w:
                break
            self.stop_check()
        self.assertEqual((self.step, self.v, self.w), ("SEARCH", 0, 38))
        self.send(cmd="0")
        self.stop_check()
        self.assertEqual(self.mode, "IDLE")

    def test_retry_turns_toward_last_seen_side_until_next_launch(self):
        self.start("4", "DIRECT")
        self.send(EMPTY)
        self.assertEqual(self.w, 38)
        for dx, turn in ((25, -38), (-25, 38), (80, -38)):
            with self.subTest(dx=dx):
                self.until(FAR, "APPROACH")
                self.send((1, dx, 0, 3000, m.TARGET, 0))
                for centred in (-24, 0, 24):
                    self.send((1, centred, 0, 3000, m.TARGET, 0))
                self.until(LOST, "RETRY")
                self.backoff()
                for _ in range(5):
                    self.send(EMPTY)
                    if self.w:
                        break
                self.assertEqual((self.pitch, self.v, self.w), (MID_US, 0, turn))
                self.send(PENDING)
                self.stop_check()
        self.send(cmd="0")
        self.start("KEY1", "DIRECT")
        # Empty startup check already waited for home and a new session.
        self.assertEqual(self.actual_pitch, CENTER_US)
        self.stop_check()
        self.send(EMPTY)
        self.assertEqual((self.actual_pitch, self.v, self.w), (CENTER_US, 0, 38))

    def test_transient_loss_then_lock_expiry(self):
        self.start()
        self.send(FAR)
        for _ in range(15):
            self.send(LOST)
            self.stop_check()
        self.assertEqual(self.send(FAR), "APPROACH")
        self.assertLess(self.w, 0)
        for _ in range(16):
            self.assertEqual(self.send(LOST), "APPROACH")
            self.stop_check()
        self.assertEqual(self.send(EMPTY), "RETRY")
        self.stop_check()
        self.backoff()

    def test_bright_cube_size_never_commands_pitch_or_closure(self):
        self.start("4", "DIRECT")
        self.until(FAR, "APPROACH")
        for pixels in (6500, 6000, 5999, 2400, 12000):
            self.send((1, 0, 0, pixels, m.TARGET, 0))
            self.assertEqual((self.pitch, self.v, self.claw), (CENTER_US, 60, CLAW_OPEN_US))
            self.assertIsNone(self.gaze)
        # Low target: tilt one raw dy/4 step per new packet, then resume travel.
        for dy, expected, speed in ((140, CENTER_US + 35, 0), (100, CENTER_US + 60, 0), (66, CENTER_US + 76, 0),
                                    (65, CENTER_US + 92, 60), (24, CENTER_US + 98, 60), (23, CENTER_US + 98, 60),
                                    (-23, CENTER_US + 98, 60), (-24, CENTER_US + 92, 60), (-80, CENTER_US + 72, 60)):
            self.send((1, 0, dy, 6500, m.TARGET, 0))
            self.assertEqual((self.pitch, self.v, self.claw), (expected, speed, CLAW_OPEN_US))
            self.send(ms=80)
            self.assertEqual((self.actual_pitch, self.pitch), (expected, expected))
            self.assertIsNone(self.gaze)

    def test_catchup_halts_or_pivots_above_stall_speed(self):
        self.start("4", "DIRECT")
        self.until(FAR, "APPROACH")
        for dx in (0, 24, 25, 40, 48, 49, 86, 87, 120, 300):
            for sign in (1, -1):
                previous = self.pitch
                self.send((1, sign * dx, 66, 6500, m.TARGET, 0))
                self.assertEqual((self.v, self.pitch), (0, previous + 16))
                if dx <= 48:
                    self.assertEqual(self.w, 0)
                else:
                    self.assertTrue(22 <= abs(self.w) <= 28)
                    self.assertLess(self.w * sign, 0)
        self.send((1, 86, 65, 6500, m.TARGET, 0))
        self.assertEqual((self.v, self.w), (42, -21))
        self.send((1, -87, 0, 6500, m.TARGET, 0))
        self.assertEqual((self.v, self.w), (0, 22))

    def test_raw_tracking_clamps_both_ends_and_needs_fresh_evidence(self):
        self.start("4", "DIRECT")
        self.until(FAR, "APPROACH")
        for _ in range(15):
            self.send((1, 0, -200, 6500, m.TARGET, 0))
        self.assertEqual((self.actual_pitch, self.pitch), (1100, 1100))
        for i in range(1, 26):
            self.send((1, 0, 200, 6500, m.TARGET, 0))
            self.assertEqual(self.pitch, 1100 + i * 45)
            self.assertIsNone(self.gaze)
            self.stop_check()
        self.send((1, 0, 176, 5999, m.TARGET, 0))
        self.assertEqual(self.pitch, 2269)
        self.send((1, 0, 200, 5999, m.TARGET, 0))
        self.assertEqual((self.actual_pitch, self.pitch), (2269, GUIDE_US))
        self.send(ms=240)
        self.assertEqual(self.actual_pitch, GUIDE_US)
        self.assertEqual(self.gaze, "GUIDE")
        # A fresh upward correction exits inspection without changing session.
        self.send((1, 0, -24, 6500, m.TARGET, 0), ms=20)
        self.assertEqual(self.gaze, "TRACK")
        self.assertEqual((self.pitch, self.v, self.claw), (2294, 22, CLAW_OPEN_US))

    def test_guide_tracks_each_new_frame_in_both_directions(self):
        self.start("4", "DIRECT")
        self.enter_guide((1, 0, 0, 6500, m.TARGET, 0))
        self.assertEqual(self.pitch, MOUTH_US)
        self.send(ms=100)
        self.assertEqual(self.actual_pitch, MOUTH_US)
        self.send((1, 0, 40, 6500, m.TARGET, 0))
        self.assertEqual(self.pitch, MOUTH_US + 10)
        self.send((1, 0, -40, 6500, m.TARGET, 0))
        self.assertEqual((self.pitch, self.gaze), (MOUTH_US, "TRACK"))
        self.assertEqual(self.claw, CLAW_OPEN_US)

    def test_latest_pitch_must_settle_before_three_seat_frames(self):
        self.start("4", "DIRECT")
        steady = (1, 0, 20, 6500, m.TARGET | m.SEATED, 0)
        self.enter_guide(steady)
        self.send(steady)
        self.send(steady)
        self.send(SEAT)
        self.assertEqual((self.actual_pitch, self.pitch), (2180, 2201))
        self.send(SEAT, ms=20)
        self.assertEqual((self.actual_pitch, self.pitch), (2196, 2217))
        for _ in range(9):
            self.assertEqual(self.send(steady, ms=20), "APPROACH")
            self.assertIsNone(self.gaze)
            self.stop_check()
            self.assertEqual(self.claw, CLAW_OPEN_US)
        self.send(steady, ms=20)
        self.assertEqual((self.gaze, self.actual_pitch), ("GUIDE", 2217))
        for phase in ("APPROACH", "APPROACH", "SEAT"):
            self.assertEqual(self.send(steady), phase)
            self.stop_check()

    def test_seat_and_probe_at_min_pitch(self):
        self.start("4", "DIRECT")
        small_dy = (1, 0, 20, 6500, m.TARGET | m.SEATED, 0)
        self.enter_guide(small_dy)
        self.until(small_dy, "SEAT", limit=3)
        self.until(small_dy, "PROBE")
        self.send(small_dy)
        self.assertEqual((self.pitch, self.v), (GUIDE_US, 22))
        self.send(small_dy, delta=24)
        self.until(small_dy, "ALIGN_DELIVERY")
        self.assertEqual(self.pitch, GUIDE_US)

    def test_mouth_threshold_needs_dy_minus_20_but_not_close_area(self):
        self.start("4", "DIRECT")
        self.follow_to_mouth()
        self.send(ms=100)
        self.assertEqual((self.actual_pitch, self.pitch), (MOUTH_US, MOUTH_US))
        self.send((1, 0, -21, 12000, m.TARGET, 0))
        self.assertEqual((self.pitch, self.v), (MOUTH_US, 18))
        self.assertIsNone(self.gaze)
        self.send((1, 0, -20, 1800, m.TARGET, 0))
        self.assertEqual((self.pitch, self.claw), (MOUTH_US, CLAW_OPEN_US))
        self.stop_check()
        start = self.elapsed
        self.wait_for_guide(SEAT)
        self.assertGreater(self.elapsed - start, GUIDE_SETTLE_MS)
        self.assertEqual(self.actual_pitch, GUIDE_US)
        self.send(ms=100)
        self.stop_check()
        for _ in range(2):
            self.assertEqual(self.send(SEAT), "APPROACH")
            self.assertEqual(self.claw, CLAW_OPEN_US)
        self.assertEqual(self.send(SEAT), "SEAT")

    def test_guide_tracks_back_up_and_rechecks_same_block(self):
        self.start("4", "DIRECT")
        self.enter_guide()
        token = self.session
        self.send(SEAT)
        self.send(SEAT)
        self.send((1, 0, -80, 6600, m.TARGET, 0))
        self.assertEqual((self.pitch, self.claw, self.session), (2280, CLAW_OPEN_US, token))
        self.assertEqual(self.gaze, "TRACK")
        self.send(ms=100)
        self.assertEqual((self.actual_pitch, self.pitch), (2280, 2280))
        self.send(SEAT)
        self.assertEqual((self.pitch, self.claw), (GUIDE_US, CLAW_OPEN_US))
        self.wait_for_guide(SEAT)
        for expected in ("APPROACH", "APPROACH", "SEAT"):
            self.assertEqual(self.send(SEAT), expected)
            self.assertEqual(self.session, token)

    def test_upward_correction_during_settle_keeps_travel_limit(self):
        self.start("4", "DIRECT")
        self.follow_to_mouth()
        self.send((1, 0, 120, 6600, m.TARGET, 0))
        self.send((1, 0, -24, 6600, m.TARGET, 0), ms=100, delta=200)
        self.assertEqual((self.pitch, self.claw), (2204, CLAW_OPEN_US))
        self.assertEqual(self.gaze, "TRACK")
        self.send(LARGE)
        self.wait_for_guide(LARGE)
        self.send(LARGE, delta=19)
        self.assertEqual(self.send(ms=20, delta=1), "RETRY")
        self.stop_check()

    def test_camera_follows_bright_cube_past_neighbour_into_guide_and_delivers(self):
        self.start("KEY1", "DIRECT")
        tracker, frame = m.GreenLock(), Mock()
        token = self.session

        def observe(cy, size=82, neighbour=False, missing=False, delta=0):
            target = Blob(320 - size // 2, cy - size // 2, size, size)
            other = Blob(370, cy - 45, 90, 90)
            frame.find_blobs.return_value = ([other] if neighbour else []) + (
                [] if missing else [target])
            obs = m.observe(frame, tracker, self.team, self.elapsed + 100, operator.sub)
            self.send(obs, delta=delta)
            self.assertEqual(self.session, token)
            self.assertFalse(tracker.expired)
            if obs[4] & m.TARGET:
                self.assertEqual(tracker.box, target.rect())
                self.assertEqual(obs[1:4], (0, cy - 240, size * size))
            if self.gaze == "GUIDE":
                self.assertTrue(MOUTH_US <= self.actual_pitch <= GUIDE_US)
                tracker.set_gaze(False)
            elif self.gaze:
                self.assertEqual((self.gaze, self.step), ("LOOK", "TURN_AWAY"))
            return obs[4]

        for flags in (m.WAIT, m.WAIT, m.TARGET, m.TARGET):
            self.assertEqual(observe(240, neighbour=True), flags)
        self.assertEqual((self.step, self.pitch, self.v), ("APPROACH", CENTER_US, 60))
        observe(320, neighbour=True)
        self.assertEqual((self.pitch, self.v), (CENTER_US + 20, 0))
        # Forward travel moves the cube down the image as the camera follows.
        # Lose it once with a larger neighbour still visible. Keep the session.
        for i in range((MOUTH_US - self.pitch) // 10 + 3):
            previous = self.pitch
            flags = observe(280, neighbour=True, missing=(i == 4))
            waiting = 4 <= i <= 6
            self.assertEqual(flags, m.WAIT if waiting else m.TARGET)
            self.assertEqual(self.pitch, previous if waiting else previous + 10)
            self.assertEqual(self.claw, CLAW_OPEN_US)
            self.assertIsNone(self.gaze)
            if waiting:
                self.stop_check()
        self.assertEqual(self.pitch, MOUTH_US)
        observe(280)
        self.stop_check()
        observe(280)
        self.stop_check()
        self.send(ms=GUIDE_SETTLE_MS)
        self.assertIsNone(self.gaze)
        self.send(ms=20)
        self.assertEqual(self.gaze, "GUIDE")
        self.assertEqual(self.actual_pitch, 2200)
        tracker.set_gaze(False)
        self.stop_check()
        for i in range(11):
            self.assertEqual(observe(240 + 8 * i, 74 + 7 * i, delta=20 if self.v else 0), m.TARGET)
            self.assertTrue(2200 <= self.actual_pitch <= GUIDE_US)
            self.assertEqual((self.step, self.v, self.claw),
                             ("APPROACH", 22 if i < 3 else 0, CLAW_OPEN_US))
        for i in range(8):
            self.assertEqual(observe(322, 180), m.TARGET | m.SEATED)
            self.stop_check()
            if self.step == "SEAT":
                break
            self.assertEqual(self.claw, CLAW_OPEN_US)
        self.assertGreaterEqual(i, 2)
        self.assertEqual(self.step, "SEAT")
        for i in range(10):
            observe(322, 180)
            self.assertEqual(self.step, "SEAT" if i < 9 else "PROBE")
            self.stop_check()
        observe(322, 180, delta=23)
        self.assertEqual((self.step, self.v), ("PROBE", 22))
        for i in range(3):
            observe(322, 180, delta=1 if not i else 0)
            self.assertEqual(self.step, "PROBE" if i < 2 else "ALIGN_DELIVERY")
            self.stop_check()
        observe(322, 180)
        self.assertEqual((self.step, self.v, self.heading), ("ESCORT", 42, 0))
        observe(322, 180, delta=900)
        self.assertEqual((self.step, self.claw), ("RELEASE", CLAW_OPEN_US))
        for _ in range(7):
            observe(322, 180)
        self.assertEqual(self.v, -22)
        observe(300, 120, delta=-80)
        self.assertEqual(self.step, "VERIFY")
        for _ in range(5):
            observe(300, 120)
        self.assertEqual((self.step, self.delivered), ("TURN_AWAY", 1))

    def test_real_diagonal_at_travel_limit_can_seat_without_backoff(self):
        self.start("4", "DIRECT")
        self.enter_guide()
        tracker, frame = m.GreenLock(), Mock()
        frame.find_blobs.return_value = [Blob(192, 87, 257, 267, 39100)]
        for i in range(3):
            pending = m.observe(frame, tracker, "DIRECT", i * 100, operator.sub)
        self.send(pending, delta=219)
        self.assertEqual(self.v, 18)
        self.send(ms=20, delta=1)
        self.stop_check()
        self.assertEqual(self.step, "APPROACH")
        tracker.set_gaze(False)
        frame.find_blobs.return_value = [Blob(190, 137, 280, 283, 43242)]
        for i in range(3):
            report = m.observe(frame, tracker, "DIRECT", (i + 3) * 100, operator.sub)
            self.assertEqual(report, (1, 10, 38, 43242, m.TARGET | m.SEATED, 0))
            self.send(report)
            self.stop_check()
            self.assertEqual(self.claw, CLAW_OPEN_US if i < 2 else CLAW_ESCORT_US)
        self.assertEqual(self.step, "SEAT")
        for _ in range(10):
            self.send(LOST)
            self.assertEqual((self.step, self.claw), ("SEAT", CLAW_ESCORT_US))
            self.stop_check()
        self.until(report, "PROBE", limit=3)
        for _ in range(5):
            self.send(LOST)
            self.assertEqual((self.step, self.claw), ("PROBE", CLAW_ESCORT_US))
            self.stop_check()
        self.send(report)
        self.assertGreater(self.v, 0)

    def expire_near_lock(self):
        self.enter_guide()
        self.assertGreaterEqual(self.actual_pitch, 2150)
        self.assertEqual(self.send((1, 4, 30, 12000, m.TARGET, 0)), "APPROACH")
        for _ in range(90):
            if self.send(LOST, ms=20) == "HOLD":
                self.stop_check()
                return
            self.assertEqual(self.step, "APPROACH")
        self.fail("Near lock did not expire")

    def first_near_retry(self, pitch=LOW_SCAN_US):
        self.expire_near_lock()
        for _ in range(21):
            self.assertEqual(self.send(LOST), "HOLD")
            self.stop_check()
        self.assertEqual(self.send(LOST), "RETRY")
        self.backoff(pitch)

    def test_second_close_approach_loss_relocates(self):
        def expire_at(pitch, expected):
            self.until(FAR, "APPROACH")
            for _ in range(16):
                if self.pitch == pitch:
                    break
                dy = 4 * max(-20, min(20, pitch - self.pitch))
                self.assertEqual(self.send((1, 0, dy, 800, m.TARGET, 0)), "APPROACH")
            for _ in range(16):
                self.assertEqual(self.send(LOST), "APPROACH")
                self.assertEqual(self.actual_pitch, pitch)
            self.assertEqual(self.send(LOST, ms=20), expected)
            self.stop_check()

        self.start("4", "DIRECT")
        expire_at(1979, "RETRY")
        self.backoff()
        expire_at(1980, "RETRY")
        self.backoff()
        expire_at(2020, "RELOCATE")
        self.assertEqual(self.retry_limit, 0)
        self.until(EMPTY, "SEARCH", limit=30)
        expire_at(1980, "RETRY")

    def test_second_near_claw_jam_relocates_instead_of_five_retries(self):
        self.start("4", "DIRECT")
        self.first_near_retry()
        self.expire_near_lock()
        for _ in range(6):  # WAIT frames at 500 and 600 ms count.
            self.assertEqual(self.send(LOST), "HOLD")
            self.assertEqual(self.actual_claw, CLAW_OPEN_US)
            self.stop_check()
        self.assertEqual(self.send(LOST), "RELOCATE")
        self.stop_check()
        self.assertEqual(self.send(EMPTY), "RELOCATE")
        self.assertLess(self.v, 0)
        self.assertEqual(self.send(EMPTY, delta=-140), "RELOCATE")
        self.assertNotEqual(self.w, 0)
        for _ in range(7):
            self.assertEqual(self.send(EMPTY), "RELOCATE")
        self.assertGreater(self.v, 0)
        self.assertEqual(self.send(EMPTY, delta=240), "SEARCH")
        self.first_near_retry(LOW_SCAN_US)

    def test_second_claw_jam_while_closed_opens_claw_before_relocate(self):
        self.start("4", "DIRECT")
        self.first_near_retry()
        self.enter_guide()
        self.until(SEAT, "SEAT", limit=3)
        for _ in range(35):
            self.assertEqual(self.send(LARGE), "SEAT")
        self.assertEqual(self.send(LARGE, ms=20), "RELOCATE")
        self.assertEqual((self.actual_claw, self.claw), (CLAW_ESCORT_US, CLAW_OPEN_US))
        self.stop_check()
        while self.actual_claw != CLAW_OPEN_US:
            self.assertEqual(self.send(LOST, ms=20), "RELOCATE")
            if self.actual_claw != CLAW_OPEN_US:
                self.stop_check()
        self.send(LOST)
        self.assertLess(self.v, 0)

    def test_near_lock_loss_or_wheel_fault_cannot_trigger_reverse_loop(self):
        for event in ("loss", "fault"):
            self.start("4", "DIRECT")
            self.enter_guide()
            self.send((1, 4, 30, 32100, m.TARGET, 0))
            if event == "loss":
                self.until(LOST, "HOLD", limit=18)
            else:
                self.assertEqual(self.send(LOST, cmd="!"), "HOLD")
            for _ in range(12):
                self.send(LOST)
                self.stop_check()
            self.send(cmd="0")

    def test_near_creep_stops_at_165px_and_retries_at_220mm_between_frames(self):
        self.start("4", "DIRECT")
        self.enter_guide()
        self.send((1, 0, 165, 5600, m.TARGET, 0))
        self.stop_check()
        self.send((1, 0, 116, 5600, m.TARGET, 0))
        self.assertEqual((self.v, self.claw), (22, CLAW_OPEN_US))
        self.send((1, 0, 164, 5600, m.TARGET, 0), delta=219)
        self.assertEqual((self.v, self.claw), (22, CLAW_OPEN_US))
        self.assertEqual(self.send(ms=20, delta=1), "RETRY")
        self.stop_check()
        self.backoff(LOW_SCAN_US)

    def test_obstructed_pocket_retries_without_commanding_a_push(self):
        self.start("4", "DIRECT")
        self.enter_guide()
        obstructed = (1, 0, 165, 6600, m.TARGET, 0)
        for _ in range(100):
            self.send(obstructed)
            self.stop_check()
            if self.step == "RETRY":
                self.assertEqual(self.claw, CLAW_OPEN_US)
                break
            self.assertEqual((self.step, self.claw), ("APPROACH", CLAW_OPEN_US))
        self.backoff(LOW_SCAN_US)

    def test_no_delivery_before_closure_recheck_and_measured_probe(self):
        for cmd, team, phase in (("4", "DIRECT", "ALIGN_DELIVERY"), ("r4", "RED", "FIND_ZONE")):
            with self.subTest(team=team):
                self.start(cmd, team)
                self.enter_guide(SEAT)
                for expected in ("APPROACH", "APPROACH", "SEAT"):
                    self.assertEqual(self.send(SEAT), expected)
                    self.stop_check()
                if team == "DIRECT":
                    # Even valid reports cannot replace reaching the claw setpoint.
                    for _ in range(11):
                        self.assertEqual(self.send(SEAT, cmd="STALL_CLAW"), "SEAT")
                        self.assertEqual((self.claw, self.actual_claw), (CLAW_ESCORT_US, CLAW_OPEN_US))
                        self.stop_check()
                    for ms in (100, 100, 100, 100, 100, 100, 80):
                        self.assertEqual(self.send(SEAT, ms=ms), "SEAT")
                        self.assertLess(self.actual_claw, CLAW_ESCORT_US)
                        self.stop_check()
                    self.assertEqual(self.send(SEAT, ms=20), "SEAT")
                    self.assertEqual(self.actual_claw, CLAW_ESCORT_US)
                    self.assertEqual(self.send(SEAT), "SEAT")
                    self.assertEqual(self.send(SEAT), "PROBE")
                else:
                    for i in range(7):
                        self.assertEqual(self.send(SEAT), "SEAT")
                        self.assertEqual((self.claw, self.actual_claw), (CLAW_ESCORT_US, CLAW_OPEN_US + 80*(i+1)))
                        self.stop_check()
                    self.until(SEAT, "PROBE", limit=3)
                self.assertEqual(self.send(SEAT, delta=23), "PROBE")
                self.assertEqual(self.v, 22)
                for delta in (1, 0):
                    self.assertEqual(self.send(SEAT, delta=delta), "PROBE")
                    self.stop_check()
                self.assertEqual(self.send(SEAT), phase)
                self.stop_check()
                self.send(cmd="0")

    def test_guide_after_reacquisition_does_not_inherit_loss_timer(self):
        self.start("4", "DIRECT")
        self.follow_to_mouth()
        for _ in range(15):
            self.assertEqual(self.send(LOST), "APPROACH")
            self.assertIsNone(self.gaze)
            self.stop_check()
        self.send(LARGE)
        self.wait_for_guide(LARGE)
        self.assertEqual(self.step, "APPROACH")
        self.until(SEAT, "SEAT", limit=3)

    def test_new_token_requires_guide_before_resuming_direct_push(self):
        self.start("4", "DIRECT")
        self.direct_push()
        token = self.session
        self.send(ms=400)
        self.assertNotEqual(self.session, token)
        self.assertEqual(self.send(SEAT), "ESCORT")
        self.assertEqual(self.gaze, "GUIDE")
        self.send(ms=100)
        self.stop_check()
        for _ in range(5):
            self.assertEqual(self.send(LARGE), "ESCORT")
            self.stop_check()
        self.assertEqual(self.send(SEAT), "ESCORT")
        self.assertEqual(self.v, 42)
        self.send(ms=400)
        self.until(LARGE, "RETRY", limit=16)
        self.stop_check()

    def test_new_session_cannot_prove_release(self):
        self.start("4", "DIRECT")
        self.direct_push()
        self.direct_release(900)
        self.send(ms=400)
        self.assertEqual(self.send(RELEASED), "RELOCATE")
        self.assertEqual(self.delivered, 0)
        self.stop_check()

    def test_size_alone_and_one_repeated_frame_cannot_close(self):
        self.start()
        self.enter_guide()
        for _ in range(3):
            self.assertEqual(self.send(LARGE), "APPROACH")
            self.assertEqual(self.claw, CLAW_OPEN_US)
        self.send(SEAT)
        self.send(ms=180)
        self.seq += 1
        self.send(SEAT)
        self.assertEqual((self.step, self.claw), ("APPROACH", CLAW_OPEN_US))
        self.assertEqual(self.send(LARGE, delta=220), "RETRY")

    def test_seat_boundaries_and_post_close_timeout(self):
        self.start("4", "DIRECT")
        self.enter_guide()
        edge = (1, -48, 1, 6000, 3, 0)
        for bad in ((1, -49, 1, 6000, 3, 0), (1, 0, 0, 6000, 3, 0),
                    (1, 0, 80, 5999, 3, 0)):
            self.send(bad)
            self.send(edge)
            self.assertEqual(self.send(edge), "APPROACH")
        self.assertEqual(self.send(edge), "SEAT")
        for i in range(35):
            self.assertEqual(self.send(SEAT if i % 2 else LARGE), "SEAT")
        self.assertEqual(self.send(SEAT), "RELOCATE")
        self.assertEqual(self.claw, CLAW_OPEN_US)
        self.stop_check()

    def test_probe_accepts_seated_settling_up_to_28px_and_25_percent(self):
        ref = (1, 0, 85, 8800, m.TARGET | m.SEATED, 0)
        for sign in (-1, 1):
            with self.subTest(sign=sign):
                self.probe(seat=ref)
                settled = (1, 28 * sign, 85 + 28 * sign, 8800 + 2200 * sign, m.TARGET | m.SEATED, 0)
                self.assertEqual(self.send(settled, delta=23), "PROBE")
                self.assertEqual(self.v, 22)
                for i in range(3):
                    self.assertEqual(self.send(settled, delta=1 if not i else 0),
                                     "PROBE" if i < 2 else "FIND_ZONE")
                    self.stop_check()
                self.send(cmd="0")

    def test_probe_settling_and_one_weak_frame(self):
        # Measured starting reference; subsequent dy/area are synthetic.
        self.probe(seat=(1, -14, 38, 44690, 3, 0))
        weak = (1, 4, 88, 49000, 1, 0)
        self.assertEqual(self.send(weak, delta=21), "PROBE")
        self.assertEqual(self.v, 22)
        settled = (1, 13, 95, 53500, 3, 0)
        self.send(settled, delta=1)
        self.assertEqual(self.v, 22)
        self.assertEqual(self.send(settled, delta=2), "PROBE")
        self.stop_check()
        self.send(weak)
        self.stop_check()
        for phase in ("PROBE", "PROBE", "FIND_ZONE"):
            self.assertEqual(self.send(settled), phase)
            self.stop_check()

    def test_probe_weak_frame_cannot_start_or_extend_motion(self):
        self.probe()
        self.send(LARGE)
        self.assertEqual(self.v, 22)
        self.send(LARGE)
        self.stop_check()
        self.send(SEAT)
        self.assertEqual(self.v, 22)
        self.send(LARGE)
        self.send(ms=140)
        self.stop_check()
        self.send(LARGE)
        self.stop_check()
        self.send(SEAT)
        self.send(LOST)
        self.stop_check()
        self.send(LARGE)
        self.stop_check()
        self.send(SEAT)
        self.seq += 1
        self.send(LARGE)
        self.stop_check()

    def test_probe_settling_at_new_limits(self):
        for sign in (-1, 1):
            self.probe(seat=(1, -14*sign, 85, 20000, 3, 0))
            edge = (1, 41*sign, 85 + 70*sign, 20000 + 7000*sign, 3, 0)
            self.send(edge, delta=22)
            self.assertEqual(self.v, 22)
            for i, phase in enumerate(("PROBE", "PROBE", "FIND_ZONE")):
                self.assertEqual(self.send(edge, delta=2 if not i else 0), phase)
                self.stop_check()
            self.send(cmd="0")

    def test_probe_settled_survives_slow_red_frame_cadence(self):
        ref = (1, 5, 93, 46489, m.TARGET | m.SEATED, 0)
        settled = (1, -16, 135, 45290, m.TARGET | m.SEATED, 0)
        self.probe(seat=ref)
        self.assertEqual(self.send(settled, delta=29), "PROBE")
        self.stop_check()
        for phase in ("PROBE", "FIND_ZONE"):
            for _ in range(8):
                self.assertEqual(self.send(ms=20), "PROBE")
                self.stop_check()
            self.assertEqual(self.send(settled, ms=20), phase)
            self.stop_check()
        self.send(cmd="0")

    def test_probe_allows_cube_sliding_down_to_push_plate_in_open_mouth(self):
        # 2026-12-19 BLUE log: SEAT at S=2275 ref dy=10 -> PROBE 29 mm -> dy=120 px=43439.
        ref = (1, -17, 10, 39351, m.TARGET | m.SEATED, 0)
        seated_low = (1, -28, 120, 43439, m.TARGET | m.SEATED, 0)
        self.probe(seat=ref)
        self.assertEqual(self.send(seated_low, delta=29), "PROBE")
        self.stop_check()
        for phase in ("PROBE", "FIND_ZONE"):
            self.assertEqual(self.send(seated_low), phase)
            self.stop_check()
        self.send(cmd="0")

    def test_find_zone_debounces_dropout_and_keeps_last_side(self):
        self.start("b4", "BLUE")
        self.enter_guide(SEAT)
        self.until(SEAT, "PROBE")
        self.send(SEAT, delta=24)
        self.until(SEAT, "FIND_ZONE")
        for _ in range(11):
            self.send(LOST)
        # Seeing the bay on the right commands CW turn (-w) and remembers -1.
        self.assertEqual(self.send((0, 0, 0, 0, m.ZONE | m.WAIT, 73)), "FIND_ZONE")
        self.assertLess(self.w, 0)
        # Centered then 1..3 dropped frames must stay stopped, not jerk left.
        self.assertEqual(self.send((0, 0, 0, 0, m.ZONE | m.WAIT, 15)), "FIND_ZONE")
        self.stop_check()
        for _ in range(3):
            self.assertEqual(self.send(LOST), "FIND_ZONE")
            self.stop_check()
        # Only after 4 consecutive misses does it resume turning toward the last side (CW).
        self.assertEqual(self.send(LOST), "FIND_ZONE")
        self.assertLess(self.w, 0)
        self.send(cmd="0")

    def test_find_zone_near_recheck_survives_guide_relock_wait_frames(self):
        self.start("b4", "BLUE")
        self.enter_guide(SEAT)
        self.until(SEAT, "PROBE")
        self.send(SEAT, delta=24)
        self.until(SEAT, "FIND_ZONE")
        for _ in range(11):
            self.send(LOST)
        for _ in range(3):
            self.send((0, 0, 0, 0, m.ZONE | m.WAIT, 0))
        # Slew down to 2300 us and settle 160 ms.
        for _ in range(12):
            self.send(LOST)
        # 2 in-flight LOOK frames + 2 GUIDE reacquisition WAIT frames must NOT abort to RETRY.
        for _ in range(4):
            self.assertEqual(self.send(LOST), "FIND_ZONE")
            self.stop_check()
        for phase in ("FIND_ZONE", "FIND_ZONE", "ESCORT"):
            self.assertEqual(self.send(SEAT), phase)
        self.assertEqual(self.pitch, MID_US)
        self.send(cmd="0")

    def test_probe_rejects_drift_or_lost_seat_during_and_after_push(self):
        ref = (1, -14, 85, 20000, m.TARGET | m.SEATED, 0)
        cases = [(42, 85, 20000), (-106, 85, 20000), (0, 156, 20000),
                 (0, 14, 20000), (0, 85, 27001), (0, 85, 12999)]
        bad = [(1, dx, dy, area, m.TARGET | m.SEATED, 0) for dx, dy, area in cases]
        bad += [(1, 0, 85, 5000, m.TARGET, 0), LOST]
        for stopped in (False, True):
            for obs in bad:
                with self.subTest(obs=obs, stopped=stopped):
                    self.probe(seat=ref)
                    if stopped:
                        self.assertEqual(self.send(ref, delta=24), "PROBE")
                        self.stop_check()
                    self.assertEqual(self.send(obs, delta=0 if stopped else 12), "PROBE")
                    self.stop_check()
                    self.assertEqual(self.send(ref), "PROBE")
                    self.assertEqual(self.v, 0 if stopped else 22)
                    self.send(cmd="0")

    def close_on_single(self):
        self.start("4", "DIRECT")
        self.enter_guide()
        for state in ("APPROACH", "APPROACH", "SEAT"):
            self.assertEqual(self.send(SEAT), state)
            self.stop_check()
        self.assertEqual(self.claw, CLAW_ESCORT_US)

    def test_one_pair_flash_keeps_lock_then_single_probes_and_escorts(self):
        self.start("4", "DIRECT")
        self.enter_guide()
        tracker, frame = m.GreenLock(), Mock()
        greens = [Blob(240, 220, 160, 170), Blob(410, 220, 160, 170)]
        frame.find_blobs.side_effect = lambda colors, **kw: greens
        def observe(i):
            return m.observe(frame, tracker, "DIRECT", i * 100, operator.sub)
        for i in range(3):
            observe(i)
        tracker.set_gaze(False)
        obs = observe(3)
        self.assertEqual(obs, (1, 0, 65, 27200, m.TARGET | m.MULTI, 0))
        self.assertEqual(self.send(obs), "APPROACH")
        self.stop_check()
        greens.pop()
        greens[0] = Blob(240, 206, 160, 160)
        self.assertEqual(observe(4)[4], m.TARGET)
        greens[:] = [Blob(240, 220, 160, 170), Blob(535, 220, 95, 170)]
        for i in range(5, 8):
            obs = observe(i)
            self.assertEqual(obs[4], m.TARGET | m.SEATED)
            self.assertEqual(self.send(obs), "APPROACH" if i < 7 else "SEAT")
        self.until(obs, "PROBE")
        self.send(obs)
        self.assertGreater(self.v, 0)
        self.send(obs, delta=24)
        self.until(obs, "ALIGN_DELIVERY")
        self.assertEqual(self.send(obs, yaw=0), "ESCORT")

    def test_pair_remains_after_closing(self):
        self.close_on_single()
        token = self.session
        for _ in range(9):
            self.assertEqual(self.send(PAIR), "SEAT")
        self.assertEqual(self.send(PAIR), "SEPARATE")
        self.finish_multi_push()
        self.assertNotEqual(token, self.session)
        seen_pitches = set()
        for _ in range(95):
            self.assertEqual(self.send(EMPTY), "SEARCH")
            self.assertIn(self.pitch, (2200, 1700))
            seen_pitches.add(self.pitch)
        self.assertEqual(seen_pitches, {2200, 1700})

    def test_pair_requires_consecutive_evidence(self):
        self.close_on_single()
        for obs in [PAIR]*9 + [SEAT, SEAT, MULTIPLE, PAIR, LOST, LOST, LOST]:
            self.assertEqual(self.send(obs), "SEAT")
        self.assertEqual(self.send(LOST), "SEAT")
        self.stop_check()
        self.until(EMPTY, "RELOCATE", limit=4)
        self.assertEqual(self.claw, CLAW_OPEN_US)

    def test_direct_scan_after_360_mm_alternates_low_pitches(self):
        self.cluster_finish(self.cluster_start("4", "DIRECT"))
        self.assert_low_sweeps()

    def assert_low_sweeps(self):
        token = self.session
        seen = []
        for _ in range(185):
            self.assertEqual(self.send(EMPTY), "SEARCH")
            self.assertEqual(self.session, token)
            self.assertIn(self.pitch, (2200, 1700))
            if not seen or seen[-1] != self.pitch:
                seen.append(self.pitch)
        self.assertEqual(seen[:3], [2200, 1700, 2200])

    def test_direct_post_spread_loss_resumes_low_scan(self):
        cluster = self.cluster_start("4", "DIRECT")
        self.cluster_finish(cluster)
        token = self.session
        self.assertEqual(self.send(FAR),"APPROACH")
        self.until(LOST,"SEARCH")
        self.assertNotEqual(self.session, token)
        seen = set()
        for _ in range(95):
            self.assertEqual(self.send(EMPTY), "SEARCH")
            self.assertIn(self.pitch, (2200, 1700))
            seen.add(self.pitch)
        self.assertEqual(seen, {2200, 1700})
        while self.actual_pitch != self.pitch:
            self.send(EMPTY, ms=20)
        self.assertEqual(self.send(FAR),"APPROACH")

    def second_direct_push(self):
        cluster = self.cluster_start("4", "DIRECT")
        self.cluster_finish(cluster)
        self.cluster_enter()
        while self.actual_claw != self.cluster_claw:
            self.send(cluster,ms=20)
        near = (0,0,80,41000,m.CLUSTER,0)
        for _ in range(30):
            self.send(near)
            if self.v == 52 and self.actual_pitch >= 1950:
                break
        self.assertEqual(self.v,52)
        return near

    def test_direct_second_push_distance_cap(self):
        self.second_direct_push()
        self.assertEqual(self.send(EMPTY, delta=360), "SEARCH")
        self.assertEqual((self.pitch, self.claw), (2200, CLAW_OPEN_US))
        self.stop_check()
        self.send(ms=420)
        self.stop_check()

    def test_direct_second_push_timeout(self):
        self.second_direct_push()
        for _ in range(32):
            if self.send(EMPTY) == "SEARCH":
                break
            self.assertEqual(self.v, 52)
        self.assertEqual((self.step, self.pitch, self.claw), ("SEARCH", 2200, CLAW_OPEN_US))
        self.stop_check()

    def test_pair_streak_is_distinct_from_seat_and_reset_by_seq_gap(self):
        self.start()
        self.enter_guide()
        for obs in (SEAT, SEAT, MULTIPLE, None, PAIR, SEAT, PAIR, MULTIPLE):
            self.assertEqual(self.send(obs), "APPROACH")
            self.assertEqual(self.claw, CLAW_OPEN_US)
            self.stop_check()
        self.seq += 1
        for obs, phase in ((PAIR, "APPROACH"), (MULTIPLE, "APPROACH"), (PAIR, "SEPARATE")):
            self.assertEqual(self.send(obs), phase)
            self.stop_check()
        self.finish_multi_push()

    def test_pair_opponent_stops_approach(self):
        self.start()
        self.enter_guide()
        self.assertEqual(self.send((1, 0, 0, 0, m.WAIT | m.MULTI | m.OPPONENT, 0)), "RELOCATE")
        self.stop_check()

    def test_cluster_then_brief_single_lock_does_not_restart_same_approach(self):
        cluster = self.cluster_start()
        self.cluster_finish(cluster)
        self.assertEqual(self.send(FAR), "APPROACH")
        for i in range(90):
            if self.send(LOST if i % 5 == 0 else None, ms=20) == "RELOCATE":
                break
        self.assertEqual(self.step, "RELOCATE")
        self.stop_check()
        self.recover_to_search(2200)
        self.assertEqual(self.send(FAR), "APPROACH")
        self.until(LOST, "RETRY", limit=20)

    def test_multi_during_probe_brakes_before_opening(self):
        self.probe()
        for obs in (MULTIPLE, None, PAIR):
            self.assertEqual(self.send(obs), "PROBE")
            self.stop_check()
            self.assertEqual(self.claw, self.push_claw)
        self.send(SEAT)
        self.assertGreater(self.v, 0)
        for obs in (PAIR, MULTIPLE):
            self.assertEqual(self.send(obs, ms=160), "PROBE")
            self.stop_check()
        self.assertEqual(self.send(MULTIPLE), "SEPARATE")
        self.finish_multi_push()

    def finish_multi_push(self, offset=80, inspect=EMPTY):
        self.stop_check()
        self.assertEqual(self.claw, CLAW_OPEN_US)
        for _ in range(12):
            self.send(MULTIPLE)
            if self.v:
                break
        self.assertEqual((self.v, self.actual_claw), (-22, CLAW_OPEN_US))
        self.send(MULTIPLE, delta=-59)
        self.assertEqual(self.v, -22)
        self.send(MULTIPLE, delta=-1, yaw=220)
        self.stop_check()
        self.send(MULTIPLE)
        goal = 220 + offset
        self.assertEqual((self.v, self.heading), (0, goal))
        self.assertGreater(self.w * offset, 0)
        for _ in range(22):
            self.send(MULTIPLE, yaw=goal)
            if self.v:
                break
        self.assertEqual((self.v, self.actual_claw, self.heading), (18, self.cluster_claw, goal))
        self.assertEqual(self.send(MULTIPLE, delta=79), "SEPARATE")
        self.assertEqual(self.send(MULTIPLE, delta=1), "CHECK")
        self.stop_check()
        token = self.session
        for _ in range(12):
            self.send(SEAT)
            self.stop_check()
            if token != self.session:
                break
        self.assertNotEqual(token, self.session)
        self.assertEqual((self.team, self.step, self.actual_claw), (self.check_command, "CHECK", CLAW_OPEN_US))
        if inspect is not None:
            self.until(inspect, "SEARCH" if inspect == EMPTY else "SEAT", limit=3)
            self.stop_check()

    def test_split_front_pair_advances_with_feedback_and_brakes_at_limit(self):
        self.start()
        tracker = m.GreenLock()
        frame = ReplayFrame(Path(__file__).parent / "fixtures/top_pair_2300.jpg")
        for i in range(18):
            obs = m.observe(frame, tracker, "DIRECT", 100*i, operator.sub)
            self.send(obs)
            self.assertEqual(self.step, "SEARCH" if i < 2 else "APPROACH")
            if self.v:
                break
        self.assertEqual((self.v,self.w,self.pitch), (18,-9,LOW_SCAN_US))
        self.send(obs,delta=40)
        self.assertEqual(self.v,18)
        self.send(LOST)
        self.stop_check()
        for _ in range(3):
            self.send(obs)
        self.assertEqual(self.v,18)
        self.send(obs,delta=39)
        self.assertEqual(self.v,18)
        self.assertEqual(self.send(None,delta=1,ms=20),"HOLD")
        self.stop_check()
        self.assertEqual(self.delivered,0)

    def enter_pair_check(self, cmd="b4", team="BLUE"):
        self.start(cmd,team)
        tracker = m.GreenLock()
        frame = ReplayFrame(Path(__file__).parent / "fixtures/front_pair_2200.jpg")
        for i in range(18):
            obs = m.observe(frame, tracker, team, i*100, operator.sub)
            self.send(obs)
            if self.v:
                break
        self.assertEqual((obs[4],self.v,self.pitch),(65,18,2200))
        entering = (1,20,52,35000,m.ENTRY|m.TARGET|m.MULTI,0)
        for state in ("APPROACH","APPROACH","CHECK"):
            self.assertEqual(self.send(entering),state)
            self.stop_check()
        self.assertEqual(self.pitch,2300)
        prev = self.session
        for _ in range(10):
            self.send(entering)
            self.stop_check()
            if self.session != prev:
                break
        self.assertEqual(self.team, self.check_command)

    def test_entry_before_dip(self):
        self.enter_pair_check()
        # K230 2026-12-18, stationary open-guide view after the 24 mm leg.
        for sample in [PENDING, PENDING] + [
                (1,-32,dy,px,3,0) for dy,px in ((69,47820),(67,47749),(67,47874),
                                                (67,47911),(67,47877),(66,47993))]:
            self.send(sample)
            self.stop_check()
        self.assertEqual((self.step, self.claw, self.delivered), ("SEAT", self.push_claw, 0))

    def test_solo_photos_through_closure_probe_and_delivery(self):
        frames = [ReplayFrame(Path(__file__).parent / ("fixtures/solo_"+tag+".jpg"))
                  for tag in ("open","closed","after")]
        for cmd,team,goal in (("4","DIRECT","ALIGN_DELIVERY"),("r4","RED","FIND_ZONE"),
                              ("b4","BLUE","FIND_ZONE")):
            with self.subTest(team=team):
                self.enter_pair_check(cmd,team)
                tracker = m.GreenLock(checking=True)
                def see(index):
                    return m.observe(frames[index], tracker, team, self.elapsed, operator.sub)
                for _ in range(5):
                    self.send(see(0))
                self.assertEqual((self.step, self.claw), ("SEAT", self.push_claw))
                # Both teams must now use closed-frame evidence as DIRECT does.
                for _ in range(10):
                    obs = see(1)
                    self.assertEqual(obs[4],m.TARGET|m.SEATED)
                    self.assertGreater(obs[1],48)
                    self.send(obs)
                    self.stop_check()
                self.assertEqual(self.step,"PROBE")
                self.send(see(1))
                self.assertEqual(self.v,22)
                if team != "DIRECT":
                    # A second left blob overlaps the wider competition ROI.
                    weak = see(2)
                    self.assertEqual(weak[4], m.TARGET)
                    self.send(weak,delta=23)
                    self.stop_check()
                    self.assertEqual((self.step,self.delivered),("PROBE",0))
                    self.send(cmd="0")
                    continue
                self.send(see(2),delta=23)
                self.assertEqual(self.v,22)
                for j in range(3):
                    self.send(see(2),delta=1 if j==0 else 0)
                    self.stop_check()
                self.assertEqual((self.step,self.delivered),(goal,0))
                self.send(cmd="0")

    def test_team_archived_guide_replay(self):
        for cmd,team in (("r4","RED"),("b4","BLUE")):
            with self.subTest(team=team):
                goal="FIND_ZONE"
                self.enter_pair_check(cmd,team)
                tracker=m.GreenLock(checking=True)
                for _ in range(5):
                    self.send(m.observe(ReplayFrame(Path(__file__).parent/"fixtures/solo_open.jpg"),tracker,team,self.elapsed,operator.sub))
                self.assertEqual(self.step,"SEAT")
                # Competition footage was captured with the guide open throughout.
                open_photo = ReplayFrame(Path(__file__).resolve().parents[1] / "vision/samples" /
                                         f"{team.lower()}_green_outside_fence_2300_001" / "03.bmp")
                def open_observation():
                    return m.observe(open_photo, tracker, team, self.elapsed, operator.sub)
                # Reacquire using the actual open guide and the same block through the probe.
                tracker = m.GreenLock(checking=True)
                for _ in range(13):
                    obs = open_observation()
                    self.send(obs)
                    self.assertEqual(self.claw, CLAW_ESCORT_US)
                    if self.step == "PROBE":
                        break
                self.assertEqual(self.step, "PROBE")
                self.send(open_observation())
                self.assertEqual(self.v, 22)
                for delta in (24, 0, 0):
                    self.send(open_observation(), delta=delta)
                    self.stop_check()
                self.assertEqual((self.step, self.delivered), (goal, 0))
                self.send(cmd="0")

    def test_closed_offset_is_not_open_or_weak_permission(self):
        self.start("4", "DIRECT")
        self.enter_guide()
        shifted = (1,60,87,47000,m.TARGET|m.SEATED,0)
        for _ in range(4):
            self.assertEqual(self.send(shifted),"APPROACH")
        self.until(SEAT,"SEAT")
        for bad in ((1,-60,87,47000,3,0),(1,73,87,47000,3,0),
                    (1,60,87,6000,3,0),(1,60,87,47000,1,0)):
            for _ in range(3):
                self.assertEqual(self.send(bad),"SEAT")
                self.stop_check()
        self.until(shifted,"PROBE")
        for obs in ((1,60,87,47000,1,0),MULTIPLE):
            self.send(obs)
            self.stop_check()

    def test_official_pair_to_first_delivery(self):
        for cmd, team in (("r4", "RED"), ("b4", "BLUE")):
            with self.subTest(team=team):
                self.start(cmd, team)
                self.enter_guide()
                self.until(MULTIPLE, "SEPARATE", limit=3)
                self.finish_multi_push()
                self.assertEqual(self.team, team)
                self.release(start=False)
                self.finish_first_bay()
                self.assertEqual(self.delivered, 1)
                self.send(cmd="0")

    def test_pair_recheck_single_without_search(self):
        self.start()
        self.enter_guide()
        self.until(PAIR, "SEPARATE")
        self.finish_multi_push(inspect=SEAT)
        self.until(SEAT, "PROBE")
        self.assertEqual(self.delivered, 0)

    def test_pair_link_loss_and_opponent_abort(self):
        for obs in (None, OPPONENT):
            self.start()
            self.enter_guide()
            self.until(PAIR, "SEPARATE")
            self.send(PAIR)
            self.assertLess(self.v, 0)
            self.assertEqual(self.send(obs, ms=320), "HOLD")
            self.stop_check()
            self.send(cmd="0")

    def test_official_occupied_bay_blocks_release(self):
        self.escort()
        self.until((0, 0, 0, 0, m.ZONE, 0), "HOLD", limit=4)
        self.assertEqual((self.claw, self.delivered), (CLAW_ESCORT_US, 0))
        self.stop_check()

    def test_pair_turn_settles_at_160ms_and_translation_expires(self):
        self.start()
        self.enter_guide()
        self.until(PAIR, "SEPARATE")
        self.send(PAIR, delta=-60, yaw=0)
        for i in range(8):
            self.send(PAIR if not i else None, ms=20, yaw=80)
        self.assertEqual(self.claw, self.cluster_claw)
        for _ in range(8):
            self.send(EMPTY)
            self.stop_check()
        self.send(PAIR)
        self.assertEqual(self.v, 18)
        self.send(LOST)
        self.stop_check()
        self.send(PAIR)
        self.assertEqual(self.v, 18)
        self.send(ms=140)
        self.stop_check()
        self.assertEqual(self.step, "SEPARATE")

    def cluster_enter(self):
        cluster = (0, 20, 0, 4000, m.CLUSTER, 0)
        for obs in (cluster, EMPTY, cluster, cluster):
            self.assertNotEqual(self.send(obs), "BREAK_CLUSTER")
        self.assertEqual(self.send(cluster), "BREAK_CLUSTER")
        self.assertEqual(self.claw, self.cluster_claw)
        return cluster

    def cluster_start(self, cmd="b4", team="BLUE"):
        self.start(cmd, team)
        return self.cluster_enter()

    def cluster_finish(self, cluster):
        while self.actual_claw != self.cluster_claw:
            self.send(cluster, ms=20)
        self.assertEqual(self.step, "BREAK_CLUSTER")
        # dy=23 is inside the shared 24 px tracking deadband.
        if self.actual_pitch < 2050:
            self.send((0, 0, 23, 20000, m.CLUSTER, 0))
            self.assertGreater(self.v, 0)
            self.assertEqual(self.w, 0)
            for _ in range(40):
                self.send((0, 0, 40, 20000, m.CLUSTER, 0))
                self.assertEqual(self.step, "BREAK_CLUSTER")
                if self.actual_pitch >= 2050:
                    break
                self.assertGreater(self.pitch, self.actual_pitch)
                self.assertGreater(self.v, 0)
                self.assertEqual(self.w, 0)
                if self.actual_pitch >= 1980:
                    self.assertEqual(self.v, 22)
        else:
            self.send((0, 0, 23, 20000, m.CLUSTER, 0))
        self.assertGreaterEqual(self.actual_pitch, 2050)
        self.stop_check()
        self.assertEqual(self.claw, self.cluster_claw)
        self.send(EMPTY, delta=359)
        self.assertEqual(self.v, 52)
        old_session = self.session
        self.assertEqual(self.send(EMPTY, delta=1), "SEARCH")
        self.stop_check()
        self.assertEqual((self.pitch, self.claw), (2200, CLAW_OPEN_US))
        self.assertNotEqual(self.session, old_session)
        for _ in range(40):
            self.assertEqual(self.send(EMPTY, ms=20), "SEARCH")
            self.assertEqual((self.v, self.pitch), (0, 2200))
            if self.w:
                break
        self.assertEqual((self.actual_pitch, self.actual_claw, abs(self.w)), (2200, CLAW_OPEN_US, 38))

    def test_cluster_break_full_flow_then_single_delivery(self):
        cluster = self.cluster_start()
        while self.actual_claw != self.cluster_claw:
            self.send(cluster, ms=20)
        self.send(cluster)
        self.assertGreater(self.v, 0)
        # Verify 20 ms ticks between 100 ms frames do not falsely stop or lose the cluster.
        self.send(None, ms=20)
        self.assertGreater(self.v, 0)
        self.cluster_finish(cluster)
        self.release(start=False)
        self.finish_first_bay()
        self.assertEqual(self.delivered, 1)

    def test_cluster_approach_preempts_to_single_via_open_claw_search(self):
        cluster = self.cluster_start("4", "DIRECT")
        while self.actual_claw != self.cluster_claw:
            self.send(cluster, ms=20)
        old = self.session
        # Valid single-block MV_TARGET (track=1) preempts cluster approach via SEARCH + open claw + new session.
        for obs in (LARGE, None, LARGE, cluster, LARGE, LARGE):
            self.assertEqual(self.send(obs), "BREAK_CLUSTER")
            self.assertEqual(self.claw, CLUSTER_CLAW_US)
        self.send(LARGE)
        self.assertEqual(self.step, "SEARCH")
        self.assertEqual(self.claw, CLAW_OPEN_US)
        self.assertNotEqual(self.session, old)
        self.stop_check()
        # While claw is still opening, MV_TARGET must NOT jump straight into APPROACH.
        self.send(LARGE, ms=20)
        self.assertEqual(self.step, "SEARCH")
        self.stop_check()
        while self.actual_claw != CLAW_OPEN_US or self.actual_pitch != self.pitch:
            self.send(EMPTY, ms=20)
        self.assertEqual(self.send(LARGE), "APPROACH")

    def test_cluster_fallback_precedes_gimbal_wait(self):
        self.cluster_start()
        for _ in range(100):
            self.send((0, 0, 80, 40000, m.CLUSTER, 0), ms=40)
            self.assertEqual(self.step, "BREAK_CLUSTER")
            self.stop_check()
            if self.actual_pitch >= 1950:
                break
        self.assertTrue(1950 <= self.actual_pitch < 2050)
        self.send(EMPTY)
        self.assertEqual(self.v, 52)

    def test_cluster_loss_and_reclassified_single_never_start_blind_nudge(self):
        for pitch, observation, expected, limit in (
                (1810, EMPTY, "RELOCATE", 16), (1820, EMPTY, "RELOCATE", 16),
                (1920, FAR, "SEARCH", 3)):
            with self.subTest(pitch=pitch):
                cluster = self.cluster_start("4", "DIRECT")
                while self.actual_claw != self.cluster_claw:
                    self.send(cluster, ms=20)
                for _ in range((pitch - CENTER_US) // 10):
                    self.send((0, 0, 40, 20000, m.CLUSTER, 0))
                for _ in range(limit - 1):
                    self.assertEqual(self.send(observation), "BREAK_CLUSTER")
                    self.stop_check()
                self.assertEqual(self.send(observation), expected)
                self.stop_check()
                self.send(cmd="0")

    def test_cluster_edge_loss_does_not_count_camera_outage(self):
        cluster = self.cluster_start("4", "DIRECT")
        while self.actual_claw != self.cluster_claw:
            self.send(cluster, ms=20)
        for _ in range(12):
            self.send((0, 0, 40, 20000, m.CLUSTER, 0))
        self.send(EMPTY)
        self.assertEqual(self.actual_pitch, 1820)
        for _ in range(4):
            self.send(ms=400)
            self.stop_check()
        for _ in range(4):
            self.assertEqual(self.send(EMPTY), "BREAK_CLUSTER")
            self.stop_check()
        self.send(cluster)
        self.assertEqual(self.v, 60)

    def test_cluster_continuous_loss_relocates(self):
        cluster = self.cluster_start()
        while self.actual_claw != self.cluster_claw:
            self.send(cluster, ms=20)
        self.send(EMPTY)
        for _ in range(14):
            self.assertEqual(self.send(EMPTY), "BREAK_CLUSTER")
        self.assertEqual(self.send(EMPTY), "RELOCATE")

    def test_same_cluster_straight_ahead_after_nudge_changes_view(self):
        cluster = self.cluster_start()
        self.cluster_finish(cluster)
        for _ in range(2):
            self.assertEqual(self.send(cluster), "SEARCH")
            self.stop_check()
        self.assertEqual(self.send(cluster), "RELOCATE")
        self.stop_check()

    def test_multi_push_limit_survives_transient_locks(self):
        self.start("4", "DIRECT")
        for attempt in range(3):
            self.enter_guide()
            if attempt == 2:
                self.until(PAIR, "RELOCATE", limit=3)
                self.stop_check()
            else:
                self.until(PAIR, "SEPARATE", limit=3)
                self.finish_multi_push(offset=80 if attempt == 0 else -80)

    def test_cluster_break_limit_relocates(self):
        cluster = self.cluster_start()
        self.cluster_finish(cluster)
        for i in range(5):
            self.send(EMPTY, yaw=300 * (i + 1))
            cluster = self.cluster_enter()
            self.cluster_finish(cluster)
        self.send(EMPTY, yaw=2100)
        self.assertNotEqual(self.send(cluster), "BREAK_CLUSTER")
        self.assertNotEqual(self.send(cluster), "BREAK_CLUSTER")
        self.assertEqual(self.send(cluster), "RELOCATE")

    def test_cluster_break_aborts_on_opponent(self):
        self.cluster_start()
        self.assertEqual(self.send((0, 20, 0, 4000, m.CLUSTER | m.OPPONENT, 0)), "RELOCATE")

    def test_hold_recheck_160_ms_frames_and_no_link_deadline(self):
        self.start("4", "DIRECT")
        self.expire_near_lock()
        for _ in range(14):
            self.assertEqual(self.send(LOST, ms=160), "HOLD")
            self.assertTrue(self.hold_recheck)
            self.assertTrue(self.hold_reason)
            self.stop_check()
        self.assertEqual(self.send(LOST, ms=160), "RETRY")
        self.stop_check()
        self.send(cmd="0")
        self.start("4", "DIRECT")
        self.expire_near_lock()
        for _ in range(15):
            self.assertEqual(self.send(ms=400), "HOLD")
            self.stop_check()
        for _ in range(25):
            self.assertEqual(self.send(SEAT), "HOLD")
            self.stop_check()

    def test_release_and_verify_reject_multi_and_forget_previous_evidence(self):
        self.start("4", "DIRECT")
        self.direct_push()
        self.assertEqual(self.send(SEAT, delta=900), "RELEASE")
        for _ in range(8):
            self.send(SEAT)
        self.assertLess(self.v, 0)
        ambiguous = (1, 0, 65, 5100, m.TARGET | m.MULTI, 0)
        self.assertEqual(self.send(ambiguous, delta=-80), "RELEASE")
        self.stop_check()
        self.assertEqual(self.send(RELEASED), "VERIFY")
        for obs in (RELEASED,) * 4 + (ambiguous,) * 3 + (RELEASED, RELEASED):
            self.assertEqual(self.send(obs), "VERIFY")
            self.assertEqual(self.delivered, 0)
            self.stop_check()
        self.assertEqual(self.send(RELEASED), "TURN_AWAY")
        self.assertEqual(self.delivered, 1)

    def test_repeated_encoder_fault_latches_even_after_unstick(self):
        for finish in (False, True):
            self.start("4", "DIRECT")
            self.assertEqual(self.send(EMPTY, cmd="!"), "UNSTICK")
            self.assertEqual(self.fault, -1)
            if finish:
                self.recover_to_search()
                for _ in range(25):
                    self.send(EMPTY)
            self.assertEqual(self.send(EMPTY, cmd="!"), "HOLD")
            for _ in range(65):
                self.assertEqual(self.send(EMPTY), "HOLD")
                self.assertEqual(self.fault, 0)  # M1, zero-based
                self.stop_check()
            self.send(cmd="0")
            self.assertEqual(self.fault, -1)

    def test_imu_disconnect_during_alignment(self):
        self.start("4", "DIRECT")
        self.align()
        self.assertEqual(self.send(SEAT, yaw=140), "ALIGN_DELIVERY")
        self.assertNotEqual(self.w, 0)
        self.assertEqual(self.send(SEAT, cmd="NO_IMU"), "HOLD")
        self.stop_check()

    def test_imu_disconnect_during_escort(self):
        self.start("4", "DIRECT")
        self.direct_push()
        self.assertEqual(self.send(SEAT, cmd="NO_IMU"), "HOLD")
        self.stop_check()

    def test_imu_disconnect_during_turn(self):
        self.start("4", "DIRECT")
        self.direct_push()
        self.direct_release(900)
        self.direct_done()
        self.send(EMPTY, yaw=600)
        self.assertGreater(self.w, 0)
        self.assertEqual(self.send(EMPTY, cmd="NO_IMU"), "HOLD")
        for _ in range(75):
            self.assertEqual(self.send(EMPTY), "HOLD")
            self.stop_check()

    def test_stalled_probe(self):
        self.probe()
        self.until(SEAT, "HOLD", limit=28)
        self.stop_check()

    def test_bay_loss_cannot_trigger_crossing(self):
        self.escort()
        self.send(BAY_NEAR)
        self.send(BAY_NEAR)
        self.send(EMPTY)
        self.stop_check()
        self.send(BAY_NEAR)
        self.stop_check()
        self.until(EMPTY, "HOLD", limit=4)
        self.assertEqual((self.claw, self.delivered), (CLAW_ESCORT_US, 0))

    def test_hazard_stops_official_bay_approach(self):
        self.escort()
        self.until(BAY_CLEAR, "ESCORT")
        self.send(BAY_CLEAR)
        self.assertGreater(self.v, 0)
        hazard = (0, 0, 0, 0, m.HAZARD, 0)
        for _ in range(6):
            self.assertEqual(self.send(hazard), "HOLD")
            self.stop_check()
            self.assertEqual((self.claw, self.delivered), (CLAW_ESCORT_US, 0))

    def test_no_delivery_if_block_follows(self):
        self.release()
        self.until(IN, "HOLD", limit=75)
        self.assertEqual(self.delivered, 0)
        self.stop_check()

    def test_shopb_drop_operator_conflict_and_stop(self):
        self.start()
        self.enter_guide()
        self.until(SEAT, "SEAT", limit=3)
        for _ in range(3):
            self.send(SEAT,cmd="ouhdg2")
            self.assertEqual((self.claw,self.pitch,self.mode),(CLAW_ESCORT_US,GUIDE_US,"MISSION"))
            self.stop_check()
        self.send(ms=340)
        self.stop_check()
        self.send(cmd="0",ms=20)
        self.assertEqual((self.claw,self.pitch,self.mode),(CLAW_OPEN_US,CENTER_US,"IDLE"))
        for _ in range(80):
            self.send(ms=20)
            self.stop_check()
        self.assertEqual((self.actual_claw,self.actual_pitch),(CLAW_OPEN_US,CENTER_US))

    def test_shopb_side_target_must_stabilize(self):
        self.probe()
        self.send(SEAT,delta=24)
        self.until(SEAT,"FIND_ZONE")
        for _ in range(20):
            self.send(ZONE_ONLY)
            if self.pitch == GUIDE_US:
                break
        self.wait_for_guide()
        for dx, step in ((179, "FIND_ZONE"), (-179, "FIND_ZONE"),
                         (179, "FIND_ZONE"), (179, "FIND_ZONE"), (179, "ESCORT")):
            self.assertEqual(self.send((1, dx, 165, 29549, 3, 0)), step)
            self.stop_check()

    def test_shopb_ambiguous_after_turn_keeps_guard_down(self):
        self.probe()
        self.send(SEAT,delta=24)
        self.until(SEAT,"FIND_ZONE")
        for _ in range(20):
            self.send(ZONE_ONLY)
            if self.pitch == GUIDE_US:
                break
        self.wait_for_guide()
        for _ in range(20):
            self.send(LOST)
            self.stop_check()
            self.assertEqual(self.claw,CLAW_ESCORT_US)
        self.assertEqual(self.step,"HOLD")

    def test_shopb_zone_full_sweep_brakes(self):
        self.probe()
        self.send(SEAT,delta=24)
        self.until(SEAT,"FIND_ZONE")
        self.assertEqual(self.send(LOST,yaw=3600),"HOLD")
        self.stop_check()

    def test_shopb_second_warning_brakes(self):
        self.start()
        self.send(OPPONENT)
        self.recover_to_search()
        self.assertEqual(self.send(OPPONENT),"HOLD")
        self.assertFalse(self.hold_recheck)
        self.assertIn("repeated opponent", self.hold_reason)
        self.stop_check()

    def test_complete_and_stop(self):
        for cmd, team in (("r4", "RED"), ("b4", "BLUE")):
            with self.subTest(team=team):
                self.start(cmd, team)
                self.release(start=False)
                self.finish_first_bay()
                self.assertEqual((self.delivered, self.claw, self.pitch), (1, CLAW_OPEN_US, CENTER_US))
                self.send(cmd="0")

    def finish_first_bay(self):
        # The camera continues to report its previous view until the command arrives.
        self.assertEqual(self.pitch, GUIDE_US)
        for _ in range(15):
            self.assertEqual(self.send(BAY_VISIBLE, view="ZONE"), "VERIFY")
            if self.bay_command == "EMPTY":
                break
        self.assertEqual(self.bay_command, "EMPTY")
        for _ in range(8):
            self.send(BAY_EMPTY, view="EMPTY")
            if self.pitch == MID_US:
                break
        self.assertEqual(self.pitch, MID_US)
        for _ in range(15):
            self.assertEqual(self.send(BAY_EMPTY, view="EMPTY"), "VERIFY")
            if self.bay_command == "DROP":
                break
        self.assertEqual(self.bay_command, "DROP")
        self.until(BAY_DROPPED, "DONE")
        self.stop_check()

    def test_bay_retries_view_request_and_ignores_wrong_view(self):
        self.release()
        commands = 0
        for _ in range(22):
            self.assertEqual(self.send(BAY_VISIBLE, view="ZONE"), "VERIFY")
            self.stop_check()
            commands += self.bay_command == "EMPTY"
        self.assertGreaterEqual(commands, 2)
        self.assertEqual(self.delivered, 0)
        self.assertEqual(self.pitch, GUIDE_US)
        for _ in range(15):
            self.assertEqual(self.send(BAY_EMPTY, view="EMPTY"), "VERIFY")
            if self.bay_command == "DROP":
                break
        self.assertEqual(self.bay_command, "DROP")
        self.until(BAY_DROPPED, "DONE")
        self.stop_check()
        self.assertEqual(self.delivered, 1)

    def test_bay_cross_and_backoff_complete_after_zone_leaves_frame(self):
        self.escort()
        for _ in range(3):
            self.send(BAY_NEAR)
        self.wait_guard_up()
        self.assertEqual(self.send(EMPTY, view="ZONE"), "ESCORT")
        self.assertEqual(self.v, 22)
        self.assertEqual(self.send(EMPTY, view="ZONE", delta=84), "ESCORT")
        self.assertEqual(self.send(EMPTY, view="ZONE", delta=1), "RELEASE")
        for _ in range(7):
            self.send(EMPTY, view="ZONE")
        self.assertEqual(self.v, -22)
        self.assertEqual(self.send(EMPTY, view="ZONE", delta=-150), "VERIFY")
        self.stop_check()

    def test_bay_travel_pauses_on_late_frame_then_resumes(self):
        self.escort()
        for _ in range(3):
            self.send(BAY_NEAR)
        self.wait_guard_up()
        self.assertEqual(self.send(EMPTY, view="ZONE"), "ESCORT")
        self.assertEqual(self.v, 22)
        self.assertEqual(self.send(ms=140), "ESCORT")
        self.stop_check()
        self.assertEqual(self.send(EMPTY, view="ZONE", ms=20), "ESCORT")
        self.assertEqual(self.v, 22)
        self.assertEqual(self.send(EMPTY, view="ZONE", delta=85), "RELEASE")
        for _ in range(7):
            self.send(EMPTY, view="ZONE")
        self.assertEqual(self.v, -22)
        self.assertEqual(self.send(ms=160), "RELEASE")
        self.stop_check()
        self.assertEqual(self.send(EMPTY, view="ZONE", ms=20), "RELEASE")
        self.assertEqual(self.v, -22)
        self.assertEqual(self.send(ms=300), "RELEASE")
        self.stop_check()
        self.assertEqual(self.send(ms=20), "HOLD")
        self.assertEqual(self.send(EMPTY, view="ZONE"), "HOLD")
        self.stop_check()

    def test_bay_travel_stops_on_wrong_view_or_warning(self):
        hazard = (0, 0, 0, 0, m.HAZARD, 0)
        for observation, view in ((EMPTY, "EMPTY"), (hazard, "ZONE"), (OPPONENT, "ZONE")):
            with self.subTest(observation=observation, view=view):
                self.escort()
                for _ in range(3):
                    self.send(BAY_NEAR)
                self.wait_guard_up()
                self.assertEqual(self.send(EMPTY, view="ZONE"), "ESCORT")
                self.assertEqual(self.v, 22)
                self.assertEqual(self.send(observation, view=view), "HOLD")
                self.stop_check()
                self.send(cmd="0")

    def test_camera_to_controller(self):
        for cmd, team in (("KEY1", "DIRECT"), ("r4", "RED"), ("b4", "BLUE")):
            with self.subTest(team=team):
                self.start(cmd, team)
                self.replay_field(team)
                self.send(cmd="0")

    def replay_field(self, team):
        # Use observe() and the real wire protocol for the whole trip.
        tracker = m.GreenLock()
        field = Field(team, (245, 225, 150, 150))
        field.bays = []

        def advance(phase, delta=0, limit=20):
            for i in range(limit):
                obs = m.observe(field, tracker, self.team, self.seq * 100, operator.sub)
                step = self.send(obs, delta=delta if i == 0 else 0)
                if self.gaze:
                    tracker.set_gaze(self.gaze == "LOOK")
                    if self.gaze == "GUIDE" and step == "APPROACH":
                        field.block = Blob(245, 250, 150, 150)
                    elif self.gaze == "LOOK" and step == "FIND_ZONE":
                        field.block = Blob(275, 280, 90, 90)
                    elif self.gaze == "GUIDE" and step == "FIND_ZONE":
                        field.block = Blob(245, 250, 150, 150)
                if step == phase:
                    return
            self.fail(f"Expected {phase}, got {self.step}, last packet {obs}")

        # dy=60 adds 15 us/frame until the near-mouth size gate is met.
        advance("PROBE", limit=72)
        advance("PROBE")
        if team == "DIRECT":
            advance("ALIGN_DELIVERY", delta=24)
            advance("ESCORT")
            advance("ESCORT", delta=375)
            self.assertEqual((self.heading, self.v), (0, 42))
            advance("ESCORT", delta=524)
            advance("RELEASE", delta=1)
        else:
            advance("FIND_ZONE", delta=24)
            field.bays = [Blob(225, 211, 190, 188), Blob(431, 211, 190, 188)]
            # 700 us up, three floor frames, 700 us down, 160 ms settle,
            # then reacquire and confirm on three distinct seat observations.
            advance("ESCORT", limit=32)
            self.assertEqual(self.pitch, MID_US)
            self.assertEqual(self.delivered, 0)
            self.stop_check()
            return
        for _ in range(10):
            advance("RELEASE")
        self.assertLess(self.v, 0)
        field.block = Blob(260, 243, 120, 120) if team == "DIRECT" else Blob(284, 267, 72, 72)
        advance("VERIFY", delta=-80 if team == "DIRECT" else -45)
        advance("TURN_AWAY")
        self.stop_check()


if __name__ == "__main__":
    unittest.main()
