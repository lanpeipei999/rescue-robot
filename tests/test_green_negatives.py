"""Approximate CanMV blob detection on archived RGB565 negatives, on the host."""
from pathlib import Path
import sys
import unittest
from unittest.mock import Mock, patch

try:
    import cv2
    import numpy as np
except ImportError:
    cv2 = None

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "embedded" / "k230"))
try:
    import k230_green_mission as mission
finally:
    sys.path.pop(0)

GROUPS = ("background_002", "shadow_001", "silver_background_002", "light_blue_distractor_001")
POSITIVE = ("01_mid_dual_with_orange.jpg", "02_close_overhead_glare.jpg")


class Blob:
    def __init__(self, stats):
        self.stats = tuple(map(int, stats))

    def rect(self):
        return self.stats[:4]

    def pixels(self):
        return self.stats[4]

    def cx(self):
        return mission.center(self.rect())[0]

    def cy(self):
        return mission.center(self.rect())[1]


class ReplayFrame:
    def __init__(self, path):
        data = np.frombuffer(path.read_bytes(), dtype=np.uint8)
        bgr = cv2.imdecode(data, cv2.IMREAD_COLOR)
        if bgr is None or bgr.shape[:2] not in ((960, 1280), (480, 640)):
            raise ValueError(f"Bad capture: {path}")
        bgr = cv2.resize(bgr, (mission.WIDTH, mission.HEIGHT), interpolation=cv2.INTER_AREA)
        # Quantize to RGB565, then expand channels by repeating the upper bits.
        shift = np.array([3, 2, 3], dtype=np.uint8)
        packed = (bgr >> shift) << shift
        self.bgr = packed | (packed >> (8 - shift))
        self.lab = cv2.cvtColor(self.bgr, cv2.COLOR_BGR2LAB)

    def get_pixel(self, x, y):
        return tuple(map(int, self.bgr[y, x, ::-1]))

    def find_blobs(self, thresholds, pixels_threshold, area_threshold, x_stride=1, y_stride=1, roi=None):
        assert x_stride == y_stride == 1
        # CanMV combines threshold ranges before connected components.
        mask = None
        for l0, l1, a0, a1, b0, b1 in thresholds:
            low = (round(l0 * 255 / 100), a0 + 128, b0 + 128)
            high = (round(l1 * 255 / 100), a1 + 128, b1 + 128)
            part = cv2.inRange(self.lab, low, high)
            mask = part if mask is None else cv2.bitwise_or(mask, part)
        x, y, w, h = roi or (0, 0, mission.WIDTH, mission.HEIGHT)
        stats = cv2.connectedComponentsWithStats(mask[y:y+h, x:x+w], connectivity=4)[2]
        stats[:, 0] += x
        stats[:, 1] += y
        blobs = [Blob(s) for s in stats[1:] if s[4] >= pixels_threshold
                 and s[2] * s[3] >= area_threshold]
        self.raw_count = len(blobs)
        return blobs


@unittest.skipIf(cv2 is None, "Install OpenCV and NumPy for offline image replay")
class GreenNegativesTest(unittest.TestCase):
    def field_reports(self, group, team, view, tracker=None):
        tracker = tracker or mission.GreenLock()
        tracker.delivery_view = view
        paths = sorted((ROOT / "vision/samples" / group).glob("*.bmp"))
        self.assertEqual(len(paths), 5, group)
        return [mission.observe(ReplayFrame(path), tracker, team, i * 100, int.__sub__)[4]
                for i, path in enumerate(paths)]

    def test_red_zone_row_requires_a_full_red_span_at_every_sampling_offset(self):
        red, white = (200, 65, 50), (180, 180, 180)
        for start in range(12):
            for width in (24, 25):
                with self.subTest(start=start, width=width):
                    def pixel(x, y):
                        return red if start <= x < start + width else white
                    self.assertEqual(mission.red_zone_row(pixel, 0, 64, 76), width == 25)

    def test_red_zone_switches_at_the_1900_us_reference(self):
        folder = ROOT / "vision/samples" / "红区_1900_距离标定"
        far = ReplayFrame(folder / "codex_red_zone_1900_field_center_20261220_171245917.bmp")
        near = ReplayFrame(folder / "codex_red_zone_1900_frontwheel_65cm_20261220_170336777.bmp")
        search = mission.RedZoneSearch()
        for frame in (near, near, far, near, near):
            dx, front, divider, corner, side = search.update(frame)
            self.assertIsNotNone(dx)
            self.assertFalse(search.precise)
            self.assertIsNone(front)
        _, front, divider, corner, side = search.update(near)
        self.assertTrue(search.precise)
        self.assertIsNotNone(front)
        self.assertIsNotNone(divider)
        self.assertIsNone(corner)
        self.assertEqual(side, "RIGHT")

    def test_red_zone_front_edge_and_side_from_four_2000_us_references(self):
        folder = ROOT / "vision/samples" / "红区_2000_现场判位"
        cases = (
            ("codex_red_zone_2000_20261220_160128602.bmp", "LEFT", None, True, (170, 210)),
            ("codex_red_zone_2000_shift_right_20261220_161431454.bmp", "RIGHT", None, True, (210, 250)),
            ("codex_red_zone_2000_oblique_20261220_162144567.bmp", "LEFT", "LEFT", True, (60, 190)),
            ("codex_red_zone_2000_right_corner_20261220_163042935.bmp", "RIGHT", "RIGHT", False, (160, 260)),
        )
        for filename, expected_side, expected_corner, has_divider, rows in cases:
            with self.subTest(filename=filename):
                frame = ReplayFrame(folder / filename)
                floor = mission.red_zone_rough(frame)
                self.assertIsNotNone(floor)
                front, divider, corner, side = mission.red_zone_geometry(frame, floor)
                self.assertIsNotNone(front)
                self.assertGreater(front[1][0] - front[0][0], 250)
                for _, y in front:
                    self.assertLessEqual(rows[0], y)
                    self.assertLessEqual(y, rows[1])
                self.assertEqual(divider is not None, has_divider)
                self.assertEqual(corner, expected_corner)
                self.assertEqual(side, expected_side)

    def test_formal_map_accepts_bays_and_checks_release(self):
        for group, team, view, flags in (
                ("red_zone_1600_001", "RED", None, mission.ZONE),
                ("blue_zone_1600_003", "BLUE", None, mission.ZONE),
                ("blue_p_1900_001", "BLUE", "ZONE", mission.ZONE | mission.ZONE_CLEAR),
                ("red_green_inside_1900_001", "RED", "DROP", mission.ZONE | mission.DROP_OK),
                ("blue_green_inside_1900_003", "BLUE", "DROP", mission.ZONE | mission.DROP_OK),
                ("red_c_verify_1900_001", "RED", "DROP", mission.ZONE | mission.DROP_OK),
                ("red_c_empty_mouth_2300_001", "RED", "EMPTY", mission.MOUTH_EMPTY),
                ("blue_green_empty_mouth_2300_001", "BLUE", "EMPTY", mission.MOUTH_EMPTY),
                ("red_green_outside_fence_2300_001", "RED", "EMPTY", 0),
                ("blue_green_outside_fence_2300_001", "BLUE", "EMPTY", 0),
        ):
            with self.subTest(group=group):
                self.assertEqual(self.field_reports(group, team, view), [flags] * 5)

    def test_formal_map_crossing_cue_requires_previous_bay_and_a_point(self):
        before = "red_x_before_1900_001"
        self.assertEqual(self.field_reports(before, "RED", "ZONE"), [0] * 5)
        tracker = mission.GreenLock()
        # This archived frame already clips the casualty bay. Supply the
        # last confirmed guide geometry to exercise its tracking gate.
        tracker.zone_box = (32, 117, 485, 151)
        clear = mission.ZONE | mission.ZONE_CLEAR
        self.assertEqual(self.field_reports(before, "RED", "ZONE", tracker), [clear] * 5)
        for group in ("red_x_start_retest_1900_001", "red_x_after_1900_001"):
            self.assertEqual(self.field_reports(group, "RED", "ZONE", tracker),
                             [clear | mission.ZONE_NEAR] * 5)
        # A single missed frame must not permanently drop a tracked clipped bay.
        blank = ReplayFrame(ROOT / "vision/samples" / "red_c_empty_mouth_2300_001" / "01.bmp")
        self.assertEqual(mission.observe(blank, tracker, "RED", 0, int.__sub__)[4], 0)
        self.assertIsNotNone(tracker.zone_box)
        self.assertEqual(self.field_reports(before, "RED", "ZONE", tracker), [clear] * 5)

    def test_formal_open_guide_accepts_offcenter_in_mouth_green(self):
        frame = ReplayFrame(ROOT / "vision/samples" / "green_light_blue_behind_2300_001" / "01.bmp")
        blobs = frame.find_blobs([mission.GREEN], pixels_threshold=13, area_threshold=16)
        cube = max(blobs, key=lambda b: b.pixels())
        self.assertTrue(mission.in_guide(cube, blobs, mouth_roi=mission.OPEN_GUIDE_ROI, open_guide=True))

    def test_formal_map_hazard_refuses_empty_and_zone_clear(self):
        for group in ("light_blue_only_2300_001", "green_light_blue_left_2300_001",
                      "green_light_blue_right_2300_002", "green_light_blue_behind_2300_001",
                      "blue_floor_light_blue_1900_001"):
            with self.subTest(group=group):
                view = "ZONE" if group.startswith("blue_floor") else "EMPTY"
                self.assertEqual(self.field_reports(group, "BLUE", view), [mission.HAZARD] * 5)

    def test_pair_backoff_restart_and_tracking(self):
        near = ReplayFrame(ROOT / "tests/fixtures/touching_light_seam_2300.jpg")
        back = ReplayFrame(ROOT / "tests/fixtures/pair_back17.jpg")
        for frames in ((near, back), (back, back)):
            tracker = mission.GreenLock(checking=True)
            for i, frame in enumerate(frames):
                result = mission.observe(frame, tracker, "DIRECT", i*100, int.__sub__)
                self.assertEqual(result[4], mission.WAIT | mission.MULTI)

    def test_light_seam_at_right_edge(self):
        frame = ReplayFrame(ROOT / "tests" / "fixtures" / "touching_light_seam_2300.jpg")
        tracker = mission.GreenLock(checking=True)
        for t in range(0, 400, 100):
            self.assertEqual(mission.observe(frame, tracker, "DIRECT", t, int.__sub__),
                             (1, 0, 0, 0, mission.WAIT | mission.MULTI, 0))

    def test_touching_green_guide_capture(self):
        frame = ReplayFrame(ROOT / "tests" / "fixtures" / "touching_green_2300.jpg")
        blobs, _ = mission.green_blobs(frame)
        self.assertTrue(mission.dark_seam_pair(frame, blobs))
        tracker = mission.GreenLock(checking=True)
        for t in range(0, 400, 100):
            self.assertEqual(mission.observe(frame, tracker, "DIRECT", t, int.__sub__),
                             (1, 0, 0, 0, mission.WAIT | mission.MULTI, 0))
        tracker.carrying = True
        self.assertTrue(mission.observe(frame, tracker, "DIRECT", 400, int.__sub__)[4] & mission.MULTI)

    def test_distractors(self):
        for group in GROUPS:
            with self.subTest(group=group):
                folder = ROOT / "vision/samples" / group
                files = [folder / f"{i:02d}.bmp" for i in range(1, 6)]
                self.assertTrue(all(path.is_file() for path in files), f"Missing captures in {group}")
                raw_counts = []
                hits = {}
                for path in files:
                    frame = ReplayFrame(path)
                    # Run production thresholds and shape filters up to the lock boundary.
                    tracker = Mock(locked=False, guide_view=False, looking_up=False, expired=False,
                                   delivery_view=None)
                    tracker.update.return_value = None
                    report = mission.observe(frame, tracker, None, 0, None)
                    raw_counts.append(frame.raw_count)
                    self.assertFalse(mission.observe(frame, mission.GreenLock(checking=True),
                                                     "DIRECT", 0, int.__sub__)[4] & mission.MULTI)
                    candidates = tracker.update.call_args.args[0]
                    if candidates:
                        hits[path.name] = [blob.rect() for blob in candidates]
                print(f"{group}: raw {sum(bool(n) for n in raw_counts)}/5 frames, "
                      f"{sum(raw_counts)} boxes, filtered {len(hits)}/5 frames")
                self.assertEqual(hits, {})
                self.assertEqual(report[4] & mission.CLUSTER, 0)

    def test_props_board_is_not_a_cluster(self):
        path = ROOT / "vision/samples" / "overhead_green_001" / "03_props_neg_orange_blue_black.jpg"
        self.assertTrue(path.is_file())
        frame = ReplayFrame(path)
        tracker = mission.GreenLock()
        _, candidates = mission.green_blobs(frame, tracker)
        report = mission.observe(frame, tracker, None, 0, None)
        self.assertFalse([b for b in candidates if b.pixels() >= 800])
        self.assertEqual(report[4] & mission.CLUSTER, 0)

    def test_opening_array_is_cluster_but_safe_floor_filters_it(self):
        path = ROOT / "vision/samples" / "overhead_green_001" / "04_opening_4x2_array.jpg"
        self.assertTrue(path.is_file())
        frame = ReplayFrame(path)
        tracker = mission.GreenLock()
        report = mission.observe(frame, tracker, None, 0, None)
        self.assertEqual(report[0], 0)
        self.assertEqual(report[4], mission.CLUSTER)
        self.assertGreaterEqual(report[3], 8000)

        safe = mission.GreenLock()
        with patch.object(mission, "on_safe_floor", return_value=True), \
                patch.object(mission, "opponent_close", return_value=False), \
                patch.object(mission, "observe_zone", return_value=None):
            self.assertEqual(mission.observe(frame, safe, "RED", 0, None)[4] & mission.CLUSTER, 0)

    def test_positive_single_blocks_never_report_cluster(self):
        folder = ROOT / "vision/samples" / "overhead_green_001"
        for name in POSITIVE:
            path = folder / name
            self.assertTrue(path.is_file())
            frame = ReplayFrame(path)
            tracker = mission.GreenLock()
            self.assertEqual(mission.observe(frame, tracker, None, 0, None)[4] & mission.CLUSTER, 0)

    def test_archived_positive_replay_and_orange_isolation(self):
        folder = ROOT / "vision/samples" / "overhead_green_001"
        paths = [folder / name for name in POSITIVE]
        self.assertTrue(all(path.is_file() for path in paths), "Missing archived positive captures")
        self.assertEqual(mission.GREEN, (15, 100, -70, -14, 4, 56))

        mid = ReplayFrame(paths[0])
        tracker = Mock(locked=False, guide_view=False, looking_up=False, expired=False,
                                   delivery_view=None)
        tracker.update.return_value = None
        _, candidates = mission.green_blobs(mid, tracker)
        greens = [b for b in candidates if b.pixels() >= 8000]
        self.assertEqual(len(greens), 2)
        self.assertFalse(any(b.rect()[0] < 180 and b.rect()[1] < 120 for b in candidates))

        close = ReplayFrame(paths[1])
        _, candidates = mission.green_blobs(close)
        right = [b for b in candidates if b.rect()[0] > 320 and b.rect()[1] < 250
                 and b.pixels() >= 25000 and mission.is_candidate(b)]
        self.assertTrue(right)
        lock = Mock(locked=True, looking_up=False, expired=False, guide_view=False,
                    box=(175, 290, 220, 185))
        _, clipped = mission.green_blobs(close, lock)
        self.assertTrue(any(b.pixels() >= 30000 and mission.clipped_lock(b, lock) for b in clipped))


if __name__ == "__main__":
    unittest.main()
