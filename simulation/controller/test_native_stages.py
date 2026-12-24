"""Run with python -m unittest test_native_stages; no MuJoCo or recorded files needed."""
import csv
import json
from pathlib import Path
import tempfile
import unittest

import native_stages as stages


COLUMNS = "秒 状态 俯仰us 俯角 flags dx dy v w 送达 框角".split()


def frame(i, step, flags=0, dx=0, dy=0, v=0, w=0, pitch=2200):
    values = (i / 10, step, pitch, 32, flags, dx, dy, v, w, int(step == "DONE"), 0)
    return dict(zip(COLUMNS, map(str, values)))


def write_csv(path, fields, rows):
    with path.open("w", encoding="utf-8-sig", newline="") as stream:
        writer = csv.DictWriter(stream, fields)
        writer.writeheader()
        writer.writerows(rows)


class StagesTest(unittest.TestCase):
    def test_handoff_needs_a_settled_measurement_and_controller_acceptance(self):
        far = stages.PICK | stages.TARGET
        near = far | stages.PICK_NEAR
        rows = [frame(0, "APPROACH", far, 0, 200, pitch=1700),
                frame(1, "APPROACH", far, 0, 260, pitch=1780),
                frame(2, "APPROACH", far, 0, 390)]
        self.assertEqual(stages.analyse(rows)["resumed"], 0)
        rejected = stages.analyse(rows + [frame(3, "RELOCATE", near, 52, 289)])
        self.assertEqual((rejected["switches"], rejected["resumed"]), (1,0))
        self.assertNotIn("DRIVE", rejected)
        rows += [frame(3, "APPROACH", near, 0, 195, v=45),
                 frame(4, "APPROACH", near, 0, 180, v=45)]
        ok = stages.analyse(rows)
        self.assertEqual((ok["switches"], ok["resumed"], ok["DRIVE"]), (1,1,0.3))

    def test_pick_outside_approach_and_final_confirmation(self):
        near = stages.PICK | stages.PICK_NEAR | stages.TARGET
        rows = [frame(0, "SEARCH"), frame(1, "RELOCATE", near, 0, 90)]
        self.assertEqual(stages.analyse(rows)["PICK"], 0.1)
        self.assertNotIn("NEAR", stages.analyse(rows))
        rows += [frame(2, "APPROACH", near, 26, 84),
                 frame(3, "APPROACH", near, 25, 120, w=9),
                 frame(4, "SEAT", near, -25, 120),
                 frame(5, "SEAT", near, 0, 84)]
        result = stages.analyse(rows)
        self.assertEqual((result["APPROACH"], result["NEAR"], result["ALIGNED"]), (0.2, 0.3, 0.4))
        self.assertEqual(result["SEAT"], result["ALIGNED"])

    def test_wrong_pitch_stale_measurement_and_distance_limits(self):
        near = stages.PICK | stages.PICK_NEAR | stages.TARGET
        rows = [frame(0, "SEARCH", pitch=1700), frame(1, "APPROACH", near, 0, 84),
                frame(2, "APPROACH", stages.PICK | stages.TARGET, 0, 84),
                frame(3, "APPROACH", near, 0, 121), frame(4, "APPROACH", near, 0, -5),
                frame(5, "SEAT"), frame(6, "SEAT", near, 0, 84)]
        self.assertNotIn("NEAR", stages.analyse(rows))
        rows[3]["秒"] = "0.2"
        with self.assertRaisesRegex(ValueError, "时间不连续"):
            stages.analyse(rows)

    def test_only_relocations_after_last_cut_count(self):
        steps = "BREAK_CLUSTER SEARCH RELOCATE BREAK_CLUSTER BREAK_CLUSTER SEARCH RELOCATE RELOCATE SEARCH RELOCATE"
        rows = [frame(i, s, stages.SCATTER, dy=(-1)**i * i) for i, s in enumerate(steps.split())]
        result = stages.analyse(rows)
        self.assertEqual((result["cuts"], result["cut_s"]), (2, 0.3))
        self.assertEqual(result["scatter_repeats"], 1)
        self.assertEqual((result["scatter_moves"], result["scatter_first_mm"],
                          result["scatter_last_mm"]), (2, 10, 16))

    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.folder = Path(tmp.name)
        self.index = self.folder / "native.csv"
        self.key = next(iter(stages.CASES))

    def manifest_rows(self):
        return [dict(case=k, grid=g, offset_mm=x, yaw_deg=a, friction=mu, time_s=0.8,
                     final="DONE", reason="", **{"pass": "True"})
                for k, (g, x, a, mu) in stages.CASES.items()]

    def test_matrix_missing_duplicate_and_wrong_parameters(self):
        index = self.manifest_rows()
        bad = dict(index[-1], friction=0.5)
        for tail, cause in [([], "缺少"), ([index[0]], "重复"), ([bad], "参数")]:
            with self.subTest(cause=cause):
                write_csv(self.index, index[0], index[:-1] + tail)
                with self.assertRaisesRegex(ValueError, cause):
                    stages.load(self.folder)

    def test_referee_recomputed_and_each_case_counted_once(self):
        index = self.manifest_rows()
        write_csv(self.index, index[0], index)
        rows = [frame(i, s) for i, s in enumerate(("APPROACH", *stages.STAGES))]
        for key, (g, x, a, mu) in stages.CASES.items():
            write_csv(self.folder / f"闭环{key}.csv", COLUMNS, rows)
            data = dict(key=key, grid=g, off=x, yaw0=a, fr=mu, count=20, visual=None,
                        final="DONE", last_step="DONE", reason="", t=0.8, reported=1, delivery=[3],
                        audit=[[s, [3], 0] for s in stages.STAGES[1:]], max_closed=1,
                        contact=False, opponent=False, blue_clearance=500)
            (self.folder / f"{key}.json").write_text(json.dumps(data), encoding="utf-8")
        results = stages.load(self.folder)
        self.assertEqual(len(results), 108)
        self.assertEqual(results[0]["APPROACH"], 0)
        self.assertTrue(all(r["passed"] for r in results))
        self.assertIn("108/108", stages.report(results))
        output = self.folder / "details.csv"
        stages.save(results, output)
        with output.open(encoding="utf-8-sig") as src:
            self.assertEqual(len(list(csv.DictReader(src))), 108)
        audit = self.folder / f"{self.key}.json"
        data = json.loads(audit.read_text(encoding="utf-8"))
        data["contact"] = ["tire1", "rail"]
        audit.write_text(json.dumps(data), encoding="utf-8")
        with self.assertRaisesRegex(ValueError, "referee.passed"):
            stages.load(self.folder)
        index[0]["pass"] = "False"
        write_csv(self.index, index[0], index)
        result = stages.load(self.folder)[0]
        self.assertEqual(result["missed"], "PASS")
        self.assertFalse(result["passed"])


if __name__ == "__main__":
    unittest.main()
