"""Native F407/K230 regression, with no visual replay or host motor commands."""
from itertools import product
from pathlib import Path
import csv
import json
import sys
from concurrent.futures import ProcessPoolExecutor

# Each orientation covers every marginal value. --full crosses all 108.
CASES = [(g, x, a, f) for g in range(4)
         for x, a, f in [(0, 0, .40), (-60, -10, .36), (60, 10, .44),
                         (-60, 10, .44), (60, -10, .36)]]


def simulate(params):
    from run import run
    from referee import passed
    grid, offset, yaw, friction = params
    key = f"Native{grid}_{offset}_{yaw}_{round(friction*100)}"
    run(key, grid=grid, off=offset, yaw0=yaw, fr=friction, overlay=False, record=False)
    src = Path("firmware/shopb")
    d = json.loads((src / (key+".json")).read_text())
    assert d["visual"] is None
    with (src / ("闭环"+key+".csv")).open(encoding="utf-8-sig") as f:
        rows = list(csv.reader(f))[1:]
    def first(step):
        return next((r[0] for r in rows if r[1] == step), "")
    return [key, *params, first("BREAK_CLUSTER"), first("APPROACH"), first("PROBE"),
            d["final"], d["t"], d["delivery"], d["max_closed"], round(d["blue_clearance"],2),
            d["contact"], d["opponent"], d["closed_violation"], passed(d), d["reason"]]


if __name__ == "__main__":
    if not Path("firmware/native_grid").exists() or Path("firmware/visual_grid").exists():
        sys.exit("Run python build.py --native before testing")
    cases = list(product(range(4), (-60,0,60), (-10,0,10), (.36,.4,.44))) if "--full" in sys.argv else CASES
    target = Path("firmware/shopb/native.csv")
    target.parent.mkdir(parents=True,exist_ok=True)
    with target.open("w", encoding="utf-8-sig", newline="") as f, ProcessPoolExecutor(5) as pool:
        out = csv.writer(f)
        out.writerow("case grid offset_mm yaw_deg friction break_s approach_s probe_s final time_s delivery max_closed cyan_margin_mm contact opponent violation pass reason".split())
        count = 0
        for row in pool.map(simulate, cases):
            out.writerow(row)
            f.flush()
            count += int(row[-2])
    print(count, "/", len(cases))
    sys.exit(0 if count == len(cases) else 1)
