"""Simulate the locked grid and variations without passing the start pose to the servo."""

from pathlib import Path
import json, sys
from run import run
from referee import passed

CASES = {
    "Center": (0, 0, 0),
    "YawPlus": (0, 0, 1),
    "YawMinus": (0, 0, -1),
    "Left": (-10, 0, 2),
    "Right": (10, 0, -2),
    "Far": (0, 10, 0),
    "Fractional": (2.5, 0, 0.5),
    "DiagonalA": (-5, 5, -1),
    "DiagonalB": (5, -5, 1),
}
PULSES = {"PulseMinus": (312, -4), "PulsePlus": (312, 4)}
CASES.update({name: (0, 0, 0) for name in PULSES})


def check(name):
    dx, dy, yaw = CASES[name]
    key = "Visual" + name
    run(
        key,
        off=60 + dx,
        forward_offset=dy,
        yaw0=yaw,
        wheel_pulse=PULSES.get(name),
        historical=True,
        overlay=False,
        overhead=True,
    )
    d = json.loads(Path("firmware/shopb", key + ".json").read_text())
    return bool(
        d["visual"]
        and (name not in PULSES or d["visual"]["corrections"] > 0)
        and not d["visual"]["lost"]
        and passed(d)
    )


if __name__ == "__main__":
    if not Path("firmware/visual_grid").exists():
        sys.exit("Build with --bench --deep --corner first")
    results = [check(n) for n in (sys.argv[1:] or CASES)]
    sys.exit(0 if all(results) else 1)
