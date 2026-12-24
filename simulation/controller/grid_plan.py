"""Shooting search for a measured grid pose. Only the private predictor is sampled.

All distances are mm. The seed comes from the previous nominal bench run.
The actual simulation's cube IDs, chassis state and scoring are unavailable here.
Object numbers below belong to the fixed layout inside the predictor.
"""

import hashlib
import json
from pathlib import Path
import mujoco as mj
from grid_roll import rolls
from grid_model import Predictor, reference, approach
import numpy as np

S = reference()


def clear(p, bias):
    t, path = approach(p, S)
    if bias:
        path[-1] = (32, 32, bias, 0)
        t = p.clone().run(path)
    for a in [0, -1, 1, -2, 2, -3, 3]:
        n, v, w, c = S[4]
        sweep = [(n, v + a, w, 0)] + S[5:11]
        z = t.clone().run(sweep)
        if z.peak >= 0.997:
            continue
        for delta in [0, 1, -1, 2, -2]:
            release = [(75, 0, 55 + delta, 0)] + S[12:17]
            b = z.clone().run(release)
            if b.peak >= 0.997 or b.offset(9)[0] > -260:
                continue
            for turn in [0, 1, -1]:
                route = S[17:19] + [(47, 0, -60 + turn, 0)] + S[20:27]
                f = b.clone().run(route)
                if (
                    f.peak < 0.997
                    and f.offset(3)[0] < -38
                    and abs(f.pose()[1] - 118) < 10
                ):
                    yield f, path + sweep + release + route


def grip(t):
    # Match the pose of the single visible end piece, leaving space to lower the arch.
    start = t.pose()
    end = t.offset(3)
    n = round(26 + (-314.32 - start[0] + end[0] + 122.77) / 3)
    w = round(-11 + (79 - start[2]) * 1.1)
    best = []
    for dn in [0, 2, -2, 4, -4]:
        for dw in [0, -3, 3, -6, 6]:
            moves = [(n + dn, 45, w + dw, 0), (42, 0, 0, 1)]
            h = t.clone().run(moves)
            if h.peak >= 0.997 or abs(h.d.qpos[11]) > 0.052:
                continue
            x, y, _ = h.local(3)
            if abs(x) > 23 or not 83 < y < 119:
                continue
            score = abs(x - 2) + abs(y - 104) + abs(h.pose()[2] - 74.5)
            best.append((score, h, moves))
            if score < 2:
                break
        if best and min(v[0] for v in best) < 2:
            break
    for _, h, moves in sorted(best, key=lambda a: a[0])[:4]:
        n = round(12 + (h.pose()[0] + 243) / 3)
        k = round(69 + (74.5 - h.pose()[2]) * 0.64)
        for dk in [0, 1, -1, 2, -2, 3, -3]:
            mid = [(max(6, n), -45, 0, 1), (k + dk, 0, 50, 1)]
            b = h.clone().run(mid)
            if abs(b.pose()[2] - 177) > 5:
                continue
            candidates = []
            for v in [14, 16, 12, 18]:
                for w in [-26, -25, -27, -24, -28]:
                    tail = [(20, v, w, 1), (13, 0, 0, 1)]
                    f = b.clone().run(tail)
                    if f.peak >= 1:
                        continue
                    err = f.pose() - [-341, 192, 163.64]
                    x, y, _ = f.local(3)
                    if abs(err[2]) > 1.3 or abs(x + 5) > 4 or abs(y - 82) > 4:
                        continue
                    score = (
                        abs(err[2]) * 2
                        + abs(x + 5.7)
                        + abs(y - 82.4)
                        + abs(err[0]) * 0.12
                        + abs(err[1]) * 0.04
                    )
                    candidates.append((score, moves + mid + tail, f))
                    if score < 2:
                        break
                if candidates and min(q[0] for q in candidates) < 2:
                    break
            if candidates:
                score, route, f = min(candidates, key=lambda c: c[0])
                print("seat", score, f.pose(), f.local(3), flush=True)
                return route


def starts(p):
    for bias in [0, 1, -1, 2, -2]:
        yield from clear(p, bias)


def plan(pose):
    p = Predictor(*pose)
    for f, path in starts(p):
        print("first", f.pose(), f.offset(3), f.peak, flush=True)
        for i in [1, 2]:
            base = S[22 + i * 5 : 27 + i * 5]
            t = f.clone().run(base)
            if t.peak < 0.997 and t.offset(3)[0] < f.offset(3)[0] - 37:
                f, z = t, base
            else:
                result = next(rolls(f, i), None)
                if not result:
                    return None
                f, z = result
            path += z
        final = grip(f)
        if final:
            path += final
            n, v, w, c = path[-1]
            path[-1] = (n + (-sum(s[0] for s in path)) % 5, v, w, c)
            return path
        break
    return None


def route_for(pose):
    """Cache expensive planning only. Live image registration runs on every trial."""
    stamp = hashlib.sha256(repr((pose, mj.__version__, np.__version__)).encode())
    for file in (
        "grid_plan.py",
        "grid_seed.csv",
        "grid_roll.py",
        "grid_model.py",
        "two.py",
        "rig.py",
    ):
        stamp.update(Path(file).read_bytes())
    out = Path("firmware/plans") / (stamp.hexdigest() + ".json")
    if out.is_file():
        return json.loads(out.read_text()), True
    route = plan(pose)
    if route:
        out.parent.mkdir(exist_ok=True)
        out.write_text(json.dumps(route))
    return route, False
