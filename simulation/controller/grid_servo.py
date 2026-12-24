"""Host-only image feedback for the ShopB grid experiment."""

import time


import cv2
import mujoco as mj
import numpy as np

from grid_model import Predictor
from grid_view import locate, masks


def correction(expected, observed):
    """Use only visible colour regions. Return wheel corrections or a lost-track alarm."""
    offsets = []
    for ref, live in zip(masks(expected), masks(observed)):
        a = cv2.moments(ref.astype(np.uint8), True)
        b = cv2.moments(live.astype(np.uint8), True)
        if a["m00"] < 800:
            continue
        if b["m00"] < 0.6 * a["m00"] or b["m00"] > 1.5 * a["m00"]:
            return None
        offsets.append([b[k] / b["m00"] - a[k] / a["m00"] for k in ("m10", "m01")])
    if not offsets:
        return 0, 0, 0
    dx, dy = np.median(offsets, axis=0)
    if abs(dx) > 24 or abs(dy) > 20:
        return None
    # +yaw moves the image to the right. Approaching moves the bottom edge down.
    return round(-dy * 0.65), round(-dx * 0.42), len(offsets)


class GridServo:
    @classmethod
    def start(cls, rgb, appearance, camera):
        estimate = locate(rgb)
        if estimate is None:
            return None
        pose, error = estimate
        from grid_plan import route_for

        start = time.perf_counter()
        path, hit = route_for(pose)

        elapsed = time.perf_counter() - start
        servo = cls(pose, error, path or [], appearance, camera)
        servo.lost = not path
        servo.cache_hit = hit
        servo.planning = elapsed
        return servo

    def __init__(self, pose, error, path, appearance, camera):
        self.pose = pose
        self.error = float(error)
        self.model = Predictor(*pose)
        appearance(self.model.M, self.model.pts)
        self.rend = mj.Renderer(self.model.M, 480, 640)
        self.camera = camera
        self.actions = [(1, v, w, c) for n, v, w, c in path for _ in range(n)]
        self.index = 0
        self.samples = []
        self.lost = False

    def observe(self, rgb, pitch):
        if self.lost or self.index >= len(self.actions):
            return
        start = time.perf_counter()
        t = self.model
        mj.mj_forward(t.M, t.d)
        self.rend.update_scene(t.d)
        reference = self.camera(
            self.rend, t.d, t.d.xmat[1].reshape(3, 3), np.radians(pitch)
        )
        shift = correction(reference, rgb)
        if shift is None:
            self.lost = True
            print("Grid lost track at", self.index, flush=True)
            return
        self.dv, self.dw, visible = shift
        t.run(self.actions[self.index : self.index + 5])
        self.samples.append(
            (visible, self.dv, self.dw, 1000 * (time.perf_counter() - start))
        )

    def command(self):
        if self.lost:
            return "@stop"
        if self.index == len(self.actions):
            self.index += 1
            return "@done"
        if self.index > len(self.actions):
            return "-"
        _, v, w, closed = self.actions[self.index]
        self.index += 1
        if v or w:
            v += self.dv
            w += self.dw
        return f"@{v},{w},{closed}"

    def report(self):
        return dict(
            estimate=self.pose,
            planning_s=self.planning,
            cache_hit=self.cache_hit,
            fit=self.error,
            lost=self.lost,
            observations=len(self.samples),
            visible=sum(bool(n) for n, *_ in self.samples),
            corrections=sum(bool(v or w) for _, v, w, _ in self.samples),
            adjustments=[
                (i / 10, v, w) for i, (_, v, w, _) in enumerate(self.samples) if v or w
            ],
            median_ms=(
                float(np.median([s[-1] for s in self.samples]))
                if self.samples
                else None
            ),
        )

    def close(self):
        self.rend.close()
