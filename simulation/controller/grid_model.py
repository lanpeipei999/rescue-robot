"""Independent nominal model for virtual candidate trials and camera prediction."""

import math, copy
from pathlib import Path
from math import sin, cos, radians, degrees, atan2
import mujoco as mj, numpy as np
from two import scene
from rig import make


def reference():
    return [
        tuple(map(int, row.split(",")))
        for row in Path("grid_seed.csv").read_text().splitlines()[1:]
    ]


class Predictor:
    def __init__(self, x, y, a):
        pts, *_ = scene("grid1", 0.5, 0)
        self.M, self.d, _ = make(pts)
        self.M.geom("ground").size[:] = [4, 4, 0.1]
        self.pts = pts
        self.start = self.d.qpos[12:].reshape(-1, 7)[:, :2].copy()
        self.d.qpos[:2] = [(150 + x) / 1000, (-1140 + y) / 1000]
        self.d.qpos[3:7] = [-sin(radians(a) / 2), 0, 0, cos(radians(a) / 2)]
        self.d.qpos[11] = radians(106)
        self.cyan = [i for i, pt in enumerate(pts) if pt[2] == "blue"]
        self.u = 1240
        self.tick = 0
        self.peak = 0

    def clone(self):
        p = copy.copy(self)
        p.d = copy.copy(self.d)
        return p

    def pose(self):
        q = self.d.qpos
        R = self.d.xmat[1]
        return np.array(
            [q[0] * 1000 - 150, q[1] * 1000 + 1140, degrees(atan2(-R[3], -R[0]))]
        )

    def offset(self, i):
        return (self.d.qpos[12 + i * 7 : 14 + i * 7] - self.start[i]) * 1000

    def local(self, i):
        return (
            (self.d.xpos[self.M.body("b" + str(i)).id] - self.d.xpos[1])
            @ self.d.xmat[1].reshape(3, 3)
            * 1000
        )

    def run(self, commands):
        M, d = self.M, self.d
        q = d.qpos
        f = d.qfrc_applied
        vel = d.qvel
        # Capture every physics step, including transient motion between motor ticks.
        ticks = sum(move[0] for move in commands)
        if not ticks:
            return self
        positions = np.empty((20 * ticks, len(self.cyan), 2))
        xy = q[12:].reshape(-1, 7)[:, :2]
        step = 0
        for n, v, w, c in commands:
            l = (v - w) * math.pi / 30
            r = (v + w) * math.pi / 30
            for j in range(n):
                if self.tick % 5 == 0:
                    mj.mj_forward(M, d)
                goal = radians((1800 - self.u) * 106 / 560)
                self.u += max(-16, min(16, (1800 if c else 1240) - self.u))
                self.tick += 1
                for _ in range(20):
                    f[6] = max(-0.056875, min(0.056875, 0.031 * (l - vel[6])))
                    f[7] = max(-0.056875, min(0.056875, 0.031 * (r - vel[7])))
                    f[10] = max(
                        -0.15,
                        min(
                            0.15,
                            3 * (goal - q[11]) - 0.045 * vel[10] + 0.0318 * cos(q[11]),
                        ),
                    )
                    mj.mj_step(M, d)
                    np.take(xy, self.cyan, axis=0, out=positions[step])
                    step += 1
        positions -= self.start[self.cyan]
        peak = np.sqrt(np.einsum("ijk,ijk->ij", positions, positions).max())
        self.peak = max(self.peak, 1000 * peak)
        return self


def approach(p, seed):
    # Fit the first two turns and the diagonal distance to the near orange edge.
    goal = np.array([-67.06, 195.61, -5.21])
    u = np.array([-50.0, 50.0, 50.0])

    def play(u):
        moves = []
        for i, (n, v, w, c) in enumerate(seed[:3]):
            a = int(np.floor(u[i]))
            k = round(n * (u[i] - a))
            for ticks, speed in [(n - k, a), (k, a + 1)]:
                if ticks:
                    moves.append((ticks, speed if v else 0, speed if w else 0, c))

        return p.clone().run(moves), moves

    for k in range(4):
        t, m = play(u)
        err = goal - t.pose()
        if max(abs(err)) < 0.12:
            break
        if k == 0:
            jac = np.stack(
                [(play(u + axis)[0].pose() - t.pose()) for axis in np.eye(3) * 2],
                axis=1,
            )
        u += 2 * np.linalg.solve(jac, err)
    return t.run(seed[3:4]), m + seed[3:4]
