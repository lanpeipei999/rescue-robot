"""10 Hz simulation-only motion envelope. Yaw must be unwrapped."""
from collections import deque
from math import hypot


class ProgressWatch:
    def __init__(self):
        self.samples = deque()

    def stalled(self, tick, x, y, yaw, guard):
        self.samples.append((tick, x, y, yaw, guard))
        while self.samples[0][0] < tick - 150:
            self.samples.popleft()
        if tick - self.samples[0][0] < 150:
            return False
        # Ignore sub-degree vibration of the simulated guard at its stop.
        for i, limit in ((3, 3), (4, 1)):
            values = [s[i] for s in self.samples]
            if max(values) - min(values) >= limit:
                return False
        points = [(s[1], s[2]) for s in self.samples]
        return not any(hypot(a-x, b-y) >= 15 for a,b in points for x,y in points)
