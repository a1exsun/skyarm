"""Fixed opposed photoelectric range curtains. All units SI, samples every 10 ms."""

import numpy as np

X = np.arange(-110, 51) * 0.005
Y = 0.359
Z = 0.005
PERIOD = 0.01
MOVING = ("waiting", "tracking")


class StopGate:
    """One arrival per latch. No classifications or plant handles."""

    def __init__(self):
        self.status = "waiting"
        self.ticks = 0
        self.previous = None
        self.count = 0

    def update(self, distances):
        if self.status in MOVING:
            self.ticks += 1
            self.status = self._observe(distances) if self.ticks <= 600 else "timeout"
        return self.status

    def _observe(self, distances, axis=X, target=0.0):
        d = np.asarray(distances, dtype=float)
        if d.shape != (2, len(axis)) or not np.isfinite(d).all() or ((d != -1) & ((d < 0) | (d > 2 * Y))).any():
            return "invalid"
        seen = d >= 0
        if (seen[0] != seen[1]).any():
            return "occluded"
        hit = np.flatnonzero(seen[0])
        if not len(hit):
            return "lost" if self.previous is not None else "waiting"
        # Only the downstream component may trigger. Demand a resolved empty gap.
        cuts = np.flatnonzero(np.diff(hit) > 1)
        if len(cuts):
            j = cuts[-1]
            if hit[j + 1] - hit[j] < 4:
                return "ambiguous"
            hit = hit[j + 1 :]
        a, b = hit[0], hit[-1]
        if b == len(axis) - 1:
            return "overrun"
        if a == 0 or len(hit) < 5:
            if self.previous is not None:
                return "lost"
            return "waiting" if axis[b] < -0.03 else "ambiguous"
        width = 2 * Y - d[:, hit].sum(axis=0)
        if width.min() < -1e-6 or width.max() > 0.501 or width.max() < 0.012 or axis[b] - axis[a] > 0.5:
            return "ambiguous"
        # Opposed first returns of a convex footprint have convex distance profiles.
        # A deep inward notch can indicate touching pieces or occlusion.
        for side in d[:, hit]:
            if (side - np.maximum(np.minimum.accumulate(side), np.minimum.accumulate(side[::-1])[::-1]) > 0.01).any():
                return "ambiguous"
        center = (axis[a] + axis[b]) / 2
        if self.previous is None:
            if center > target - 0.03:
                return "untracked"
        elif not -0.006 <= center - self.previous <= 0.012:
            return "jump"
        self.previous = center
        self.count += 1
        if axis is X and center >= -0.005:
            return "stopped" if self.count >= 3 else "untracked"
        return "tracking"


LONG_X = np.arange(-110, 121) * 0.005
RAMP = 0.50


def _rise(u):
    if u <= 0:
        return 0.0
    if u >= 1:
        return 1.0
    return u**3 * (10 + u * (-15 + 6 * u))


class RampGate(StopGate):
    """Sample once every PERIOD, evaluate the continuous drive law at each integration tick."""

    def __init__(self, target=0.0, cruise=0.30, dt=0.002):
        super().__init__()
        if target not in (0.0, 0.30) or not 0.18 <= cruise <= 0.35 or dt not in (0.002, 0.001, 0.0005):
            raise ValueError("unregistered drive")
        self.target = target
        self.cruise = cruise
        self.dt = dt
        self.every = round(PERIOD / dt)
        self.step = 0
        self.brake = None
        self.zero = None
        self.reject = None
        self.history = []
        self.velocity = None
        self.distances = None

    @property
    def speed(self):
        t = self.step * self.dt
        scale = 1.0 if self.brake is None else 1 - _rise((self.step - self.brake) * self.dt / RAMP)
        return self.cruise * _rise(t / RAMP) * scale

    def update(self, distances):
        self.distances = distances
        if self.zero is not None and self.status not in ("settling", "stopped"):
            return self.status
        state = self._observe(distances, LONG_X, self.target)
        if state == "tracking":
            self.history = (self.history + [self.previous])[-16:]
            if len(self.history) >= 11:
                self.velocity = (self.previous - self.history[-11]) / (10 * PERIOD)
        elif state != "waiting":
            self.reject = self.reject or state
        if self.step * self.dt >= 6 and self.status != "stopped":
            self.reject = self.reject or "timeout"
        if self.brake is None:
            self.status = state
            if self.reject or (
                self.velocity is not None
                and self.previous + max(0.0, self.velocity) * (RAMP / 2 + self.dt) >= self.target
            ):
                self.brake = self.step
        if self.brake is not None:
            self.status = "braking"
            if self.step - self.brake >= round(RAMP / self.dt):
                if self.zero is None:
                    self.zero = self.step
                self.status = "settling"
                if self.reject:
                    self.status = self.reject
                elif self.step - self.zero >= round(0.16 / self.dt):
                    if len(self.history) != 16 or max(self.history) - min(self.history) > 0.005:
                        self.status = "unstable"
                    elif abs(self.previous - self.target) > 0.020:
                        self.status = "miss"
                    else:
                        self.status = "stopped"
        return self.status

    def receipt(self):
        return dict(
            status=self.status, speed=self.speed, target=self.target, center=self.previous, velocity=self.velocity
        )


class AdaptiveGate(RampGate):
    """One optional acceleration segment from observed lag. Same stop latch as a02."""

    def __init__(self, target=0.0, cruise=0.30, dt=0.002):
        super().__init__(target, cruise, dt)
        self.boost = None

    @property
    def speed(self):
        if self.boost is None:
            return super().speed
        u = (self.step - self.boost) * self.dt / RAMP
        scale = 1.0 if self.brake is None else 1 - _rise((self.step - self.brake) * self.dt / RAMP)
        return min(0.35, self.cruise + (0.35 - self.cruise) * _rise(u)) * scale

    def update(self, distances):
        state = super().update(distances)
        t = self.step * self.dt
        if state == "tracking" and self.boost is None and t >= 0.65 and len(self.history) == 16:
            apparent = (self.previous - self.history[0]) / (15 * PERIOD)
            remaining = self.target - self.previous
            if 0 < apparent < 0.70 * self.speed and remaining > 0.18 and t + remaining / apparent + 0.41 > 5.8:
                self.boost = self.step
        return state
