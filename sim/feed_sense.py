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


def _numbers(*values):
    return (
        all(type(v) in (int, float) or isinstance(v, (np.floating, np.integer)) for v in values)
        and np.isfinite(values).all()
    )


def _single(distances):
    """Empty, partial or one contiguous opposed shadow. No object lookup."""
    try:
        d = np.asarray(distances, dtype=float)
    except (ValueError, TypeError):
        return "invalid"
    if d.shape != (2, len(LONG_X)) or not np.isfinite(d).all() or ((d != -1) & ((d < 0) | (d > 2 * Y))).any():
        return "invalid"
    if ((d[0] >= 0) != (d[1] >= 0)).any():
        return "invalid"
    hit = np.flatnonzero(d[0] >= 0)
    if not len(hit):
        return "empty"
    if not hit[0] or hit[-1] == len(LONG_X) - 1 or np.any(np.diff(hit) != 1):
        return "invalid"
    if len(hit) < 5:
        return "partial"
    # Reuse the convexity and width checks without the moving-arrival condition.
    probe = StopGate()
    if probe._observe(d, LONG_X, 1.0) != "tracking":
        return "invalid"
    return (probe.previous, (d[0, hit].min() - d[1, hit].min()) / 2)


class ReturnWatch:
    """Read-only single pick review for the 2 ms station. Never changes the gate."""

    phases = (
        "feed",
        "ready",
        "hover",
        "reach",
        "close",
        "raise",
        "hold",
        "lower",
        "release",
        "retreat",
        "park",
        "home",
        "rest",
    )

    def __init__(self, session, step, shot, width, receipt, distances):
        self.session = session
        self.step = step
        self.shot = shot
        self.width = width
        self.phase = "feed"
        self.lost_at = None
        self.returned_at = None
        self.opened = False
        self.samples = []
        self.status = "watching"
        self.reason = None
        first = _single(distances)
        if not (
            type(session) is str
            and session
            and type(step) is int
            and step >= 0
            and step % 5 == 0
            and type(shot) is int
            and shot > 0
            and _numbers(width)
            and 0.035 <= width <= 0.080
            and isinstance(first, tuple)
            and self._stopped(receipt)
            and receipt["status"] == "stopped"
            and abs(first[0] - receipt["center"]) < 1e-8
            and abs(first[0] - self.target) <= 0.020
        ):
            self._fail("initial")

    def _stopped(self, receipt):
        if type(receipt) is not dict or not _numbers(
            *(receipt.get(k) for k in ("speed", "target", "center", "velocity"))
        ):
            return False
        if self.phase == "feed":
            self.target = receipt["target"]
        return (
            receipt["speed"] == 0
            and receipt["target"] == self.target
            and self.target in (0.0, 0.30)
            and (self.phase != "feed" or abs(receipt["velocity"]) <= 0.01)
            and receipt.get("status") in ("lost", "stopped")
        )

    def _fail(self, reason):
        self.reason = self.reason or reason
        self.status = "manual"
        return self.status

    def observe(self, session, step, phase, receipt, distances, gap, force, ok):
        if self.reason or self.status == "review":
            return self._fail("closed")
        if session != self.session or type(step) is not int or step != self.step + 5:
            return self._fail("clock")
        if (
            phase not in self.phases
            or phase == "feed"
            or self.phases.index(phase) - self.phases.index(self.phase) not in (0, 1)
        ):
            return self._fail("sequence")
        self.step, self.phase = step, phase
        if ok is not True or not self._stopped(receipt) or not _numbers(gap, force):
            return self._fail("execution")
        if phase in ("raise", "hold", "lower") and (abs(gap - self.width) > 0.012 or force > -2):
            return self._fail("grip")
        shadow = _single(distances)
        if shadow == "invalid":
            return self._fail("ambiguous")
        if shadow == "empty":
            if (
                self.returned_at is not None
                or (self.lost_at is None and phase != "raise")
                or phase not in ("raise", "hold", "lower")
            ):
                return self._fail("unexpected_loss")
            self.lost_at = self.lost_at if self.lost_at is not None else step
        elif self.lost_at is not None and self.returned_at is None:
            if phase != "lower":
                return self._fail("early_return")
            self.returned_at = step
        if receipt["status"] != ("lost" if self.lost_at is not None else "stopped"):
            return self._fail("latch")
        if phase == "hold" and self.lost_at is None:
            return self._fail("no_lift")
        if shadow == "partial" and phase != "lower":
            return self._fail("partial")
        if phase == "release" and gap >= self.width + 0.005:
            self.opened = True
        if phase == "retreat" and not self.opened:
            return self._fail("release")
        if self.status == "sampling":
            self.samples.append(shadow)
            if abs(shadow[0] - self.target) > 0.020 or np.ptp(self.samples, axis=0).max() > 0.005:
                return self._fail("unstable")
        return self.status

    def request(self):
        if self.status != "watching" or self.phase != "rest" or self.returned_at is None or not self.opened:
            return self._fail("request")
        self.status = "sampling"
        return self.status

    def review(self, session, step, shot, t, geometry_t, centers):
        if not (
            self.status == "sampling"
            and len(self.samples) >= 16
            and session == self.session
            and type(step) is int
            and step == self.step
            and type(shot) is int
            and shot > self.shot
            and _numbers(t, geometry_t)
            and abs(t - (step + 1) * 0.002) < 1e-8
            and abs(geometry_t - step * 0.002) < 1e-8
        ):
            return self._fail("stale")
        if not (
            isinstance(centers, (list, tuple))
            and len(centers) == 1
            and isinstance(centers[0], (list, tuple))
            and len(centers[0]) == 2
            and _numbers(*centers[0])
            and np.linalg.norm(np.subtract(centers[0], self.samples[-1])) <= 0.010
        ):
            return self._fail("vision")
        self.status = "review"
        return self.status
