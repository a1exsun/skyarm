"""Sensor-only decisions. Distances in m, time in s, pressure in kPa."""

import math
from collections import deque


class Meter:
    """Reserve zone 3 for one measured pulse. Zones 1 and 2 brake together."""

    def __init__(self, upstream, transfer, span):
        self.upstream = upstream
        self.transfer = transfer
        self.span = span
        self.samples = deque()
        self.fault = None
        self.start = self.tail = self.arrival = None
        self.clear_s = 0.0
        self.measurement = None
        self.last_tail = None

    def fail(self, reason):
        self.fault = reason
        self.measurement = None
        return False, False, None

    def update(self, travel, downstream, height, blocked, at_stop, sides_clear, locked, dt):
        if self.fault:
            return False, False, None
        if not self.samples or travel - self.samples[-1][0] >= 0.0002:
            self.samples.append((travel, height))
        while self.samples and self.samples[0][0] < travel - 0.50:
            self.samples.popleft()
        if self.arrival is not None:
            if blocked:
                return self.fail("premature_entry")
            self.clear_s = self.clear_s + dt if not (locked or at_stop) and sides_clear else 0.0
            if self.clear_s >= 0.05:
                self.start = self.tail = self.arrival = None
                self.clear_s = 0
            else:
                return False, False, None
        if self.start is None and blocked:
            if self.last_tail is not None and travel - self.last_tail < 0.05:
                return self.fail("short_gap")
            self.start = travel, downstream
        if self.start is None:
            return not at_stop, not at_stop, None
        x0, d0 = self.start
        if self.tail is None:
            length = travel - x0
            if length > 0.36:
                return self.fail("continuous_or_oversize")
            if blocked:
                if at_stop:
                    return self.fail("overlap")
                return True, True, None
            if length < 0.10:
                return self.fail("short_pulse")
            lo, hi = x0 - self.upstream, travel - self.upstream
            heights = [h for x, h in self.samples if lo + 0.01 <= x <= hi - 0.01]
            # A yawed item or a tube shows belt under the centre-line gauge at its ends. Only a dip between two
            # covered samples (a gap inside the pulse) or a short covered run is invalid.
            on = [i for i, h in enumerate(heights) if h >= 0.005]
            if on and len(on) == on[-1] - on[0] + 1 and len(on) >= 0.4 * len(heights):
                heights = heights[on[0] : on[-1] + 1]
            if not heights or min(heights) < 0.005 or max(heights) > 0.215:
                return self.fail("height_invalid")
            # The upstream head should see daylight for at least 50 mm after the tail.
            if any(h > 0.005 for x, h in self.samples if hi + 0.008 < x < hi + 0.05):
                return self.fail("short_gap")
            self.tail = self.last_tail = travel
            self.measurement = length, max(heights)
        if blocked:
            return self.fail("premature_entry")
        # A yawed item squares itself against the stop plate; its corner reaches the beam up to half its measured
        # length before the face that the stop eye sees.
        slack = 0.0 if self.measurement is None else self.measurement[0] / 2
        if at_stop:
            if not -0.045 - slack <= downstream - d0 - self.span <= 0.045 + slack:
                return self.fail("stop_mismatch")
            self.arrival = downstream
            result, self.measurement = self.measurement, None
            return False, False, result
        if downstream - d0 > self.span + 0.06 + slack:
            return self.fail("missing_stop")
        # Move the trailing edge across the zone boundary before braking.
        return travel - self.tail < self.transfer + 0.003, True, None


def wrist_load(force, pressures, radius, lip):
    """Subtract nominal adhesion along cup +z before taking the norm. Includes empty tool weight."""
    x, y, z = force
    reaction = math.pi * radius**2 * 1000 * sum(p for p in pressures if p >= lip)
    return math.hypot(x, y, z - reaction)


class VacuumWatch:
    """Use only pressure samples. A fast loss always takes precedence over controlled return."""

    def __init__(self):
        self.history = deque()
        self.reason = None
        self.stable_since = None
        self.slope = 0.0

    def update(self, t, pressures):
        ps = tuple(float(p) for p in pressures)
        if len(ps) != 4 or not all(math.isfinite(p) for p in ps):
            self.reason = "invalid"
            return False
        if self.reason == "invalid":
            return False
        while len(self.history) > 1 and self.history[1][0] <= t - 0.04:
            self.history.popleft()
        if self.history:
            t0, old = self.history[0]
            if t - t0 >= 0.035:
                self.slope = min((p - o) / (t - t0) for p, o in zip(ps, old, strict=True))
            # Open lips can pulse during initial seating. Arm loss detection only
            # after the four-channel pressure switch first closes.
            if (self.stable_since is not None or self.reason) and (min(ps) < 44 or self.slope < -10):
                self.reason = "loss"
            elif self.slope < -1 and self.reason is None and self.stable_since is not None:
                self.reason = "decay"
        self.history.append((t, ps))
        if min(ps) < 44 or self.reason:
            self.stable_since = None
            return False
        if self.stable_since is None:
            self.stable_since = t
        return t - self.stable_since >= 0.30

    def can_return(self, pressures):
        # Allow at most 3 s for guarded vertical descent. Keep 5 kPa above lip pressure.
        return self.reason == "decay" and min(pressures) >= 44 and min(pressures) + 3 * self.slope > 32.5


class VerticalPick:
    """One stationary, top-down column, valid through the first short proof lift only."""

    def __init__(self, xy):
        self.xy = xy
        self.minimum = math.inf
        self.failed = False

    @classmethod
    def confirm(cls, locked, stopped, present, gauge, size, centre, reference, xy, upright):
        if not (locked and stopped and present and gauge and upright):
            return None
        length, width, height = size
        if not (0.01 <= height < 0.026 and abs(height - gauge[1]) <= 0.0015 and abs(length - gauge[0]) <= 0.012):
            return None
        if not (
            math.dist(centre, reference) <= 0.001
            and abs(xy[0] - centre[0]) + 0.063 <= length / 2
            and abs(xy[1] - centre[1]) + 0.053 <= width / 2
        ):
            return None
        return cls(tuple(xy))

    def vertical(self, xy, upright):
        return not self.failed and upright and math.dist(self.xy, xy) <= 0.0002

    def sample(self, distance, locked, stopped):
        self.minimum = min(self.minimum, distance)
        self.failed |= not (locked and stopped and math.isfinite(distance) and distance >= 0.006)
        return not self.failed
