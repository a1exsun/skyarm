"""Sensor-only decisions. Distances in m, time in s, pressure in kPa."""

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
            if not heights or min(heights) < 0.005 or max(heights) > 0.215:
                return self.fail("height_invalid")
            # The upstream head should see daylight for at least 50 mm after the tail.
            if any(h > 0.005 for x, h in self.samples if hi + 0.008 < x < hi + 0.05):
                return self.fail("short_gap")
            self.tail = self.last_tail = travel
            self.measurement = length, max(heights)
        if blocked:
            return self.fail("premature_entry")
        if at_stop:
            if abs(downstream - d0 - self.span) > 0.045:
                return self.fail("stop_mismatch")
            self.arrival = downstream
            result, self.measurement = self.measurement, None
            return False, False, result
        if downstream - d0 > self.span + 0.06:
            return self.fail("missing_stop")
        # Move the trailing edge across the zone boundary before braking.
        return travel - self.tail < self.transfer + 0.003, True, None
