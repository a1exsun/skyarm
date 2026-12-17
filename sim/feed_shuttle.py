"""K08 static feasibility and hypothetical loaded-return interlock. No plant API."""

import math
from dataclasses import dataclass

LANES = ("A", "B", "C", "D", "Q")
PITCH = 0.6
TRAVEL = 1.22
DURATION = 12.0
DT = 0.002
BRAKE = 0.3
GAP = 0.006


def target(lane):
    return (2 - LANES.index(lane)) * PITCH


def envelope(x, y, length, width, yaw):
    """Remaining upstream, downstream and lateral margins on the local deck."""
    if not all(math.isfinite(v) for v in (x, y, length, width, yaw)) or min(length, width) <= 0:
        raise ValueError("invalid footprint")
    c, s = abs(math.cos(yaw)), abs(math.sin(yaw))
    dx, dy = (length * c + width * s) / 2, (length * s + width * c) / 2
    return x - dx - 0.11, 1.31 - x - dx, 0.27 - abs(y) - dy


def visibility(x, y, height):
    """Pinhole margin at the elevated item plane, world Y along the long image axis."""
    if not all(math.isfinite(v) for v in (x, y, height)) or not 0 <= height < 1.8:
        raise ValueError("invalid point")
    half = (1.8 - height) * math.tan(math.pi / 6)
    return min(half - abs(x - 0.71), 1.6 * half - abs(y))


def budget(lane, mass=100.18, resistance=100.0):
    if not math.isfinite(mass) or not math.isfinite(resistance) or mass <= 0 or resistance < 0:
        raise ValueError("invalid load")
    distance = abs(target(lane))
    speed = 1.875 * distance / DURATION
    acceleration = 10 * distance / (math.sqrt(3) * DURATION**2)
    return speed, acceleration, resistance + mass * acceleration, resistance + mass * BRAKE


def stopping(speed):
    """20 ms detection, 100 ms brake build-up, then constant guaranteed deceleration."""
    if not math.isfinite(speed):
        raise ValueError("invalid speed")
    return abs(speed) * 0.120 + speed**2 / (2 * BRAKE)


@dataclass(frozen=True)
class Reading:
    tick: int
    request: str
    occupied: str
    count: int
    y: float
    velocity: float
    force: float
    load: float
    shift: float
    margin: float
    released: bool
    arms_clear: bool
    belts_still: bool
    seams_clear: bool
    downstream_free: bool
    view_valid: bool
    sweep_clear: bool
    nonrolling: bool
    brake_ready: bool


class ReturnProof:
    """Check one reservation after release only. Never grants an index request."""

    def __init__(self, lane):
        self.start = target(lane)
        self.lane = lane
        self.last = -1
        self.first = None
        self.state = "settle"
        self.stable = 0
        self.begin = None
        self.previous = None

    def reject(self, reason):
        self.first = reason
        self.state = "brake"
        return self.state

    def observe(self, r):
        if self.first is not None:
            return self.state
        if type(r.tick) is not int or r.tick != self.last + 1:
            return self.reject("clock")
        self.last = r.tick
        signals = (
            r.released,
            r.arms_clear,
            r.belts_still,
            r.seams_clear,
            r.downstream_free,
            r.view_valid,
            r.sweep_clear,
            r.nonrolling,
            r.brake_ready,
        )
        if not all(b is True for b in signals):
            return self.reject("interlock")
        if r.request != self.lane or r.occupied != self.lane or type(r.count) is not int or r.count != 1:
            return self.reject("reservation")
        if not all(
            type(x) in (float, int) and math.isfinite(x) for x in (r.y, r.velocity, r.force, r.load, r.shift, r.margin)
        ):
            return self.reject("sensor")
        if not 1.0 <= r.load <= 2.5 or not 0 <= r.shift <= 0.001 or r.margin < 0.020:
            return self.reject("support")
        if abs(r.force) >= 600 or abs(r.velocity) > 0.20 or abs(r.y) > TRAVEL:
            return self.reject("axis")
        remaining = TRAVEL - math.copysign(1.0, r.velocity) * r.y
        if remaining < stopping(r.velocity) + 0.005:
            return self.reject("runout")
        if self.previous is not None:
            old = self.previous
            if (
                abs(r.velocity - old.velocity) > 0.1 * DT
                or abs(r.y - old.y - (old.velocity + r.velocity) * DT / 2) > 0.00002
            ):
                return self.reject("discontinuous feedback")
        self.previous = r
        if self.state == "settle":
            if abs(r.y - self.start) > 0.001 or abs(r.velocity) > 0.002:
                return self.reject("pickup lock")
            self.stable += 1
            if self.stable >= 250:
                self.state = "return" if self.start else "dock"
                self.begin = r.tick
                self.stable = 0
        elif self.state == "return":
            elapsed = (r.tick - self.begin) * DT
            u = min(1.0, elapsed / DURATION)
            expected = self.start * (1 - u**3 * (10 - 15 * u + 6 * u**2))
            if abs(r.y - expected) > 0.022 or r.velocity * self.start > 0.002 * abs(self.start):
                return self.reject("tracking")
            if elapsed > DURATION + 2:
                return self.reject("timeout")
            if elapsed >= DURATION and abs(r.y) <= 0.001 and abs(r.velocity) <= 0.002:
                self.state = "dock"
                self.stable = 0
        else:
            if abs(r.y) > 0.001 or abs(r.velocity) > 0.002:
                return self.reject("dock lock")
            self.stable += 1
            if self.stable >= 125:
                self.state = "handover"
        return self.state
