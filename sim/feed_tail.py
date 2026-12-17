"""Static five-level outlet sizing and fail-closed public observation sequence. SI units."""

import math

LANES = "ABCDQ"
PITCH = 0.60
LEVEL = 0.38
START = 1.31
RUN = 5.0
EASE = 0.8
FLAT = 0.6
DOCK = START + RUN + FLAT
GAP = 0.006
SPEED = 0.15
SLOT = 0.72
DECK = 0.12
G = 9.81


def level(lane):
    if lane not in tuple(LANES):
        raise ValueError("unknown exit")
    return (LANES.index(lane) - 2) * LEVEL


def profile(lane, x):
    """Surface height and dz/dx. Two parabolic easements around a straight incline."""
    if not 0.11 <= x <= DOCK:
        raise ValueError("off rack")
    rise = level(lane)
    m = rise / (RUN - EASE)
    s = min(RUN, max(0.0, x - START))
    if s < EASE:
        return m * s**2 / (2 * EASE), m * s / EASE
    if s > RUN - EASE:
        return rise - m * (RUN - s) ** 2 / (2 * EASE), m * (RUN - s) / EASE
    return m * (s - EASE / 2), m


def incline(lane):
    m = abs(level(lane)) / (RUN - EASE)
    hyp = math.hypot(1, m)
    arc = EASE * (hyp + (math.asinh(m) / m if m else 1)) + (RUN - 2 * EASE) * hyp
    curvature = m / EASE
    normal = G / hyp - SPEED**2 * curvature
    demand = G * m / hyp + 1.875 * SPEED / 0.5
    return dict(
        angle=math.degrees(math.atan(m)),
        path=arc + FLAT + START - 0.11,
        mu=demand / normal,
        bow=curvature * 0.5**2 / 8,
    )


def index_load(seconds, mass, resistance, distance=2.4):
    if not all(math.isfinite(v) for v in (seconds, mass, resistance, distance)):
        raise ValueError("nonfinite")
    if seconds <= 0 or mass <= 0 or resistance < 0 or not 0 <= distance <= 2.4:
        raise ValueError("invalid axis assumptions")
    speed = 1.875 * distance / seconds
    accel = 10 * distance / (math.sqrt(3) * seconds**2)
    return speed, accel, resistance + mass * accel


def outlet(lane):
    """Fixed tail end, lowest level extends furthest downstream."""
    return DOCK + GAP + 22 + 0.8 * (2 - level(lane) / LEVEL)


def capacity(length):
    # First slot at 0.5 m. Keep 0.35 m clear to the outlet end.
    return max(0, 1 + math.floor((length - 0.85) / SLOT + 1e-10))


class Clearance:
    """One reserved transfer. Read-only boolean observations supplied by the plant adapter."""

    def __init__(self, lane):
        level(lane)
        self.lane = lane
        self.state = "loaded"

    def observe(self, lane, *, valid, parked, locked, reserved, clear_path, rack_empty, seam, tail, past, still):
        # valid includes fresh complete coverage, no stray item and actual alignment.
        flags = (valid, parked, locked, reserved, clear_path, rack_empty, seam, tail, past, still)
        if (
            lane != self.lane
            or any(type(v) is not bool for v in flags)
            or not all(flags[:5])
            or (past and not tail)
            or (past and seam)
        ):
            self.state = "fault"
        elif self.state == "loaded":
            if rack_empty or seam or tail:
                self.state = "fault"
            else:
                self.state = "sending"
        elif self.state == "sending":
            if rack_empty or (tail and not seam):
                self.state = "fault"
            elif seam:
                self.state = "overlap" if tail else "crossing"
        elif self.state == "crossing":
            if not seam or rack_empty:
                self.state = "fault"
            elif tail:
                self.state = "overlap"
        elif self.state == "overlap":
            if not tail or (not seam and not rack_empty):
                self.state = "fault"
            elif not seam:
                self.state = "receiving"
        elif self.state in ("receiving", "clear"):
            if seam or not rack_empty or not tail or (self.state == "clear" and not (past and still)):
                self.state = "fault"
            elif past and still:
                self.state = "clear"
        return self.state
