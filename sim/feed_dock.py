"""k01 public distance checks and geometry. No plant handles."""

import math

import numpy as np

from sim import feed_tail as tail

ENTRY = tail.DOCK + tail.GAP
DX = 0.025
RACK = np.r_[0.1225 + np.arange(272) * DX, tail.DOCK - 0.005]
FIXED = ENTRY + np.arange(1, 172) * 0.005
GRID = np.r_[RACK, FIXED]
HEIGHTS = (0.008, 0.016)
SHAPE = (5, len(GRID), 2)
SEND = round(((ENTRY + 0.50 - 6.70) / tail.SPEED + 0.50) / 0.002)


def spans(lane):
    breaks = [1.31 + i / 10 for i in range(9)] + [5.51 + i / 10 for i in range(9)] + [tail.DOCK]
    if lane == "C":
        breaks = [tail.START, tail.DOCK]
    for a, b in zip(breaks[:-1], breaks[1:], strict=True):
        h, j = tail.profile(lane, a)[0], tail.profile(lane, b)[0]
        theta = math.atan2(j - h, b - a)
        yield (a + b) / 2, (h + j) / 2, math.hypot(b - a, j - h), theta


def ramp(u):
    u = min(1, max(0, u))
    return u**3 * (10 - 15 * u + 6 * u**2)


def schedule(case, step):
    if case == "empty":
        return 0.6 * ramp((step + 1 - 500) / 2000), 0.0
    if case != "seam":
        raise ValueError("unregistered")
    j = step + 1 - 500
    return 0.0, tail.SPEED * ramp(min(j, SEND - j) / 250)


def parked(enc):
    if enc.shape != (30,) or not np.isfinite(enc).all() or abs(enc[0]) > 1.22:
        raise ValueError("encoder")
    if max(abs(enc[2::2])) >= 0.015 or max(abs(enc[3::2])) >= 0.025:
        raise ValueError("arm")


def occupied(ranges):
    if ranges.shape != SHAPE or not np.isfinite(ranges).all() or np.any((ranges < 0) | (ranges > 0.556)):
        raise ValueError("lost reflector")
    return ranges < 0.554


class Crossing:
    def __init__(self):
        self.watch = tail.Clearance("C")
        self.history = []
        self.last = -10
        self.reserved = False

    def check(self, step, enc, ranges, speed):
        parked(enc)
        if step != self.last + 10 or abs(enc[0]) > 0.001 or abs(enc[1]) > 0.002:
            raise ValueError("clock or lock")
        self.last = step
        hits = occupied(ranges)
        if hits[[0, 1, 3, 4]].any():
            raise ValueError("other lane")
        c = hits[2]
        cols = np.flatnonzero(c.any(axis=1))
        if not len(cols) or (np.diff(cols) != 1).any() or not c[cols].all():
            raise ValueError("missing or ambiguous")
        x = GRID[cols]
        if x[-1] - x[0] > 0.09 or x[-1] >= FIXED[-1]:
            raise ValueError("blocked")
        moving = len(RACK)
        on_tail = bool(c[moving:].any())
        if step == 0:
            self.reserved = not on_tail
        if not np.isfinite(speed) or not 0 <= speed <= tail.SPEED + 1e-12:
            raise ValueError("invalid belt command")
        past = bool(x[0] >= ENTRY + 0.205)
        if past and speed == 0:
            self.history = (self.history + [float(np.mean(x))])[-14:]
        else:
            self.history = []
        state = self.watch.observe(
            "C",
            valid=True,
            parked=True,
            locked=True,
            reserved=self.reserved,
            clear_path=True,
            rack_empty=not c[:moving].any(),
            seam=bool(c[moving - 1].any()),
            tail=on_tail,
            past=past,
            still=bool(len(self.history) == 14 and np.ptp(self.history) <= 0.002),
        )
        if state == "fault":
            raise ValueError("invalid handoff")
        return state
