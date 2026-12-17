"""k02 public measurements only. No state, contacts, labels or files from the plant."""

import numpy as np

from sim import feed_dock as dock
from sim import feed_tail as tail
from sim import feed_transfer as inlet

EXTRA = np.arange(-500, -280) * 0.005
UP = np.r_[EXTRA, inlet.X]
SPLIT = len(dock.RACK)
EMPTY = 0.01
LOAD = 1.0


def outlines(raw):
    if raw.shape != (5, 2, len(UP)) or not np.isfinite(raw).all():
        raise ValueError("upstream measurement")
    if np.any((raw != -1) & ((raw < 0) | (raw > 2 * inlet.Y))):
        raise ValueError("upstream range")
    hit = raw >= 0
    if (hit[:, 0] != hit[:, 1]).any() or (hit[0] != hit[1]).any() or hit[2:].any():
        raise ValueError("upstream occlusion")
    cols = np.flatnonzero(hit[0, 0])
    if not len(cols) or cols[0] == 0 or cols[-1] == len(UP) - 1:
        raise ValueError("upstream boundary")
    result = []
    for group in np.split(cols, np.flatnonzero(np.diff(cols) > 1) + 1):
        lo, hi = UP[group[0]] - 0.0025, UP[group[-1]] + 0.0025
        if not 0.05 <= hi - lo <= 0.09 or np.min(raw[:2, :, group]) < 0.024:
            raise ValueError("upstream shape")
        result.append((float(lo), float(hi)))
    return result


def approach(raw, first):
    boxes = outlines(raw)
    if len(boxes) != 1 + int(first):
        raise ValueError("unexpected neighbour")
    if first and (boxes[0][1] >= inlet.X[0] or boxes[1][0] - boxes[0][1] < 1.40):
        raise ValueError("following gap")
    return boxes


class Meter:
    """Move the entire inlet only after C has been independently received."""

    def __init__(self):
        self.brake = None
        self.last = -10
        self.centers = []

    def update(self, k, raw):
        if k != self.last + 10 or k > 5500:
            raise ValueError("meter timeout or clock")
        self.last = k
        center = sum(approach(raw, False)[0]) / 2
        if not -1.8 < center < -0.60 or (self.centers and abs(center - self.centers[-1]) > 0.01):
            raise ValueError("meter position")
        self.centers = (self.centers + [center])[-14:]
        if center >= -0.72 and self.brake is None:
            self.brake = k
        return (
            self.brake is not None
            and k - self.brake >= 340
            and abs(center + 0.70) < 0.02
            and np.ptp(self.centers) <= 0.005
        )

    def speed(self, k):
        return 0.1 * dock.ramp(min(k, 200 if self.brake is None else self.brake + 200 - k) / 200)


def readings(enc, raw):
    if enc.shape != (55,) or not np.isfinite(enc).all():
        raise ValueError("missing channel")
    force = enc[30:].reshape(5, 5)
    if (force < 0).any() or (force[:, [1, 2, 3]] > force[:, [0, 3, 4]] + 1e-8).any():
        raise ValueError("load contradiction")
    return force, dock.occupied(raw)


def inventory(force, hits, stock, active=None):
    for i, lane in enumerate(tail.LANES):
        a, b, c, u, v = force[i]
        if lane == active:
            if lane in stock:
                raise ValueError("reserved inventory")
            continue
        if a > EMPTY or b > EMPTY or hits[i, :SPLIT].any():
            raise ValueError("rack loaded")
        fixed = hits[i, SPLIT:]
        if lane in stock:
            cols = np.flatnonzero(fixed.any(axis=1))
            if (
                min(u, v) < LOAD
                or c > EMPTY
                or abs(v - u) > EMPTY
                or not 9 <= len(cols) <= 18
                or not fixed[cols].all()
                or (np.diff(cols) != 1).any()
                or abs(dock.FIXED[cols].mean() - dock.ENTRY - 0.50) > 0.02
            ):
                raise ValueError("lost inventory")
        elif fixed.any() or v > EMPTY:
            raise ValueError("blocked outlet")


class Sweep:
    """Require a fresh quiet interval before the first motion and check throughout it."""

    def __init__(self, lane):
        if lane not in ("C", "B"):
            raise ValueError("request")
        self.lane = lane
        self.stock = () if lane == "C" else ("C",)
        self.last = -10
        self.start = None
        self.latched = False

    def check(self, k, enc, raw, stopped, moving):
        if self.latched or k != self.last + 10:
            self.latched = True
            raise ValueError("stale sweep")
        self.latched = True
        self.last = k
        dock.parked(enc[:30])
        force, hits = readings(enc, raw)
        inventory(force, hits, self.stock)
        if stopped is not True:
            raise ValueError("belts running")
        if not moving and abs(enc[1]) > 0.002:
            raise ValueError("rack moving")
        if self.start is None:
            self.start = k
        ready = k - self.start >= 130
        if moving and not ready:
            raise ValueError("early index")
        self.latched = False
        return ready


class Unload:
    def __init__(self, lane):
        self.watch = tail.Clearance(lane)
        self.stock = Sweep(lane).stock
        self.i = tail.LANES.index(lane)
        self.last = -10
        self.both = False
        self.history = []
        self.brake = None
        self.latched = False
        self.loaded = False

    def speed(self, k):
        return 0.15 * dock.ramp(min(k, 250 if self.brake is None else self.brake + 250 - k) / 250)

    def check(self, k, enc, raw):
        if self.latched or k != self.last + 10 or k > 27000:
            raise ValueError("handoff clock")
        self.latched = True
        self.last = k
        dock.parked(enc[:30])
        force, hits = readings(enc, raw)
        lane = self.watch.lane
        inventory(force, hits, self.stock, lane)
        a, b, c, u, v = force[self.i]
        if abs(enc[0] - (2 - self.i) * 0.6) > 0.001 or abs(enc[1]) > 0.002:
            raise ValueError("lost lock")
        if a + u < 0.10 or abs(u - v) > EMPTY:
            raise ValueError("no support or blocked tail")
        line = hits[self.i]
        cols = np.flatnonzero(line.any(axis=1))
        if not len(cols) or (np.diff(cols) != 1).any() or not line[cols].all():
            raise ValueError("lost silhouette")
        x = dock.GRID[cols]
        if x[-1] - x[0] > 0.09 or x[-1] >= dock.FIXED[-1]:
            raise ValueError("ambiguous")
        if not k:
            self.loaded = bool(a >= LOAD and v <= EMPTY and not line[SPLIT:].any())
        self.both |= bool(b > EMPTY and c > EMPTY)
        center = float((x[0] + x[-1]) / 2 - dock.ENTRY)
        if self.brake is None and center >= 0.4625:
            self.brake = k
        clear = not line[:SPLIT].any() and a <= EMPTY
        past = bool(clear and x[0] >= dock.ENTRY + 0.205 and u >= LOAD and self.both)
        if past and self.speed(k) == 0 and abs(center - 0.5) <= 0.02:
            self.history = (self.history + [center])[-26:]
        else:
            self.history = []
        # The curtain can clear 30 ms before the load. Preserve the seam state until both release.
        state = self.watch.observe(
            lane,
            valid=True,
            parked=True,
            locked=True,
            reserved=self.loaded,
            clear_path=True,
            rack_empty=bool(clear),
            seam=bool(line[SPLIT - 1].any() or (line[SPLIT:].any() and a > EMPTY)),
            tail=bool(line[SPLIT:].any()),
            past=past,
            still=bool(len(self.history) == 26 and np.ptp(self.history) <= 0.002),
        )
        if state == "fault":
            raise ValueError("unexpected crossing order")
        self.latched = False
        return state
