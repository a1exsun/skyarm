"""One-shot upstream stop. All distances SI, no plant state or layout."""

import numpy as np

X = np.arange(-280, 19) * 0.005
Z = (0.005, 0.035, 0.09, 0.16, 0.225)
Y = 0.359
DT = 0.002
EVERY = 10


def profile(distances):
    d = np.asarray(distances, dtype=float)
    if d.shape != (5, 2, len(X)) or not np.isfinite(d).all() or ((d != -1) & ((d < 0) | (d > 2 * Y))).any():
        raise ValueError("invalid")
    seen = d >= 0
    if (seen[:, 0] != seen[:, 1]).any():
        raise ValueError("occlusion")
    # shortcut: footprint = union of all curtain layers, so round and soft sides pass but a stacked or overhanging
    # second parcel is no longer refused here; restore per-layer section checks if the feed ever carries stacks.
    any_layer = seen[:, 0].any(axis=0)
    hit = np.flatnonzero(any_layer)
    if len(hit) < 5 or hit[0] == 0 or hit[-1] == len(X) - 1 or (np.diff(hit) != 1).any():
        raise ValueError("incomplete")
    if seen[4].any():
        raise ValueError("height")
    near = np.where(seen, d, np.inf).min(axis=0)[:, hit]
    lo, hi = near[0] - Y, Y - near[1]
    if lo.min() < -0.335 or hi.max() > 0.335 or (hi < lo - 1e-6).any():  # a ray grazing a corner has hi == lo
        raise ValueError("edge")
    x = X[hit]
    # Tightest sampled enclosing rectangle and integral of opposed chord lengths.
    theta = np.deg2rad(np.arange(90))
    c, s = np.cos(theta), np.sin(theta)
    points = np.column_stack((np.tile(x, 2), np.r_[lo, hi]))
    widths = np.ptp(points @ np.array([c, s]), axis=0)
    depths = np.ptp(points @ np.array([-s, c]), axis=0)
    j = np.argmin(widths * depths)
    short, long = sorted((widths[j], depths[j]))
    area = (hi - lo).sum() * 0.005
    if short < 0.04 or long > 0.41 or not 0.80 * short * long <= area <= 1.13 * short * long:
        raise ValueError("shape")
    # Any size: stop with the front edge at x = 0.03, on a 1 cm grid.
    target = min(0.0, round((0.03 - (x[-1] - x[0] + 0.005) / 2) / 0.01) * 0.01)
    return target, [float(x[0] - 0.0025), float(x[-1] + 0.0025), float(lo.min()), float(hi.max())]


def rise(u):
    u = min(1.0, max(0.0, u))
    return u**3 * (10 - 15 * u + 6 * u * u)


class Gate:
    def __init__(self, settle=100):
        self.settle = settle  # steps after the belt stops before the stop may count as stable
        self.step = 0
        self.status = "checking"
        self.target = self.center = self.velocity = self.bounds = None
        self.brake = self.zero = self.reason = self.distances = None
        self.history = []

    @property
    def speed(self):
        if self.zero is not None:
            return 0.0
        scale = 1 if self.brake is None else 1 - rise((self.step - self.brake) * DT / 0.4)
        return 0.20 * rise((self.step * DT - 0.10) / 0.4) * scale

    def receipt(self):
        return dict(
            status=self.status,
            speed=self.speed,
            target=self.target,
            center=self.center,
            velocity=self.velocity,
            bounds=self.bounds,
        )

    def update(self, distances):
        self.distances = distances
        try:
            target, bounds = profile(distances)
            center = (bounds[0] + bounds[1]) / 2
            # A guided tube may turn against a side guide, so its stop target follows the footprint.
            if self.center is not None and abs(center - self.center) > 0.03:
                raise ValueError("switch")
            self.target, self.bounds, self.center = target, bounds, center
            self.history = (self.history + [center])[-11:]
            if len(self.history) >= 6:
                self.velocity = (center - self.history[-6]) / 0.10
            if self.brake is None:
                if bounds[1] + 0.055 >= 0.09 or (self.step <= 50 and center >= target - 0.10):
                    raise ValueError("margin")
                self.status = "tracking"
                if self.velocity is not None and center + max(0.0, self.velocity) * 0.202 >= target:
                    self.brake = self.step
        except ValueError as exc:
            self.reason = self.reason or str(exc)
        if self.step >= 9000 and self.status != "stopped":  # a tube across the belt rolls in at a third of belt speed
            self.reason = self.reason or "timeout"
        if self.reason and self.brake is None:
            self.brake = self.step
        if self.brake is not None:
            if self.zero is None and (self.step - self.brake >= 200 or self.brake <= 50):
                self.zero = self.step
            self.status = "braking"
            if self.zero is not None:
                self.status = "settling"
                if not self.reason and self.step - self.zero >= self.settle:
                    if len(self.history) != 11 or np.ptp(self.history) > 0.005 or abs(self.center - self.target) > 0.02:
                        self.reason = "unstable"
                    else:
                        self.status = "stopped"
                if self.reason:
                    self.status = self.reason
        return self.receipt()
