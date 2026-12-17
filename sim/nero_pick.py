"""Public RGB-D pick candidate and stock single-arm trajectories. No parcel identity or actuator permit."""

import math

import numpy as np

from perception.belt_select import clicks, select_ramp
from sim.nero import MOUNTS, SIDES, reach
from sim.nero_press import Arm, local

DT = 0.002
OPEN = 0.05


def review(rgb, depth, focal, receipt, click=None):
    points = clicks(depth)
    if click is None:
        if len(points) != 1:
            return dict(click=None, pose=None, confirmed=False, reasons=["non_unique"])
        click = points[0]
    result = select_ramp(rgb, depth, focal, click, receipt)
    if len(points) != 1:
        result["reasons"].append("non_unique")
    p = result["pose"]
    if p and "edge_m" in p:
        if p["edge_m"] < 0.020:
            result["reasons"].append("near_edge")
        if not (0.035 <= p["width"] <= p["length"] <= 0.080 and 0.035 <= p["height"] <= 0.065):
            result["reasons"].append("grip_size")
    return result


def alarm(q, fingers, force, target, width, loaded):
    if not np.isfinite([*q, *fingers, force]).all():
        return "signal_lost"
    if np.max(abs(q - target)) > 0.35:
        return "tracking"
    if loaded and (abs(fingers[0] - fingers[1] - width) > 0.012 or force > -2):
        return "empty_or_lost"
    return None


def path(arm, side, p):
    """Solve the entire vertical stroke in the empty arm base frame before the approach."""
    base = np.array(MOUNTS[side][0])
    park = reach(side, (0, base[1] / 3, 0.25))
    x, y = p["x"], p["y"]
    q = reach(side, (x, y, 0.11))
    _, initial, _, _ = arm.pose(q)
    yaw = math.radians(p["yaw"])
    slide = local(side, (-math.sin(yaw), math.cos(yaw), 0))
    down = np.array([0.0, 0.0, -1.0])
    if p["period"] == 90 and abs(initial[:, 2] @ slide) < math.sqrt(0.5):
        slide = np.cross(down, slide)
    if initial[:, 2] @ slide < 0:
        slide = -slide
    turn = np.column_stack((down, np.cross(slide, down), slide))
    stroke = []
    for z in np.linspace(0.11, 0.012, 50):
        point = np.array([x, y, z])
        q = arm.follow(q, local(side, point - base), turn, reach(side, point))
        stroke.append(q)
    points = np.vstack([park, stroke])
    margin = float(np.minimum(points - arm.low, arm.high - points).min())
    if margin < 0.005 or np.max(abs(np.diff(stroke, axis=0))) > 0.05:
        raise ValueError("joint limit or discontinuity")
    return margin, park, np.array(stroke)


def plan(result):
    if result["reasons"] or not result["confirmed"] or not result["pose"]:
        return {}, None
    arm = Arm()
    checks, paths = {}, {}
    for side in SIDES:
        try:
            margin, park, stroke = path(arm, side, result["pose"])
            checks[side] = dict(margin=margin)
            paths[side] = (park, stroke)
        except ValueError as exc:
            checks[side] = dict(reject=str(exc))
    if not paths:
        return checks, None
    side = max(paths, key=lambda s: checks[s]["margin"])
    return checks, (side, *paths[side])


def commands(park, stroke):
    """Piecewise linear interpolation between 2 mm IK knots, with a smooth clock and settled tail."""
    home = np.zeros(7)
    hover, low, high = stroke[0], stroke[-1], stroke[9]
    opening = 0.0
    for phase, seconds, knots, end in (
        ("ready", 3, [home, park], OPEN),
        ("hover", 2, [park, hover], OPEN),
        ("reach", 1.5, stroke, OPEN),
        ("close", 1.5, [low, low], 0.0),
        ("raise", 2, stroke[:8:-1], 0.0),
        ("hold", 10, [high, high], 0.0),
        ("lower", 2, stroke[9:], 0.0),
        ("release", 1.5, [low, low], OPEN),
        ("retreat", 1.5, stroke[::-1], OPEN),
        ("park", 2, [hover, park], OPEN),
        ("home", 3, [park, home], 0.0),
        ("rest", 0.5, [home, home], 0.0),
    ):
        steps = round(seconds / DT)
        for i in range(1, steps + 1):
            u = min(1.0, i / (0.8 * steps))
            u = u * u * (3 - 2 * u)
            v = u * (len(knots) - 1)
            j = min(int(v), len(knots) - 2)
            q = knots[j] + (v - j) * (knots[j + 1] - knots[j])
            loaded = phase in ("raise", "hold", "lower") or (phase == "close" and i == steps)
            yield phase, q, opening + u * (end - opening), loaded
        opening = end
