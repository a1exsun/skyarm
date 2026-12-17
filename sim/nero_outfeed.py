"""Offline stock-arm geometry for a proposed dock. No plant, sensors, actuation or time integration."""

import mujoco as m
import numpy as np

from sim import nero, nero_pick, nero_press

LANES = "ABCDQ"
PITCH, WIDTH = 0.60, 0.54
END, NOSE, LENGTH = 0.09, 0.11, 18.0
POST = 0.065
DROP = 0.34
TURN = np.array([[-1.0, 0, 0], [0, 0, 1], [0, 1, 0]])


def centers(choice):
    """Five +x belts on the same y carriage. Fixed comparison uses C aligned."""
    if choice not in tuple(LANES):
        raise ValueError("unknown dock")
    return (np.arange(5) - LANES.index(choice)) * PITCH


def wrist_radius(kind, x, rise):
    """Distance to the wrist centre from the shoulder with the registered horizontal press."""
    _, width, _, _, height, _ = nero_press.BOXES[kind]
    _, y, z = nero.MOUNTS["left"][0]
    return np.linalg.norm([x, y - width / 2 - nero.TOOL, z + nero.SHOULDER - height - rise])


def bounds(model):
    """Shoulder to wrist interval from the stock elbow limit."""
    limit = max(abs(model.joint("left_joint4").range))
    a, b = nero.UPPER, nero.FOREARM
    return np.sqrt(a * a + b * b + 2 * a * b * np.cos(limit)), a + b


def fixture(span=0.45):
    # Union over all carriage offsets. Includes the frame and drives below the support plane.
    def block(name, lo, hi):
        a, b = np.array(lo), np.array(hi)
        pos, size = (" ".join(map(str, v)) for v in ((a + b) / 2, (b - a) / 2))
        return f'<geom name="{name}" type="box" pos="{pos}" size="{size}"/>'

    edge = centers("A")[-1] + PITCH / 2
    blocks = block("rack", (NOSE, -edge, -1), (NOSE + LENGTH, edge, 0))
    blocks += block("feed", (-20, -0.36, -1), (END, 0.36, 0))
    for i, y in enumerate((span, -span)):
        blocks += block(f"post{i}", (-POST, y - POST, -1), (POST, y + POST, 0.15))
    mounts = {s: ((0, y, 0.15), nero.MOUNTS[s][1]) for s, y in zip(nero.SIDES, (span, -span), strict=True)}
    if span != 0.45:
        blocks += block("overhead", (-1, -1, 1.30), (1, 1, 1.55))
    return nero.build(f"<mujoco><worldbody>{blocks}</worldbody></mujoco>", mounts).compile()


def clearance(model, joints, center, half, neighbor=None, faces=None):
    """Check static fixture, nonadjacent arm pairs and a nominal parcel via mesh separating planes."""
    data = m.MjData(model)
    data.qpos[:] = joints  # policy: allow B2 private -- private empty arms for static distance queries
    m.mj_fwdPosition(model, data)
    gaps = dict(fixture=1.0, arms=1.0, parcel=1.0, finger=1.0)
    if m.mj_name2id(model, m.mjtObj.mjOBJ_GEOM, "overhead") >= 0:
        gaps["overhead"] = 2.0
    bodies = model.geom_bodyid
    active = np.flatnonzero(model.geom_contype)
    for g in active:
        body = bodies[g]
        if not body:
            continue
        name = model.body(body).name
        for h in active[active < g]:
            other = bodies[h]
            if not other:
                if name.endswith("base_link") and model.geom(h).name.startswith("post"):
                    continue  # fixed mounting interface
                key = "fixture"
            else:
                if other in (body, model.body_parentid[body]) or (int(other) << 16) + body in model.exclude_signature:
                    continue
                key = "arms"
            gaps[key] = min(gaps[key], m.mj_geomDistance(model, data, g, h, 0.1, None))
        mesh = model.geom_dataid[g]
        start = model.mesh_vertadr[mesh]
        vertices = model.mesh_vert[start : start + model.mesh_vertnum[mesh]]
        xyz = vertices @ data.geom_xmat[g].reshape(3, 3).T + data.geom_xpos[g] - center
        if faces is not None and "gripper_link" in name and name.startswith("left" if joints[7] else "right"):
            rot = data.xmat[body].reshape(3, 3)
            if abs(rot[0, 2]) < 0.99999:
                raise ValueError("finger normal")
            local = (xyz + center - data.xpos[body]) @ rot
            plane = np.unique(np.round(xyz[np.abs(local[:, 2]) < 1e-6] * 1000, 5), axis=0)
            yz = plane[:, 1:]
            y, z = (yz - yz.mean(0)).T
            order = np.argsort(np.arctan2(z, y))
            area = abs(np.dot(y[order], np.roll(z[order], 1)) - np.dot(z[order], np.roll(y[order], 1))) / 2
            if np.max(abs(yz)) > 30 or area < 200 or np.max(abs(abs(plane[:, 0]) - 30)) > 0.002:
                raise ValueError("pad spill or wrong gap")
            faces.append((plane.min(0), plane.max(0), float(area)))
        if "overhead" in gaps:
            gaps["overhead"] = min(gaps["overhead"], float(1.30 - center[2] - xyz[:, 2].max()))
        gap = np.max(np.maximum(xyz.min(0), -xyz.max(0)) - half)
        if neighbor is not None:
            delta = xyz + center - neighbor
            gaps["vertex"] = min(gaps.get("vertex", 1.0), float(abs(delta).max(axis=1).min() - 0.03))
            separation = np.max(np.maximum(delta.min(0), -delta.max(0)) - 0.03)
            gaps["neighbor"] = min(gaps.get("neighbor", 1.0), float(separation))
        key = "finger" if "gripper_link" in name else "parcel"
        gaps[key] = min(gaps[key], float(gap))
    return gaps


def probe(side):
    """Nominal 60 mm cube, vertical strokes from the public candidate planner and fixed-yaw transfer."""
    arm = nero_press.Arm()
    pose = dict(x=0.0, y=0.0, yaw=0.0, period=90)
    _, _, stroke = nero_pick.path(arm, side, pose)
    q = stroke[9]
    _, turn, _, _ = arm.pose(q)
    end = 0.20
    transfer = []
    for x in np.linspace(0, end, 41):
        tip = np.array([x, 0, 0.092])
        q = arm.follow(q, nero_press.local(side, tip - nero.MOUNTS[side][0]), turn, stroke[9])
        transfer.append(q)
    # The redundant arm can reach the same pose in different configurations. Continue from the transfer.
    descent = []
    for z in np.linspace(0.092, 0.012, 41):
        tip = np.array([end, 0, z])
        q = arm.follow(q, nero_press.local(side, tip - nero.MOUNTS[side][0]), turn, q)
        descent.append(q)
    path = np.vstack((stroke[:8:-1], transfer, descent))
    if np.max(abs(np.diff(path, axis=0))) > 0.05:
        raise ValueError("discontinuous probe path")
    for q in path:
        tip, actual, _, _ = arm.pose(q)
        if np.max(abs(actual - turn)) > 1e-6:
            raise ValueError("probe rotation")
        x, y, z = nero_press.local("right" if side == "left" else "left", tip) + nero.MOUNTS[side][0]
        moving = [*q, 0.03, -0.03]
        yield (moving + [0.0] * 9 if side == "left" else [0.0] * 9 + moving), [x, y, z + 0.018], np.full(3, 0.03)


def press(kind, sign):
    """Independent vertical strokes. The two endpoints are deliberately NOT joined."""
    length, width, height, _, level, branch = nero_press.BOXES[kind]
    arm = nero_press.Arm()
    branch = np.array(branch) * (nero_press.MIRROR if sign < 0 else 1)
    q = branch
    x = -nero_press.STOP if sign < 0 else DROP
    for rise in np.linspace(0, nero_press.RISE, 66):
        tip = np.array([x, width / 2, level + rise])
        q = arm.follow(q, nero_press.local("left", tip - nero.MOUNTS["left"][0]), TURN, branch)
        joints = []
        for side, angles in zip(nero.SIDES, (q, q * nero_press.MIRROR), strict=True):
            at, turn, _, _ = arm.pose(angles)
            expected = tip * [1, 1 if side == "left" else -1, 1]
            if (
                np.linalg.norm(at - nero_press.local(side, expected - nero.MOUNTS[side][0])) > 1e-5
                or np.linalg.norm(turn[:, 0] - TURN[:, 0]) > 1e-5
            ):
                raise ValueError("press mismatch")
            joints.extend([*angles, 0.05, -0.05])
        yield joints, [x, 0, height / 2 + rise], np.array([length, width, height]) / 2


def check(model, samples):
    rows = [clearance(model, *sample) for sample in samples]
    return {k: round(1000 * min(row[k] for row in rows), 4) for k in rows[0]}


def segment(start, end):
    steps = int(np.ceil(np.linalg.norm(np.subtract(end, start)) / 0.005))
    return np.linspace(start, end, steps + 1)[1:]


def solve(arm, kind, span, waypoints, q, turn):
    """Left tool continuation with the stock mirror, checked in both independent local frames."""
    length, width, height, mass, level, _ = nero_press.BOXES[kind]
    half = np.array([length, width, height]) / 2
    for x, z, gap in waypoints:
        goal = np.array([width / 2 + gap - span, -x, z + level - 0.15])
        q = arm.follow(q, goal, turn, q)
        joints = []
        margins = []
        for sign, angles in ((1, q), (-1, q * nero_press.MIRROR)):
            tip, axes, jac, load = arm.pose(angles)
            if np.linalg.norm(tip - goal * [1, sign, 1]) > 1e-6 or np.linalg.norm(axes - turn) > 1e-6:
                raise ValueError("wrong finger frame")
            force = np.array([-nero_press.PRESS, 0, mass * nero_press.G / 2]) if gap == 0 else np.zeros(3)
            torque = load + jac[:3].T @ force
            ctrl = angles + torque / arm.gain
            low, high = arm.model.actuator_ctrlrange[:7].T
            reserve = arm.model.jnt_actfrcrange[:7, 1] - abs(torque)
            margins.append(
                [
                    min(np.minimum(angles - arm.low, arm.high - angles)),
                    min(np.minimum(ctrl - low, high - ctrl)),
                    min(reserve),
                ]
            )
            joints.extend([*angles, 0.05, -0.05])
        yield (joints, [x, 0, z + height / 2], half), np.min(margins, axis=0)


def arch(kind, sign):
    """Rise on the registered branch, then follow an elliptic arc above the shoulder."""
    _, _, _, _, _, branch = nero_press.BOXES[kind]
    x = -0.30 if sign < 0 else DROP
    q = np.array(branch) * (nero_press.MIRROR if sign < 0 else 1)
    peak = 0.50
    points = [(x, 0, 0), *segment((x, 0, 0), (x, 0.13, 0))]
    for u in np.linspace(0, np.pi / 2, 151)[1:]:
        points.append((x * np.cos(u), 0.13 + (peak - 0.13) * np.sin(u), 0))
    samples = []
    try:
        for _, margin in solve(nero_press.Arm(), kind, 0.45, points, q, TURN):
            samples.append(margin)
    except ValueError as exc:
        return points[len(samples)], np.min(samples, axis=0), str(exc)
    return "center", np.min(samples, axis=0)


def transfer(kind, span=0.64):
    """Continue out from one common midpoint. Reverse the upstream half for execution order."""
    arm = nero_press.Arm()
    turn = TURN @ np.diag([1, -1, -1])
    q = np.array([0.0, 0.6, 0, 2, 0, 0, -1])
    halves = []
    for x in (-nero_press.STOP, DROP):
        mid = (0, 0.13, 0)
        high = (x, 0.13, 0)
        down = (x, 0, 0)
        points = [mid, *segment(mid, high), *segment(high, down), *segment(down, (x, 0, 0.06))]
        halves.append(list(solve(arm, kind, span, points, q, turn)))
    rows = halves[0][::-1] + halves[1][1:]
    samples, margins = zip(*rows, strict=True)
    jump = np.max(abs(np.diff([s[0] for s in samples], axis=0)))
    return samples, np.array(margins), jump


def approach(sample):
    """Empty arm from zero to lateral standoff. Swing around the parcel before closing in."""
    joints, center, half = sample
    arm = nero_press.Arm()
    for u in np.linspace(0, 1, 161):
        angles = np.array(joints) * (([u + 3 * u * (1 - u)] + [u] * 6 + [1, 1]) * 2)
        for q in (angles[:7], angles[9:16]):
            _, _, _, load = arm.pose(q)
            ctrl = q + load / arm.gain
            if (
                np.any(ctrl < arm.low)
                or np.any(ctrl > arm.high)
                or np.any(abs(load) > arm.model.jnt_actfrcrange[:7, 1])
            ):
                raise ValueError("empty approach limit")
        yield angles, center, half


def verify(kind, model):
    samples, margins, jump = transfer(kind)
    down = [i for i, (_, c, h) in enumerate(samples) if c[2] == h[2]]
    contacts = [down[len(down) // 2 - 1], down[len(down) // 2]]
    print(kind, len(samples), jump, margins.min(0), margins[contacts])
    stroke = check(model, samples)
    print("stroke", stroke)
    if stroke.pop("finger") < -0.002 or min(stroke.values()) < 10:
        raise ValueError("stroke clearance")
    for endpoint in (samples[0], samples[-1]):
        gaps = check(model, approach(endpoint))
        print("approach", gaps)
        if min(gaps.values()) < 10:
            raise ValueError("approach clearance")
    if jump > 0.03 or np.min(margins) <= 0:
        raise ValueError("infeasible transfer")


def cube(span, side, offset, tilt, height=0.041, reverse=False):
    """Move a nominal cube with a fixed horizontal closing axis. Offset is towards the working arm."""
    sign = 1 if side == "left" else -1
    arm = nero_press.Arm()
    s, c = np.sin(np.deg2rad(tilt)), np.cos(np.deg2rad(tilt))
    turn = np.array([[-s, c, 0], [0, 0, -1], [-c, -s, 0]])
    seed = np.array([0.0, 1.5, 0, 0.8, 0, 0, 0])
    if reverse:
        turn = turn @ np.diag([1, -1, -1])
        seed[[2, 4]] = 1.6
    q = seed
    end = min(offset, 0.18)
    # x, distance towards arm, bottom, hover above grasp, half opening.
    knots = [
        (0, offset, 0, 0.08, 0.05),
        (0, offset, 0, 0, 0.05),
        (0, offset, 0, 0, 0.03),
        (0, offset, 0.08, 0, 0.03),
        (0.20, end, 0.08, 0, 0.03),
        (0.20, end, 0, 0, 0.03),
        (0.20, end, 0, 0, 0.05),
        (0.20, end, 0, 0.08, 0.05),
    ]
    rows = []
    margins = []
    for start, stop in zip(knots[:-1], knots[1:], strict=True):
        for x, y, z, hover, width in ([start] if not rows else []) + list(segment(start, stop)):
            goal = np.array([y - span - 0.005 * s, -sign * x, z + height - 0.005 * c + hover - 0.15])
            q = arm.follow(q, goal, turn, q)
            tip, axes, jac, load = arm.pose(q)
            if np.linalg.norm(axes - turn) > 1e-6 or np.linalg.norm(tip - goal) > 1e-6:
                raise ValueError("wrong cube frame")
            if width == 0.03:
                weight = np.array([0, 0, 0.18 * nero_press.G])
                load += jac.T @ np.r_[weight, np.cross([0.005 * s, 0, 0.03 - height + 0.005 * c], weight)]
            ctrl = q + load / arm.gain
            margins.append(
                min(np.minimum(q - arm.low, arm.high - q).min(), np.minimum(ctrl - arm.low, arm.high - ctrl).min())
            )
            rows.append((q, [x, sign * y, z + 0.03], width))
    first, last = rows[0], rows[-1]
    rows = (
        [(first[0] * u, first[1], 0.05) for u in np.linspace(0, 1, 61)[:-1]]
        + rows
        + [(last[0] * u, last[1], 0.05) for u in np.linspace(1, 0, 61)[1:]]
    )
    samples = []
    for q, center, width in rows:
        moving = [*q, width, -width]
        joints = moving + [0.0] * 9 if sign == 1 else [0.0] * 9 + moving
        samples.append((joints, center, np.full(3, 0.03)))
    return samples, min(margins), np.max(abs(np.diff([r[0] for r in rows], axis=0)))


def inspect_cube(model, span, side, offset, tilt, height=0.041, distance=0.15):
    samples, margin, jump = cube(span, side, offset, tilt, height)
    neighbor = np.array([-distance, offset if side == "left" else -offset, 0.03])
    rows = [clearance(model, *row, neighbor) for row in samples]
    gaps = {k: round(1000 * min(row[k] for row in rows), 4) for k in rows[0]}
    gaps["open"] = round(
        1000
        * min(
            row["finger"] for row, sample in zip(rows, samples, strict=True) if max(sample[0][7], sample[0][16]) == 0.05
        ),
        4,
    )
    print(span, side, offset, tilt, len(samples), margin, jump, gaps)
    return gaps, margin, jump


def pad(model, span, tilt, height, side):
    """Recover the two opposed inner mesh faces with the tool at the pick point."""
    samples, _, _ = cube(span, side, 0 if tilt else 0.30, tilt, height)
    index = 7 if side == "left" else 16
    joints, center, half = next(sample for sample in samples if sample[0][index] == 0.03)
    faces = []
    clearance(model, joints, center, half, faces=faces)
    if len(faces) != 2:
        raise ValueError("expected both pads")
    print("faces mm", faces)


def tails():
    """Five equal-offset cosine bends, with independent fixed discharge centers."""
    length = 8.0
    for lane in LANES:
        shift = centers(lane)[2]
        slope = np.pi * shift / (2 * length)
        stretch = length * np.mean(np.hypot(1, slope * np.sin(np.pi * (np.arange(1000) + 0.5) / 1000)) - 1)
        spacing = PITCH / np.hypot(1, slope)
        if spacing < WIDTH + 0.04:
            raise ValueError("insufficient lateral room")
        print(lane, shift, spacing, stretch)


def shared():
    tails()
    for span, height in ((0.64, 0.041), (0.63, 0.030)):
        model = fixture(span)
        pad(model, span, 60, height, "left")
        for side in nero.SIDES:
            for offset, tilt in [(0, 60), (0.30, 0)] if span == 0.64 else [(0, 60)]:
                gaps, margin, jump = inspect_cube(model, span, side, offset, tilt, height)
                if gaps.pop("finger") < -0.002 or min(gaps.values()) < 10 or jump > 0.04 or margin <= 0:
                    raise ValueError("cube clearance or limit")
        if span == 0.63:
            for kind in nero_press.BOXES:
                samples, margins, jump = transfer(kind, span)
                print("alternate", kind, margins.min(0), jump, check(model, samples))
        else:
            pad(model, span, 0, height, "right")
            samples, _, _ = cube(span, "left", 0, 60, height)
            low = next(s for s in samples if s[0][7] == 0.03)
            opened = ([*low[0][:7], 0.05, -0.05] + [0.0] * 9, low[1], low[2])
            close = clearance(model, *opened, neighbor=np.array([-0.082, 0, 0.03]))
            print("near neighbor", close)
            if close["vertex"] >= 0:
                raise ValueError("missed upstream collision")
            for side in nero.SIDES:
                try:
                    alternative, _, _ = cube(span, side, 0, 60, reverse=True)
                except ValueError as exc:
                    print("reversed", side, exc)
                else:
                    print("reversed", side, check(model, alternative[::10]))
            for angle in (45, 60):
                test, _, _ = cube(span, "left", 0, angle, 0.030)
                place = next(s for s in reversed(test) if s[0][7] == 0.03)
                print("centered", angle, check(model, [place]))


if __name__ == "__main__":
    shared()
    model = fixture()
    for side in nero.SIDES:
        print(side, check(model, probe(side)))
    for kind in nero_press.BOXES:
        for sign in (-1, 1):
            print(kind, sign, check(model, press(kind, sign)))
    wide = fixture(0.64)
    for kind in nero_press.BOXES:
        for sign in (-1, 1):
            print(kind, sign, arch(kind, sign))
        verify(kind, wide)
