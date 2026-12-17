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


def clearance(model, joints, center, half):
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
        if "overhead" in gaps:
            gaps["overhead"] = min(gaps["overhead"], float(1.30 - center[2] - xyz[:, 2].max()))
        gap = np.max(np.maximum(xyz.min(0), -xyz.max(0)) - half)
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


if __name__ == "__main__":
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
