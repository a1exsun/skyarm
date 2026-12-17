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


def fixture():
    # Union over all carriage offsets. Includes the frame and drives below the support plane.
    def block(name, lo, hi):
        a, b = np.array(lo), np.array(hi)
        pos, size = (" ".join(map(str, v)) for v in ((a + b) / 2, (b - a) / 2))
        return f'<geom name="{name}" type="box" pos="{pos}" size="{size}"/>'

    edge = centers("A")[-1] + PITCH / 2
    blocks = block("rack", (NOSE, -edge, -1), (NOSE + LENGTH, edge, 0))
    blocks += block("feed", (-20, -0.36, -1), (END, 0.36, 0))
    for i, y in enumerate((0.45, -0.45)):
        blocks += block(f"post{i}", (-POST, y - POST, -1), (POST, y + POST, 0.15))
    return nero.build(f"<mujoco><worldbody>{blocks}</worldbody></mujoco>").compile()


def clearance(model, joints, center, half):
    """Check static fixture, nonadjacent arm pairs and a nominal parcel via mesh separating planes."""
    data = m.MjData(model)
    data.qpos[:] = joints  # policy: allow B2 private -- private empty arms for static distance queries
    m.mj_fwdPosition(model, data)
    gaps = dict(fixture=1.0, arms=1.0, parcel=1.0, finger=1.0)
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


if __name__ == "__main__":
    model = fixture()
    for side in nero.SIDES:
        print(side, check(model, probe(side)))
    for kind in nero_press.BOXES:
        for sign in (-1, 1):
            print(kind, sign, check(model, press(kind, sign)))
