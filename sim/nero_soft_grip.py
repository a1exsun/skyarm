"""Nominal PB envelopes and static stock-arm samples. No plant, time integration or actuation."""

from xml.etree import ElementTree as ET

import numpy as np

from sim import feed_cell, nero, nero_outfeed, nero_press

# Dimensions in metres. Station coordinates follow the common dock.
HALF = np.array([0.1575, 0.1125, 0.010])
STOP = -0.10
OPEN = 0.020
HEIGHT = 0.0175
PITCH = 4.8


def layers():
    root = ET.fromstring(feed_cell.build(0, ("pb",), staged=True, material="parcel_v2"))
    bodies = {b.get("name"): b for b in root.findall("worldbody/body")}
    for f in root.findall("deformable/flex"):
        nodes = [bodies[k] for k in f.get("body").split()]
        points = np.array([np.fromstring(n.get("pos"), sep=" ") for n in nodes])
        radius = float(f.get("radius"))
        mass = sum(float(n.find("inertial").get("mass")) for n in nodes)
        yield f.get("name"), len(nodes), mass, points.min(0) - radius, points.max(0) + radius, f.find("contact").attrib


def mesh(arm):
    """Collision vertices in fingertip-midpoint axes, from the stock full opening."""
    tip, turn, _, _ = arm.pose(np.zeros(7))
    model = arm.model
    parts = {}
    for i in np.flatnonzero(model.geom_contype):
        b = model.geom_bodyid[i]
        if model.body(b).name not in ("link7", "gripper_link1", "gripper_link2"):
            continue
        index = model.geom_dataid[i]
        start = model.mesh_vertadr[index]
        v = model.mesh_vert[start : start + model.mesh_vertnum[index]]
        w, x, y, z = model.geom_quat[i]
        h = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
        local = v @ (np.eye(3) + 2 * (w * h + h @ h)).T + model.geom_pos[i]
        world = local @ arm.data.xmat[b].reshape(3, 3).T + arm.data.xpos[b]
        parts[int(i)] = (world - tip) @ turn
    return parts


def end_clearance(parts, degrees, flip):
    """Minimum possible tip centre and lower edge given 10 mm clearance over a flat belt."""
    t = np.deg2rad(degrees)
    vertical = np.array([-np.sin(t), flip * np.cos(t), 0.0])
    lows = {i: float((v @ vertical).min()) for i, v in parts.items()}
    limiting = min(lows, key=lows.get)
    level = 0.010 - lows[limiting]
    return limiting, level, level - 0.010 * np.cos(t)


def pinch(degrees=PITCH, opening=OPEN, height=HEIGHT):
    """Finger 1 touches the near side. Finger 2 points over the top."""
    s, c = np.sin(np.deg2rad(degrees)), np.cos(np.deg2rad(degrees))
    axes = np.array([[-s, 0, -c], [0, -1, 0], [-c, 0, s]])
    tip = np.array([HALF[1] - opening * c, 0.0, height + opening * s])
    return axes, tip


def finger_lows(parts):
    axes, tip = pinch()
    return [
        (tip[2] + ((parts[i] + [0, 0, sign * (nero_press.OPEN - OPEN)]) @ axes[2]).min())
        for i, sign in ((21, 1), (23, -1))
    ]


def demand(mu, mass=0.18):
    if mu <= 0:
        raise ValueError("positive friction required")
    return mass * nero_press.G / (2 * mu)


def wrist_bound(span, rise):
    """Best possible joint 6 over elbow swivel for the fixed active pad and orientation."""
    axes, tip = pinch()
    d = tip + [-span, -STOP, rise - 0.15 - nero.SHOULDER] - nero.TOOL * axes[:, 0]
    r = np.linalg.norm(d)
    a, b = nero.UPPER, nero.FOREARM
    if not abs(a - b) <= r <= a + b:
        raise ValueError("outside wrist sphere")
    cone = np.arccos((r * r + b * b - a * a) / (2 * r * b))
    offset = np.arccos(d @ axes[:, 2] / r)
    return np.pi / 2 - min(np.pi, cone + offset)


def rounded_gap(height):
    """Undeformed PB edge at the longitudinal midline, outside to outside."""
    dz = height - 0.0102
    if abs(dz) > 0.0085:
        raise ValueError("no inner material")
    return HALF[1] - (0.1025 + np.sqrt(0.0085**2 - dz**2))


def solve(a, q, goal, T):
    for _ in range(45):
        tip, R, J, _ = a.pose(q)
        e = np.r_[goal - tip, 0.5 * np.cross(R.T, T.T).sum(axis=0)]
        if abs(e).max() < 1e-8:
            if abs(R - T).max() < 1e-6 and min(np.minimum(q - a.low, a.high - q)) > 0:
                return q
            break
        dq = np.linalg.pinv(J, rcond=1e-5) @ e
        q = q + dq / max(1, abs(dq).max() / 0.25)
    raise ValueError("IK")


def path(span):
    """Nominal envelope, no attachment. Sample contact outwards, then check the reverse approach."""
    arm = nero_press.Arm()
    model = nero_outfeed.fixture(span)
    axes, tip = pinch()
    starts = [np.array([-0.3 * i, 1.3, -i, 1, 1.5, 0, 0]) for i in (1, -1)]
    first = None
    for phase in ("lift", "approach"):
        qs = starts if phase == "lift" else first
        if qs is None:
            return
        for mm in range(0, 121 if phase == "lift" else 31, 5):
            rise = mm * 0.001 if phase == "lift" else 0.0
            gap = mm * 0.001 if phase == "approach" else 0.0
            joints = []
            margins = []
            try:
                for i, sign in enumerate((1, -1)):
                    goal = tip + [-span + gap, -sign * STOP, -0.15 + rise]
                    q = solve(arm, qs[i], goal, axes)
                    qs[i] = q
                    joints.extend([*q, OPEN, -OPEN])
                    _, _, jac, load = arm.pose(q)
                    if not gap:
                        f = np.array([-3.0, 0.0, 0.18 * nero_press.G / 2])
                        load += jac.T @ np.r_[f, np.cross(-OPEN * axes[:, 2], f)]
                    ctrl = q + load / arm.gain
                    margins.append(
                        [
                            min(np.minimum(q - arm.low, arm.high - q)),
                            min(np.minimum(ctrl - arm.low, arm.high - ctrl)),
                            max(abs(load)),
                        ]
                    )
            except ValueError:
                print(phase, "IK failed at mm", mm)
                break
            if first is None:
                first = qs.copy()
            sample = (joints, np.array([STOP, 0, HALF[2] + rise]), HALF)
            yield phase, mm, nero_outfeed.clearance(model, *sample), np.array(margins)
        else:
            if phase == "approach":
                for i, row in enumerate(nero_outfeed.approach(sample)):
                    yield "direct", i, nero_outfeed.clearance(model, *row), None
                for i, u in enumerate(np.linspace(0, 1, 161)):
                    angles = np.array(joints) * u
                    angles[[0, 9]] -= 0.55 * 4 * u * (1 - u)
                    margins = []
                    for q in (angles[:7], angles[9:16]):
                        _, _, _, load = arm.pose(q)
                        ctrl = q + load / arm.gain
                        margins.append(
                            [
                                min(np.minimum(q - arm.low, arm.high - q)),
                                min(np.minimum(ctrl - arm.low, arm.high - ctrl)),
                                max(abs(load)),
                            ]
                        )
                    yield "split", i, nero_outfeed.clearance(model, angles, *sample[1:]), np.array(margins)


def summarize(span):
    rows = list(path(span))
    for phase in ("lift", "approach", "direct", "split"):
        part = [r for r in rows if r[0] == phase]
        if not part:
            continue
        print(span, phase, part[-1][1], {k: round(1000 * min(r[2][k] for r in part), 5) for k in part[0][2]})
        if phase != "direct":
            margins = np.vstack([r[3] for r in part])
            print("joint and control margins, peak torque", margins[:, :2].min(0), margins[:, 2].max())


if __name__ == "__main__":
    for layer in layers():
        print(layer)
    parts = mesh(nero_press.Arm())
    print("finger lows", finger_lows(parts))
    for angle in (0, 5, 10, 15, 20):
        print(angle, [end_clearance(parts, angle, flip) for flip in (-1, 1)])
    print("minimum side forces", [demand(mu) for mu in (0.30, 0.38, 0.565)])
    print("edge gap", rounded_gap(HEIGHT))
    for span in (0.45, 0.64):
        print("joint 6 lower bound", span, [wrist_bound(span, z) for z in (0, 0.05, 0.10, 0.12)])
        summarize(span)
