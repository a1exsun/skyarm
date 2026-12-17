"""Sparse read-only s01 witnesses and stock-arm static envelope samples, SI units."""

import json

import numpy as np

from sim import nero_outfeed, nero_press, nero_soft_grip, nero_soft_grip_score
from sim.pb_live import face_distance

CANDIDATE = (17.0, 0.027, 0.014)


def witness(triangles, point, index, expected):
    distances = face_distance(triangles, point[None])
    nearest = int(distances.argmin())
    return nearest, distances[index], distances[nearest], abs(distances[index] - expected)


def sample():
    folder = nero_soft_grip_score.OUT / "press"
    rows = [json.loads(line) for line in (folder / "ledger.jsonl").read_text().splitlines()]
    with nero_soft_grip_score.read(folder, rows[0]) as model:
        faces = model["flex_elem"].reshape(-1, 3)
        parts = nero_soft_grip_score.fingers(model)
    for start, steps in ((0, [33]), (14250, [14454]), (15750, [15999]), (16250, [16483, 16498]), (18000, [18000])):
        row = rows[1 + start // 250]
        if row["first"] != start:
            raise ValueError("wrong block")
        with nero_soft_grip_score.read(folder, row) as z:
            offsets = np.r_[0, z["ncon"]].cumsum()
            for step in steps:
                i = step - start
                sl = slice(*offsets[i : i + 2])
                nodes = z["flexvert_xpos"][i]
                normals = z["contact_frame"][sl].reshape(-1, 3, 3)
                forces = z["contact_force"][sl, :3]
                if step == 33:
                    (j,) = np.flatnonzero((z["contact_elem"][sl] == [92, 5]).all(1))
                    point = z["contact_pos"][sl][j]
                    d = z["contact_dist"][sl][j]
                    print(step, point, d, normals[j, 0], forces[j])
                    for f, idx, r in ((faces[:136], 92, 0.0005), (faces[136:] + 70, 5, 0.0085)):
                        print(idx, f[idx], witness(nodes[f], point, idx, r + d / 2))
                    continue
                geom = z["contact_geom"][sl, 0]
                rot = nero_soft_grip_score.rotations(z["xquat"][i])
                for sign, g, edge, core in ((1, 24, 39, 89), (-1, 48, 31, 85)):
                    b = parts[g][0]
                    tip = z["xpos"][i, b]
                    local = (nodes[edge] - tip) @ rot[b]
                    mate = geom == g + 2
                    vertical = (forces[mate] * normals[mate, :, 2]).sum()
                    print(
                        step,
                        sign,
                        "edge/core/tip yz mm",
                        np.round(np.array([nodes[edge], nodes[core], tip])[:, 1:] * 1000, 3),
                    )
                    print(
                        "edge local mm",
                        local * 1000,
                        "top mm",
                        nodes[:70, 2].max() * 1000 + 0.5,
                        "raw N1 N2 Fz2",
                        forces[geom == g, 0].sum(),
                        forces[mate, 0].sum(),
                        vertical,
                    )


def levels(parts, pose):
    angle, opening, height = pose
    axes, tip = nero_soft_grip.pinch(angle, opening, height)
    return np.array(
        [
            tip[2] + ((parts[g] + [0, 0, s * (nero_press.OPEN - opening)]) @ axes[2]).min()
            for g, s in ((21, 1), (23, -1))
        ]
    )


def sweep(span, pose=CANDIDATE):
    angle, opening, height = pose
    axes, tip = nero_soft_grip.pinch(angle, opening, height)
    arm = nero_press.Arm()
    fixture = nero_outfeed.fixture(span)
    center = np.array([nero_soft_grip.STOP, 0, 0.0102])
    half = nero_soft_grip.HALF
    qs = [np.array([-0.3 * i, 1.3, -i, 1, 1.5, 0, 0]) for i in (1, -1)]
    # From 30 mm standoff through 2 mm nominal gathering, then a 20 mm vertical test.
    for gap, rise in [(x, 0) for x in range(30, -3, -1)] + [(-2, z) for z in range(1, 21)]:
        joints = []
        for j, side in enumerate((1, -1)):
            goal = tip + [gap / 1000 - span, -side * center[0], rise / 1000 - 0.15]
            qs[j] = nero_soft_grip.solve(arm, qs[j], goal, axes)
            joints.extend([*qs[j], opening, -opening])
        if gap == 30:
            for u in np.linspace(0, 1, 81, endpoint=False):
                q = np.array(joints) * u
                q[[0, 9]] -= 2.2 * u * (1 - u)
                yield "split", nero_outfeed.clearance(fixture, q, center, half)
        yield "outside" if gap >= 0 else "gather", nero_outfeed.clearance(fixture, joints, center, half)


if __name__ == "__main__":
    sample()
    mesh = nero_soft_grip.mesh(nero_press.Arm())
    for pose in ((4.8, 0.02, 0.0175), (4.8, 0.025, 0.014), CANDIDATE):
        print(pose, levels(mesh, pose), nero_soft_grip.rounded_gap(pose[2]))
    for mount in (0.45, 0.64):
        rows = list(sweep(mount))
        for phase in ("split", "outside", "gather"):
            group = [r for label, r in rows if phase == label]
            print(mount, phase, {k: round(1000 * min(r[k] for r in group), 5) for k in group[0]})
