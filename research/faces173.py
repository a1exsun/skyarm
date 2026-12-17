"""Stock gripper surface audit. Static end poses only."""

import json
from pathlib import Path

import mujoco as m
import numpy as np

ROOT = Path(__file__).parent / "work"
OPEN = ROOT / "quote173/openarm_mujoco/v2/bimanual/bimanual.xml"
OMY = ROOT / "quote173/open_manipulator/open_manipulator_description/mujoco/omy/omy.xml"
NERO = ROOT / "grip8e1/a/mujoco/agilex_arm/agilex_nero/nero_arm.xml"


def fk(model, q):
    data = m.MjData(model)
    data.qpos[:] = q  # policy: allow B2 private -- isolated static FK
    m.mj_forward(model, data)
    return data


def points(model, data, i):
    j = model.geom_dataid[i]
    start = model.mesh_vertadr[j]
    v = model.mesh_vert[start : start + model.mesh_vertnum[j]]
    return v @ data.geom_xmat[i].reshape(3, 3).T + data.geom_xpos[i]


def ranges(model, data, body, origin, axis):
    out = []
    for i in np.flatnonzero(model.geom_bodyid == model.body(body).id):
        if model.geom_type[i] != m.mjtGeom.mjGEOM_MESH:
            continue
        v = (points(model, data, i) - origin) @ axis
        out.append(
            [
                model.geom(i).name or model.mesh(model.geom_dataid[i]).name,
                bool(model.geom_contype[i]),
                float(v.min()),
                float(v.max()),
            ]
        )
    return out


def single(path, body, axis):
    model = m.MjModel.from_xml_path(str(path))
    q = model.qpos0.copy()
    if path == NERO:
        q[-2:] = [0.03, -0.03]
    data = fk(model, q)
    print(json.dumps({"body": body, "axis": axis, "ranges": ranges(model, data, body, np.zeros(3), axis)}))


def pose(size, dy, yaw):
    length, width, height = np.array(size) / 1000
    angle = np.deg2rad(yaw)
    c, s = np.cos(angle), np.sin(angle)
    rot = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
    c, s = np.cos(-0.32), np.sin(-0.32)
    goal = rot @ np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])
    spec = m.MjSpec.from_file(str(OPEN))
    spec.worldbody.add_geom(
        name="carton",
        type=m.mjtGeom.mjGEOM_BOX,
        pos=[0.225, dy, -0.55 + height / 2],
        quat=[np.cos(angle / 2), 0, 0, np.sin(angle / 2)],
        size=[length / 2, width / 2, height / 2],
    )
    model = spec.compile()
    q = np.array([0.0, 0, 0, 0.85, 0, -0.53, 0, 0.5, 0.5, 0, 0, 0, 0.85, 0, 0.53, 0, -0.5, -0.5])
    targets = {}
    for side, sign in [("left", 1), ("right", -1)]:
        targets[side] = np.array([0.225, dy, -0.373]) + rot @ [-0.045, sign * (width / 2 + 0.064242), 0]
    for iteration in range(81):
        data = fk(model, q)
        residual = []
        update = np.zeros_like(q)
        for side, start in [("left", 0), ("right", 9)]:
            palm = data.body(f"openarm_{side}_ee_base_link")
            diff = goal @ palm.xmat.reshape(3, 3).T
            quat = np.empty(4)
            m.mju_mat2Quat(quat, diff.ravel())
            w = np.empty(3)
            m.mju_quat2Vel(w, quat, 1.0)
            v = targets[side] - palm.xpos
            residual.append([float(np.linalg.norm(v)), float(np.rad2deg(np.linalg.norm(w)))])
            jac = np.zeros((6, model.nv))
            m.mj_jacBody(model, data, jac[:3], jac[3:], palm.id)
            j = jac[:, start : start + 7]
            update[start : start + 7] = j.T @ np.linalg.solve(j @ j.T + 0.00001 * np.eye(6), np.r_[v, w])
        if max(r[0] for r in residual) < 1e-8 and max(r[1] for r in residual) < 1e-5 or iteration == 80:
            break
        q = np.clip(q + np.clip(update, -0.18, 0.18), *model.jnt_range.T)
    box = model.geom("carton").id
    hits = []
    other = []
    sides = set()
    for contact in data.contact:
        a, b = map(int, contact.geom)
        if box not in (a, b):
            other.append([model.geom(a).name, model.geom(b).name, float(contact.dist)])
            continue
        name = model.geom(a + b - box).name
        normal = contact.frame[:3] * (1 if b == box else -1)
        side = "left" if "left" in name else "right"
        inward = rot[:, 1] * (-1 if side == "left" else 1)
        error = float(np.degrees(np.arccos(np.clip(normal @ inward, -1, 1))))
        hits.append([name, contact.pos.tolist(), normal.tolist(), error, float(contact.dist)])
        if name.startswith("finger_") and error <= 5 and contact.dist >= -0.0001:
            sides.add(side)
        else:
            other.append(name)
    floor = min(
        float(points(model, data, i)[:, 2].min()) + 0.55
        for i in range(model.ngeom)
        if i != box and model.geom_contype[i]
    )
    result = dict(
        size=size,
        dy=dy,
        yaw=yaw,
        iterations=iteration,
        q=q.tolist(),
        errors=residual,
        hits=hits,
        other=other,
        floor=floor,
        geometry=bool(
            len(sides) == 2 and not other and floor >= 0 and all(v <= 1e-5 and w <= 0.01 for v, w in residual)
        ),
    )
    if dy == yaw == 0:
        result["left"] = ranges(
            model, data, "openarm_left_ee_inner_finger", data.body("openarm_left_ee_base_link").xpos, rot[:, 1]
        )
    print(json.dumps(result))


if __name__ == "__main__":
    single(OMY, "rh_p12_rn_r2", [1, 0, 0])
    single(NERO, "gripper_link1", [0, 1, 0])
    for size in ([230, 170, 70], [400, 290, 140]):
        for dy, yaw in ((0, 0), (0.025, 0), (0, 10)):
            pose(size, dy, yaw)
