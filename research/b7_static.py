"""B7 isolated static contact and torque audit."""

import json
from pathlib import Path

import mujoco as m
import numpy as np
from scipy.optimize import linprog

ROOT = Path(__file__).parent / "work"
OPEN = ROOT / "quote173/openarm_mujoco/v2/bimanual/bimanual.xml"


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
    if result["geometry"]:
        result["loads"] = loads(model, data, hits, rot, np.array([0.225, dy, -0.45]))
    print(json.dumps(result), flush=True)


def loads(model, data, hits, rot, center):
    # Each contact is a free 3-vector in world axes. Last two variables are weight and peak finger torque.
    n = 3 * len(hits) + 2
    eye = np.eye(n)
    weight, peak = eye[-2:]
    balance = np.zeros((6, n))
    balance[2] = -weight
    pressure = np.zeros(n)
    joint = np.zeros((model.nv, n))
    facets = []
    angles = np.arange(128) * np.pi / 64
    for i, (name, pos, normal, _, _) in enumerate(hits):
        f = eye[3 * i : 3 * i + 3]
        normal = np.array(normal)
        balance[:3] += f
        balance[3:] += np.cross(np.array(pos) - center, f.T).T
        if "left" in name:
            pressure -= rot[:, 1] @ f
        jac = np.zeros((3, model.nv))
        m.mj_jac(model, data, jac, None, np.array(pos), model.geom(name).bodyid[0])
        joint += jac.T @ f
        a = np.cross(normal, [0, 0, 1])
        a /= np.linalg.norm(a)
        b = np.cross(normal, a)
        directions = np.outer(np.cos(angles), a) + np.outer(np.sin(angles), b)
        facets.append((directions @ f, normal @ f))
    groups = [[i] for i in range(7)] + [[7, 8]] + [[i] for i in range(9, 16)] + [[16, 17]]
    assert [g[0] for g in groups] == model.actuator_trnid[:, 0].tolist()
    assert np.all(model.actuator_gear[:, 0] == 1) and np.all(model.jnt_actfrclimited)
    bias = np.array([(data.qfrc_bias - data.qfrc_passive)[g].sum() for g in groups])
    action = np.array([joint[g].sum(axis=0) for g in groups])
    indices = model.actuator_trnid[:, 0]
    servo = model.actuator_gainprm[:, 0, None] * (model.actuator_ctrlrange - data.qpos[indices, None])
    limits = np.stack([servo, model.actuator_forcerange, model.jnt_actfrcrange[indices]])
    low = limits[:, :, 0].max(axis=0)
    high = limits[:, :, 1].min(axis=0)
    out = dict(bias=bias.tolist(), low=low.tolist(), high=high.tolist(), cases=[])
    for mu in (0.3, 0.6):
        for bound, factor in (("inner", np.cos(np.pi / 128)), ("outer", 1.0)):
            cone = np.vstack([t - mu * factor * p for t, p in facets])

            def solve(objective, mode="all", fixed=True, h=None, cone=cone):
                rows = list(cone)
                rhs = [0.0] * len(rows)
                for j, t in enumerate(action):
                    if mode == "free":
                        break
                    if mode == "relax" and j in (7, 15):
                        rows.extend([t - peak, -t - peak])
                        rhs.extend([-bias[j], bias[j]])
                    else:
                        rows.extend([t, -t])
                        rhs.extend([high[j] - bias[j], bias[j] - low[j]])
                eq = list(balance)
                y = [0.0] * 6
                if fixed:
                    eq.append(weight)
                    y.append(2.5 * 9.81)
                if h is not None:
                    eq.append(pressure)
                    y.append(h)
                ans = linprog(
                    objective, rows, rhs, eq, y, bounds=[(None, None)] * (n - 2) + [(0, None)] * 2, method="highs-ds"
                )
                if ans.status == 2:
                    return None
                if not ans.success:
                    raise RuntimeError(ans.message)
                return ans.x

            demand = solve(pressure, "free")
            maximum = solve(-weight, fixed=False)
            relaxed = solve(peak, "relax")
            x = solve(pressure)
            row = dict(
                mu=mu,
                bound=bound,
                required=float(pressure @ demand),
                mass=float(weight @ maximum / 9.81),
                max_mass_pressure=float(pressure @ maximum),
                max_mass_tau=(bias + action @ maximum).tolist(),
                min_finger=None if relaxed is None else float(peak @ relaxed),
                interval=None,
            )
            if x is not None:
                lo = float(pressure @ x)
                hi = float(pressure @ solve(-pressure))
                mid = solve(peak, "relax", h=(lo + hi) / 2)
                tau = bias + action @ mid
                assert np.all(tau <= high + 1e-7) and np.all(tau >= low - 1e-7)
                forces = mid[:-2].reshape(-1, 3)
                normal = np.array([hit[2] for hit in hits])
                fn = (forces * normal).sum(axis=1)
                margin = mu * fn - np.linalg.norm(forces - fn[:, None] * normal, axis=1)
                residual = float(abs(balance @ mid).max())
                assert residual < 1e-7 and (bound == "outer" or min(margin) > -1e-7)
                row.update(
                    interval=[lo, hi],
                    tau=tau.tolist(),
                    forces=forces.tolist(),
                    fn=fn.tolist(),
                    residual=residual,
                    margin=margin.tolist(),
                )
            out["cases"].append(row)
    return out


if __name__ == "__main__":
    for shift, degrees in ((0, 0), (0.025, 0), (0, 10)):
        pose([350, 250, 200], shift, degrees)
