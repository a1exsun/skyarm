"""One stock s01 approach block, retaining engine contact order and the original failure."""

import io
import json

import mujoco as m
import numpy as np

from sim import nero, nero_soft_grip_trial
from sim.pb_live import face_distance

ROOT = nero_soft_grip_trial.OUT
OUT = ROOT.parent / "n01"
DIGESTS = {
    "plan.json": "35e81f1b8c2b34310b7e995624308a40bb804aa66ade14c061f6ce871c9ba985",
    "scene.xml": "b774e07092948f5a6207d16ec60779bc5e65fa7e1246f5b163cdb8e64c9446e4",
    "press/model.npz": "4b239ea92b5129adfe2997f9934fe89c72a8b0a4a1bdffd7799a36a231aa23db",
    "press/00000.npz": "bf8a2a66172ba5fe48033c6de52541e1f5e2b7a9782062b18c69e3c2a193de35",
}


def difference(a, b):
    if a.shape != b.shape or a.dtype != b.dtype:
        return "shape or dtype"
    if a.tobytes() == b.tobytes():
        return None
    return int(np.flatnonzero(np.frombuffer(a.tobytes(), np.uint8) != np.frombuffer(b.tobytes(), np.uint8))[0])


def jacobian(model, data, index):
    c = data.contact[index]
    if c.efc_address < 0:
        return np.empty((0, model.nv))
    rows = np.zeros((c.dim, model.nv))
    for i in range(c.dim):
        j = c.efc_address + i
        if m.mj_isSparse(model):
            start = data.efc_J_rowadr[j]
            s = slice(start, start + data.efc_J_rownnz[j])
            rows[i, data.efc_J_colind[s]] = data.efc_J[s]
        else:
            rows[i] = data.efc_J.reshape(-1, model.nv)[j]
    return rows


def capture(station):
    model, data = station.model, station.data
    phase, goals, targets = next(nero_soft_grip_trial.program(3.0))
    if phase != "approach" or model.nflexvert != 105 or model.opt.timestep != 0.0005:
        raise ValueError("wrong phase or plant")
    spec = nero_soft_grip_trial.SPEC
    state = np.empty((251, m.mj_stateSize(model, spec)))
    m.mj_getState(model, data, state[0], spec)
    log = {}
    extra = {}
    for k, target in enumerate(targets[:250]):
        for side, row in zip(nero.SIDES, target.reshape(2, 8), strict=True):
            station.command(side, row[:7], row[7])
        for key in ("qpos", "qvel", "ctrl"):
            log.setdefault(key, []).append(getattr(data, key).copy())
        station.step()
        c = data.contact
        for key in nero_soft_grip_trial.FIELDS:
            log.setdefault("contact_" + key, []).append(getattr(c, key).copy())
        force = np.empty((data.ncon, 6))
        for j in range(data.ncon):
            m.mj_contactForce(model, data, j, force[j])
        log.setdefault("contact_force", []).append(force)
        if k == 33:
            for j in np.flatnonzero((c.elem == [92, 5]).all(1)):
                extra[f"jac_{j}"] = jacobian(model, data, int(j))
        m.mj_getState(model, data, state[k + 1], spec)
        stable = all(difference(log["contact_" + key][-1], getattr(c, key)) is None for key in ("elem", "pos"))
        log.setdefault("stable", []).append(stable)
        for key in ("ncon", "nefc", "time"):
            log.setdefault(key, []).append(getattr(data, key))
        for key in ("efc_force", "flexvert_xpos", "xpos", "xquat", "actuator_force", "solver_niter"):
            log.setdefault(key, []).append(getattr(data, key).copy())
        log.setdefault("warnings", []).append(data.warning.number.copy())
        if data.warning.number.any():
            break
    n = len(log["ncon"])
    arrays = {
        key: np.concatenate(rows) if key.startswith("contact_") or key == "efc_force" else np.array(rows)
        for key, rows in log.items()
    }
    return (
        arrays
        | extra
        | dict(
            goal=goals[:n],
            target=targets[:n],
            state=state[: n + 1],
            final_qpos=data.qpos.copy(),
            final_qvel=data.qvel.copy(),
            final_t=np.asarray(data.time),
        )
    )


def residual(triangles, point, expected):
    return abs(face_distance(triangles, point) - abs(expected))


def audit():
    with np.load(OUT / "native.npz", allow_pickle=False) as block:
        a = dict(block)
    with np.load(ROOT / "press/00000.npz", allow_pickle=False) as original:
        print(
            "field byte mismatches", {k: d for k in original.files if (d := difference(original[k], a[k])) is not None}
        )
    with np.load(ROOT / "press/model.npz", allow_pickle=False) as model:
        faces = model["flex_elem"].reshape(-1, 3)
        base = model["dual_body_pos"][model["flex_vertbodyid"]]
    nodes = a["flexvert_xpos"]
    after = np.vstack([a["qpos"][1:], a["final_qpos"]])
    print("steps, rows, stable, clock", len(nodes), sum(a["ncon"]), a["stable"].all(), a["time"][-1])
    for q in (a["qpos"], after):
        print("cache error m", abs(nodes - (base + q[:, :315].reshape(nodes.shape))).max())
    step = np.repeat(np.arange(len(nodes)), a["ncon"])
    address = a["contact_efc_address"]
    offset = np.r_[0, a["nefc"]].cumsum()[step]
    derived = nero_soft_grip_trial.forces(np.where(address < 0, -1, address + offset), a["contact_dim"], a["efc_force"])
    print("force mismatch rows", np.count_nonzero((derived != a["contact_force"]).any(1)))
    err = np.zeros(len(step))
    for side in (0, 1):
        for layer, tri, r in ((0, faces[:136], 0.0005), (1, faces[136:] + 70, 0.0085)):
            ids = np.flatnonzero(a["contact_flex"][:, side] == layer)
            for mask in (True, False):
                ix = ids[(a["contact_elem"][ids, side] >= 0) == mask]
                p = a["contact_pos"][ix]
                expected = r + a["contact_dist"][ix] / 2
                if mask:
                    triangles = nodes[step[ix, None], tri[a["contact_elem"][ix, side]]]
                    e = residual(triangles, p, expected)
                else:
                    vertices = a["contact_vert"][ix, side]
                    if np.any(vertices < 0):
                        raise ValueError("missing vertex")
                    v = nodes[step[ix], vertices + 70 * layer]
                    e = abs(np.linalg.norm(v - p, axis=1) - abs(expected))
                err[ix] = np.maximum(err[ix], e)
    bad = np.flatnonzero(err > 0.001)
    print("bad rows", len(bad), "peak", err.max(initial=0))
    if not len(bad):
        return
    j = bad[0]
    k = step[j]
    index = j - a["ncon"][:k].sum()
    print("first", k, index, err[j], address[j])
    for key in ("elem", "pos", "dist", "frame", "force"):
        print(key, a["contact_" + key][j])
    if k != 33 or f"jac_{index}" not in a:
        return
    frame = a["contact_frame"][j].reshape(3, 3)
    force = a["contact_force"][j]
    print("world force, torque", force.reshape(2, 3) @ frame)
    for sign, tri, r in ((-1, faces[[92]], 0.0005), (1, faces[141:143] + 70, 0.0085)):
        point = a["contact_pos"][j] + sign * frame[0] * (r + a["contact_dist"][j] / 2)
        print("projected", point, tri, face_distance(nodes[k, tri], point[None]))
    jac = a[f"jac_{index}"]
    nodal = (force[: len(jac)] @ jac)[:315].reshape(-1, 3)
    ids = np.flatnonzero(np.linalg.norm(nodal, axis=1) > 1e-14)
    print("loaded nodes", ids, nodal[ids])


def main():
    for name, digest in DIGESTS.items():
        if nero_soft_grip_trial.digest(ROOT / name) != digest:
            raise ValueError(name)
    plan = json.loads((ROOT / "plan.json").read_text())
    if plan["version"] != m.__version__ or plan["stock"] != nero.MANIFEST:
        raise ValueError("version")
    OUT.mkdir()
    arrays = capture(nero.Station((ROOT / "scene.xml").read_text()))
    buffer = io.BytesIO()
    np.savez_compressed(buffer, **arrays)
    if buffer.tell() > 40 * 2**20:
        raise ValueError("budget")
    file = OUT / "native.npz"
    with file.open("xb") as f:
        f.write(buffer.getbuffer())
    print(file.stat().st_size, nero_soft_grip_trial.digest(file))
    audit()


if __name__ == "__main__":
    main()
