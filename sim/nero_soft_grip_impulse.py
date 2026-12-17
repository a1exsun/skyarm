"""One bounded r02 batch. No actuator, belt, external force, or state restoration."""

import hashlib
import io
import json
import shutil
import time
from pathlib import Path
from xml.etree import ElementTree as ET

import mujoco as m
import numpy as np

from sim import nero_soft_grip_roll as roll

OUT = Path(__file__).resolve().parent / "out/nero_soft_grip/r02"
DT = 0.0005
CASES = {"rest": (0, (0, 0, 0)), "in": (5, (0, 0, -0.01)), "out": (-5, (0, 0, 0.01)), "slide": (-5, (0, 0.01, 0))}
FIELDS = (
    "geom",
    "flex",
    "elem",
    "vert",
    "pos",
    "dist",
    "frame",
    "dim",
    "efc_address",
    "exclude",
    "friction",
    "solref",
    "solimp",
)
SPEC = m.mjtState.mjSTATE_INTEGRATION


def initial(label):
    gap, velocity = CASES[label]
    root = roll.scene((roll.H / 2, gap * 1e-6))
    root.find("option").attrib.update(integrator="implicitfast", cone="elliptic", impratio="10")
    xml = ET.tostring(root, encoding="unicode")
    model = m.MjModel.from_xml_string(xml)
    if m.__version__ != "4.1.0" or model.opt.timestep != DT or model.nv != 39 or model.nu or model.ntendon != 75:
        raise ValueError("local patch only")
    np.testing.assert_array_equal(model.dof_jntid[:9], np.arange(9))
    np.testing.assert_array_equal(model.jnt_type[:9], np.full(9, int(m.mjtJoint.mjJNT_SLIDE)))
    np.testing.assert_array_equal(model.jnt_axis[:9], np.tile(np.eye(3), (3, 1)))
    ids = [model.body(f"film{i}").id for i in range(3)]
    np.testing.assert_array_equal(model.dof_bodyid[:9], np.repeat(ids, 3))
    np.testing.assert_array_equal(model.flex_vertbodyid[:3], ids)
    np.testing.assert_array_equal(model.dof_bodyid[9:], np.repeat([model.body(f"roll{i}").id for i in range(5)], 6))
    data = m.MjData(model)
    if data.time != 0 or data.qvel.any():
        raise ValueError("unexpected initial motion")
    data.qvel[:9] = np.tile(velocity, 3)
    return xml, model, data


def foot(p, a, b):
    d = b - a
    return a + d * np.clip((p - a) @ d / (d @ d), 0, 1)


def on_face(p, t):
    a, b, c = t
    n = np.cross(b - a, c - a)
    n /= np.linalg.norm(n)
    q = p - n * ((p - a) @ n)
    if all(np.cross(v - u, q - u) @ n >= 0 for u, v in zip(t, np.roll(t, -1, axis=0), strict=True)):
        return q
    return min(
        (foot(p, u, v) for u, v in zip(t, np.roll(t, -1, axis=0), strict=True)), key=lambda x: np.linalg.norm(x - p)
    )


def nearest(t, a, b):
    pairs = [(on_face(v, t), v) for v in (a, b)]
    axis = b - a
    n = np.cross(t[1] - t[0], t[2] - t[0])
    if n @ axis:
        ratio = (t[0] - a) @ n / (n @ axis)
        p = a + axis * ratio
        if 0 <= ratio <= 1 and np.linalg.norm(p - on_face(p, t)) < 1e-14:
            return -roll.R - roll.FILM, np.zeros(3)
    for u, v in zip(t, np.roll(t, -1, axis=0), strict=True):
        pairs.append((u, foot(u, a, b)))
        r, s = np.linalg.lstsq(np.stack((v - u, -axis), axis=1), a - u, rcond=None)[0]
        if 0 <= r <= 1 and 0 <= s <= 1:
            pairs.append((u + r * (v - u), a + s * axis))
    p, q = min(pairs, key=lambda pair: np.linalg.norm(pair[0] - pair[1]))
    d = np.linalg.norm(p - q)
    return d - roll.R - roll.FILM, (p - q) / d if d else np.zeros(3)


def classify(n, axis, wrench):
    if not np.isfinite(np.r_[n, axis, wrench]).all():
        return "invalid"
    if not np.linalg.norm(axis):
        return "crossed"
    sign = "reverse" if n @ axis < 0 else "forward"
    return sign + ("_loaded" if np.any(wrench) else "_zero")


def totals(v, weights):
    return np.stack([v[:9].reshape(3, 3).T @ weights[:3], v[9:].reshape(5, 6)[:, :3].T @ weights[3:]])


def inspect(model, data, v):
    t = data.flexvert_xpos[:3]
    ends = data.flexvert_xpos[3:]
    geometry = [nearest(t, a, b) for a, b in zip(ends[:-1], ends[1:], strict=True)]
    seen = set()
    flags = []
    rows = []
    net = np.zeros(3)
    forces = np.zeros((data.ncon, 6))
    for i, c in enumerate(data.contact):
        m.mj_contactForce(model, data, i, forces[i])
        if set(c.flex) != {0, 1}:
            flags.append("other")
            continue
        side = int(c.flex[0])
        j = int(c.elem[1 - side])
        if not 0 <= j < 4 or c.elem[side] != 0:
            flags.append("index")
            continue
        seen.add(j)
        gap, axis = geometry[j]
        frame = c.frame.reshape(3, 3) * (2 * side - 1)
        n = frame[0]
        world = forces[i].reshape(2, 3) @ frame
        net += world[0]
        kind = classify(n, axis, forces[i])
        if not kind.startswith("forward"):
            flags.append(kind)
        address = c.efc_address
        vel = None
        if address >= 0:
            vel = data.efc_vel[address : address + 3] @ frame
            if not np.array_equal(forces[i, : c.dim], data.efc_force[address : address + c.dim]):
                flags.append("basis")
        a, b = ends[j : j + 2]
        err = max(
            abs(np.linalg.norm(c.pos - on_face(c.pos, t)) - abs(roll.FILM + c.dist / 2)),
            abs(np.linalg.norm(c.pos - foot(c.pos, a, b)) - abs(roll.R + c.dist / 2)),
        )
        if err > 0.001 or c.dist < -0.001:
            flags.append("geometry")
        if gap > 1e-14 and np.any(forces[i]):
            flags.append("separated_load")
        rows.append(
            dict(
                index=i,
                segment=j,
                kind=kind,
                alignment=float(n @ axis),
                gap=float(gap),
                error=float(err),
                native_v=None if vel is None else float(vel @ n),
                geometric_v=None if vel is None else float(vel @ axis),
                force=float(forces[i, 0]),
                projection=float(world[0] @ axis),
                normal_projection=float(forces[i, 0] * (n @ axis)),
                moment=np.cross(c.pos - ends[0], -world[0]).tolist(),
            )
        )
    for j, (gap, axis) in enumerate(geometry):
        if gap < -1e-14 and j not in seen:
            flags.append("missing")
        if gap < -0.001 or not axis.any():
            flags.append("penetration")
    if data.warning.number.any() or data.solver_niter.max(initial=0) >= model.opt.iterations:
        flags.append("solver")
    if not data.ncon and data.qfrc_constraint.any():
        flags.append("unexplained")
    masses = model.body_mass[1:]
    p = np.stack([totals(w, masses) for w in (v, data.qvel)])
    dp = p[1] - p[0] - DT * np.outer([sum(masses[:3]), sum(masses[3:])], model.opt.gravity)
    impulse = DT * np.stack((net, -net))
    constraint = DT * totals(data.qfrc_constraint, np.ones(8))
    return (
        dict(flags=flags, rows=rows, dp=dp.tolist(), impulse=impulse.tolist(), constraint=constraint.tolist()),
        forces,
        p,
    )


def advance(label, folder, deadline):
    xml, model, data = initial(label)
    path = folder / f"{label}.xml"
    path.write_text(xml)
    state = np.empty((2, m.mj_stateSize(model, SPEC)))
    with (folder / f"{label}.jsonl").open("x") as ledger:
        for k in range(100):
            if time.monotonic() > deadline or shutil.disk_usage(folder).free < 30 * 2**30 + 2**20:
                raise RuntimeError("resource limit")
            v = data.qvel.copy()
            m.mj_getState(model, data, state[0], SPEC)
            m.mj_step(model, data)
            m.mj_getState(model, data, state[1], SPEC)
            record, force, p = inspect(model, data, v)
            arrays = {"contact_" + key: getattr(data.contact, key) for key in FIELDS}
            for key in (
                "qpos",
                "qvel",
                "qfrc_constraint",
                "qfrc_passive",
                "efc_force",
                "efc_vel",
                "ten_length",
                "ten_velocity",
                "xpos",
                "xquat",
                "flexvert_xpos",
                "solver_niter",
            ):
                arrays[key] = getattr(data, key)
            spring = (
                -(data.ten_length - model.tendon_lengthspring[:, 0]) * model.tendon_stiffness
                - data.ten_velocity * model.tendon_damping
            )
            buf = io.BytesIO()
            np.savez(buf, **arrays, state=state, force=force, momentum=p, spring=spring, warnings=data.warning.number)
            if buf.tell() > 64000:
                raise RuntimeError("frame limit")
            file = folder / f"{label}-{k:03d}.npz"
            record.update(k=k, file=file.name, sha256=hashlib.sha256(buf.getbuffer()).hexdigest())
            line = json.dumps(record, allow_nan=False)
            if len(line) > 8000:
                raise RuntimeError("ledger limit")
            with file.open("xb") as out:
                out.write(buf.getbuffer())
            print(line, file=ledger, flush=True)
            if record["flags"]:
                break
    print(label, k + 1, record["flags"], flush=True)


def main():
    deadline = time.monotonic() + 54
    if shutil.disk_usage(OUT.parent).free < 30 * 2**30 + 32 * 2**20:
        raise RuntimeError("reserve")
    OUT.mkdir()
    for label in CASES:
        advance(label, OUT, deadline)


if __name__ == "__main__":
    main()
