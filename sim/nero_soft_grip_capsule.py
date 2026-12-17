"""One bounded r04 batch. No actuator, belt, external force, or state restoration."""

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
from sim.nero_soft_grip_impulse import CASES, DT, FIELDS, SPEC, classify, foot, nearest, on_face

OUT = Path(__file__).resolve().parent / "out/nero_soft_grip/r04"


def initial(label):
    gap, velocity = CASES[label]
    x = roll.H / 2
    template = roll.scene((x, gap * 1e-6))
    root = ET.fromstring(
        '<mujoco><option timestep=".0005" integrator="implicitfast" cone="elliptic" impratio="10"/>'
        "<worldbody/><tendon/><deformable/></mujoco>"
    )
    world = root.find("worldbody")
    world.extend(template.find("worldbody")[:3])
    root.find("tendon").extend(template.find("tendon")[:3])
    root.find("deformable").append(template.find("deformable")[0])
    body = ET.SubElement(world, "body", name="core", pos=roll.vec(roll.CENTER + [x, 0, 0]))
    ET.SubElement(body, "freejoint")
    ET.SubElement(
        body,
        "geom",
        type="capsule",
        size=roll.vec([roll.R, x]),
        zaxis="1 0 0",
        mass=".055",
        friction=".38 .002 .0001",
        solref=".001 1",
        priority="1",
    )
    xml = ET.tostring(root, encoding="unicode")
    model = m.MjModel.from_xml_string(xml)
    if m.__version__ != "4.1.0" or model.opt.timestep != DT or model.nv != 15 or model.nu or model.ntendon != 3:
        raise ValueError("local patch only")
    np.testing.assert_array_equal(model.dof_jntid[:9], np.arange(9))
    np.testing.assert_array_equal(model.jnt_type[:9], np.full(9, int(m.mjtJoint.mjJNT_SLIDE)))
    np.testing.assert_array_equal(model.jnt_axis[:9], np.tile(np.eye(3), (3, 1)))
    ids = [model.body(f"film{i}").id for i in range(3)]
    np.testing.assert_array_equal(model.dof_bodyid[:9], np.repeat(ids, 3))
    np.testing.assert_array_equal(model.flex_vertbodyid[:3], ids)
    np.testing.assert_array_equal(model.dof_bodyid[9:], np.full(6, model.body("core").id))
    np.testing.assert_allclose(model.body_mass[1:], [0.020 / 3] * 3 + [0.055])
    np.testing.assert_allclose(model.body_ipos[-1], 0)
    data = m.MjData(model)
    if data.time != 0 or data.qvel.any():
        raise ValueError("unexpected initial motion")
    data.qvel[:9] = np.tile(velocity, 3)
    return xml, model, data


def totals(v, weights):
    return np.stack([v[:9].reshape(3, 3).T @ weights[:3], v[9:12] * weights[3]])


def reaction(center, point, world):
    return np.cross(point - center, -world[0]) - world[1]


def rotation(quat):
    matrix = np.empty(9)
    m.mju_quat2Mat(matrix, quat)
    return matrix.reshape(3, 3)


def spin(inertia, principal, body, omega):
    return body @ principal @ (inertia * (principal.T @ omega))


def inspect(model, data, v):
    t = data.flexvert_xpos[:3]
    center = data.xpos[-1]
    half = data.geom_xmat[0].reshape(3, 3)[:, 2] * (roll.H / 2)
    a, b = center - half, center + half
    gap, axis = nearest(t, a, b)
    torque = np.zeros(3)
    flags = []
    rows = []
    net = np.zeros(3)
    forces = np.zeros((data.ncon, 6))
    for i, c in enumerate(data.contact):
        m.mj_contactForce(model, data, i, forces[i])
        if tuple(c.geom) != (0, -1) or tuple(c.flex) != (-1, 0) or c.elem[1] != 0 or c.dim != 3:
            flags.append("index")
            continue
        frame = c.frame.reshape(3, 3)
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
        moment = reaction(center, c.pos, world)
        torque += moment
        if n @ axis == 0 or world[0] @ axis < 0:
            flags.append("projection")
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
                address=int(address),
                world=world.tolist(),
                kind=kind,
                alignment=float(n @ axis),
                gap=float(gap),
                error=float(err),
                native_v=None if vel is None else float(vel @ n),
                geometric_v=None if vel is None else float(vel @ axis),
                force=float(forces[i, 0]),
                projection=float(world[0] @ axis),
                normal_projection=float(forces[i, 0] * (n @ axis)),
                moment=moment.tolist(),
            )
        )
    if gap < -1e-14 and not rows:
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
    constraint = DT * totals(data.qfrc_constraint, np.ones(4))
    before = data.xmat[-1].reshape(3, 3)
    after = rotation(data.qpos[-4:])
    principal = rotation(model.body_iquat[-1])
    inertia = model.body_inertia[-1]
    angular = spin(inertia, principal, after, data.qvel[-3:]) - spin(inertia, principal, before, v[-3:])
    nodal = np.cross(t - center, data.qfrc_constraint[:9].reshape(3, 3)).sum(axis=0)
    return (
        dict(
            flags=flags,
            rows=rows,
            dp=dp.tolist(),
            impulse=impulse.tolist(),
            constraint=constraint.tolist(),
            angular=angular.tolist(),
            moment=torque.tolist(),
            nodal=nodal.tolist(),
            generalized=(before @ data.qfrc_constraint[-3:]).tolist(),
            gap=float(gap),
        ),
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
                "geom_xmat",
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
