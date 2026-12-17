"""Independent fixed-table stock arm benchmark."""

import json
from pathlib import Path

import mujoco as m
import numpy as np

ROOT = Path(__file__).parent / "work"
# source, palm, fingers, table top, moving joints, clear, approach, pickup, lifted, gripper actuator, open, close
ARMS = {
    "open": (
        "quote173/openarm_mujoco/v2/bimanual/bimanual.xml",
        "openarm_left_ee_base_link",
        ("openarm_left_ee_inner_finger", "openarm_left_ee_outer_finger"),
        (0.142, 0.1525, -0.579),
        [0, 3, 5],
        [0.78, 1.56, -0.77],
        [0.33, 1.37, -0.78],
        [0.095, 0.774, -0.5],
        [0.235, 1.112, -0.698],
        7,
        0.7854,
        0.155,
    ),
    "omy": (
        "quote173/open_manipulator/open_manipulator_description/mujoco/omy/omy.xml",
        "rh_p12_rn_base",
        ("rh_p12_rn_r2", "rh_p12_rn_l2"),
        (0.203, -0.369, 0.592),
        [1, 2, 3],
        [0.19, 0.578, -0.768],
        [0.19, 0.578, -0.768],
        [-0.0044, 1.16267, -1.15827],
        [0.0757, 0.89637, -0.97207],
        6,
        0,
        0.595,
    ),
    "nero": (
        "grip8e1/a/mujoco/agilex_arm/agilex_nero/nero_arm.xml",
        "link7",
        ("gripper_link1", "gripper_link2"),
        (-0.395, 0, 0.073),
        [1, 3, 6],
        [0.35, 1.28, 1.51],
        [0.36, 1.31, 1.31],
        [0.46, 1.48, 1.0416],
        [0.408, 1.42, 1.154],
        7,
        0.05,
        0.024,
    ),
}
FRICTION = [1, 0.005, 0.0001]


def trial(name, shape, adjust=False):
    source, palm, fingers, top, axes, clear, approach, pick, lift, grip, opened, closed = ARMS[name]
    spec = m.MjSpec.from_file(str(ROOT / source))
    spec.worldbody.add_geom(
        name="bench",
        type=m.mjtGeom.mjGEOM_BOX,
        pos=np.array(top) - [0, 0, 0.01],
        size=[0.06, 0.033, 0.01],
        friction=FRICTION,
    )
    body = spec.worldbody.add_body(name="piece", pos=np.array(top) + [0, 0, 0.0302])
    body.add_freejoint()
    body.add_geom(
        name="piece",
        type=m.mjtGeom.mjGEOM_BOX if shape == "box" else m.mjtGeom.mjGEOM_CYLINDER,
        size=[0.03] * 3,
        mass=0.18,
        friction=FRICTION,
    )
    model = spec.compile()
    data = m.MjData(model)
    m.mj_forward(model, data)
    table = model.geom("bench").id
    obj = model.geom("piece").id
    ids = {model.body(f).id for f in fingers}
    if obj in data.contact.geom or table in data.contact.geom or not np.allclose(model.opt.gravity, [0, 0, -9.81]):
        raise ValueError("initial intersection or gravity")
    piece = data.body("piece")
    base = data.body(palm)
    initial = min(
        m.mj_geomDistance(model, data, obj, i, 2, None)
        for i in range(model.ngeom)
        if i not in (obj, table) and model.geom_contype[i]
    )
    if initial <= 0:
        raise ValueError(initial)
    log = {"arm": name, "shape": shape, "initial_m": initial, "close": closed, "dt": model.opt.timestep, "rows": []}
    peak = pad = slip = held = rest = high = 0
    lowest = 1.0
    table_hit = False
    ref = None
    floor_peak = 0.0
    # Diagnostic second return point, 4% of the commanded lift above pickup.
    back = np.array(pick) + 0.04 * (np.array(lift) - pick) if adjust else pick
    phases = [
        ("clear", 2, clear, opened),
        ("above", 1, approach, opened),
        ("reach", 1.5, pick, opened),
        ("close", 2, pick, closed),
        ("raise", 1.5, lift, closed),
        ("hold", 10, lift, closed),
        ("lower", 1.5, back, closed),
        ("release", 2, back, opened),
        ("retreat", 1.5, approach, opened),
    ]
    for phase, seconds, angles, target in phases:
        prev = data.ctrl.copy()
        goal = prev.copy()
        goal[axes] = angles
        goal[grip] = target
        steps = round(seconds / model.opt.timestep)
        for k in range(steps):
            u = min(1, (k + 1) / (steps * 0.8))
            data.ctrl[:] = prev + (goal - prev) * (u * u * (3 - 2 * u))
            m.mj_step(model, data)
            touch = set()
            for contact in data.contact:
                a, b = map(int, contact.geom)
                if obj in (a, b):
                    other = a + b - obj
                    touch.add(other)
                    peak = max(peak, -float(contact.dist))
                    if model.geom_bodyid[other] in ids:
                        pad = max(pad, -float(contact.dist))
                elif table in (a, b):
                    table_hit = True
            both = ids.issubset({model.geom_bodyid[i] for i in touch})
            x = piece.xpos
            z = piece.xmat[6:]
            depth = 0.03 * (abs(z).sum() if shape == "box" else abs(z[2]) + np.linalg.norm(z[:2]))
            bottom = float(x[2] - top[2] - depth)
            if table in touch:
                floor_peak = max(floor_peak, -bottom)
            high = max(high, bottom)
            if phase == "hold":
                delta = base.xmat.reshape(3, 3).T @ (x - base.xpos)
                if ref is None:
                    ref = delta.copy()
                slip = max(slip, float(np.linalg.norm(delta - ref)))
                lowest = min(lowest, bottom)
                if both and table not in touch and bottom >= 0.02:
                    held += 1
            rest = rest + 1 if touch == {table} and np.linalg.norm(x[:2] - top[:2]) <= 0.01 else 0
            if k == steps - 1 or (phase == "hold" and k % round(1 / model.opt.timestep) == 0):
                log["rows"].append(
                    [
                        phase,
                        round(data.time - model.opt.timestep, 5),
                        *np.round(x, 7).tolist(),
                        round(bottom, 7),
                        bool(both),
                        table in touch,
                        round(float(data.actuator_force[grip]), 5),
                    ]
                )
            if phase == "hold" and held != k + 1:
                break
        if phase == "hold" and held != steps:
            break
    log.update(
        adjusted=adjust,
        floor_peak=floor_peak,
        peak=peak,
        pad=pad,
        high=high,
        minimum=lowest,
        held=held,
        slip=slip,
        rest=rest,
        table_hit=table_hit,
        passed=bool(
            held == round(10 / model.opt.timestep)
            and slip <= 0.001
            and max(peak, floor_peak) <= 0.001
            and not table_hit
            and rest >= round(0.5 / model.opt.timestep)
        ),
    )
    print(json.dumps(log), flush=True)


if __name__ == "__main__":
    for arm in ARMS:
        for kind in ("box", "cylinder"):
            trial(arm, kind)
    for kind in ("box", "cylinder"):
        trial("open", kind, True)
