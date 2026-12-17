"""Offline OpenArm V2, stock dual arm and separate free-block test."""

from pathlib import Path

import mujoco as m
import numpy as np

ENTRY = Path(__file__).parent / "work/quote173/openarm_mujoco/v2/bimanual/bimanual.xml"
SIDES = ("left", "right")


def gap(model, data, side, count):
    return min(
        m.mj_geomDistance(
            model,
            data,
            model.geom(f"finger_inner_{side}_collision_0{i}").id,
            model.geom(f"finger_outer_{side}_collision_0{j}").id,
            1,
            None,
        )
        for i in range(count)
        for j in range(count)
    )


def empty(model):
    data = m.MjData(model)
    print("stock", m.__version__, model.nq, model.nu, model.neq, model.opt.timestep)
    for left, right in [(0, 0), (0.7854, 0), (0, 0), (0, -0.7854), (0, 0)]:
        data.ctrl[7], data.ctrl[15] = left, right
        if left or right or data.time:
            m.mj_step(model, data, 1000)
        else:
            m.mj_step(model, data, 10)
        m.mj_forward(model, data)
        for side in SIDES:
            print(
                "gap",
                round(data.time, 4),
                side,
                left,
                right,
                *[data.joint(f"openarm_{side}_finger_joint{i}").qpos[0] for i in (1, 2)],
                *[gap(model, data, side, n) for n in (1, 2, 5)],
            )


def relative(data, side):
    base = data.body(f"openarm_{side}_ee_base_link")
    return base.xmat.reshape(3, 3).T @ (data.body(side).xpos - base.xpos)


def blocks():
    spec = m.MjSpec.from_file(str(ENTRY))
    for side, y in zip(SIDES, (0.1525, -0.1525), strict=True):
        body = spec.worldbody.add_body(name=side, pos=[0.008, y, -0.559])
        body.add_freejoint()
        body.add_geom(name=side, type=m.mjtGeom.mjGEOM_BOX, size=[0.009, 0.014, 0.008], mass=0.02)
    model = spec.compile()
    data = m.MjData(model)
    m.mj_forward(model, data)
    print("initial", data.contact.geom.tolist(), data.contact.dist.tolist())
    for side in SIDES:
        clearance = min(
            m.mj_geomDistance(model, data, model.geom(side).id, i, 1, None)
            for i in range(model.ngeom - 2)
            if model.geom_contype[i]
        )
        print("clearance", side, clearance)
        if clearance <= 0:
            raise ValueError(side)
    peak = dict.fromkeys(SIDES, 0.0)
    hold = {}
    bilateral = dict.fromkeys(SIDES, 0)
    for step in range(800):
        target = 0.125 if step < 65 else -0.15 if step < 500 else 0.7854
        data.ctrl[7], data.ctrl[15] = target, -target
        m.mj_step(model, data)
        for side in SIDES:
            obj = model.geom(side).id
            pairs = [
                (model.geom(int(a + b - obj)).name, float(c.dist))
                for c in data.contact
                for a, b in [c.geom]
                if obj in (a, b)
            ]
            depth = max([-v for _, v in pairs] + [0.0])
            peak[side] = max(peak[side], depth)
            if 100 <= step < 500 and all(
                any(key in name for name, _ in pairs) for key in ("finger_inner", "finger_outer")
            ):
                bilateral[side] += 1
            if step == 100:
                hold[side] = relative(data, side)
            if step in (0, 50, 65, 100, 250, 499, 550, 799):
                print(
                    "block",
                    step,
                    side,
                    *data.body(side).xpos,
                    data.actuator(f"{side}_finger1_ctrl").force[0],
                    depth,
                    sorted({name for name, _ in pairs}),
                )
            if step == 499:
                print("drift", side, np.linalg.norm(relative(data, side) - hold[side]), bilateral[side])
    print("peak", peak)


if __name__ == "__main__":
    empty(m.MjModel.from_xml_path(str(ENTRY)))
    blocks()
