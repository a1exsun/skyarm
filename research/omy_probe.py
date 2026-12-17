"""Stock OMY-F3M single arm, isolated free block."""

from pathlib import Path

import mujoco as m
import numpy as np

ENTRY = Path(__file__).parent / "work/quote173/open_manipulator/open_manipulator_description/mujoco/omy/omy.xml"


def trial(model, loaded, target=1.13515):
    data = m.MjData(model)
    m.mj_forward(model, data)
    ids = [int(model.body("rh_p12_rn_" + name).geomadr[0]) for name in ("r2", "l2")]
    print(
        "model",
        m.__version__,
        model.nq,
        model.nu,
        model.neq,
        model.opt.timestep,
        ids,
        data.ncon,
        m.mj_geomDistance(model, data, *ids, 1, None),
    )
    obj = model.ngeom - 1
    if loaded:
        clearance = min(m.mj_geomDistance(model, data, obj, i, 1, None) for i in range(obj) if model.geom_contype[i])
        print("clearance", clearance)
        if clearance <= 0:
            raise ValueError(clearance)
    peak = 0.0
    count = 0
    start = np.zeros(3)
    for step in range(3000):
        data.ctrl[6] = target if step < 1500 else 0
        m.mj_step(model, data)
        if loaded:
            pairs = [(int(a + b - obj), float(c.dist)) for c in data.contact for a, b in [c.geom] if obj in (a, b)]
            peak = max(peak, *[-v for _, v in pairs], 0.0)
            base = data.body("rh_p12_rn_base")
            offset = base.xmat.reshape(3, 3).T @ (data.body("sample").xpos - base.xpos)
            if step == 100:
                start = offset.copy()
            if 100 <= step < 1500 and set(ids).issubset({i for i, _ in pairs}):
                count += 1
            if step == 1499:
                print("drift", np.linalg.norm(offset - start), count)
            if step in (0, 20, 40, 100, 500, 1499, 1600, 1800):
                print("sample", step, *data.body("sample").xpos, pairs)
        if step in (0, 100, 500, 1499, 1600, 2999):
            print("gap", step, m.mj_geomDistance(model, data, *ids, 1, None), data.actuator_force[6], data.qpos[6])
    print("peak", peak)


if __name__ == "__main__":
    trial(m.MjModel.from_xml_path(str(ENTRY)), False)
    spec = m.MjSpec.from_file(str(ENTRY))
    body = spec.worldbody.add_body(name="sample", pos=[0, -0.343, 0.769])
    body.add_freejoint()
    body.add_geom(type=m.mjtGeom.mjGEOM_BOX, size=[0.05325, 0.008, 0.024], mass=0.02)
    trial(spec.compile(), True)
    trial(spec.compile(), True, 0.05)
