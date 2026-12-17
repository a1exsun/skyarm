"""Offline stock XML only."""

from pathlib import Path

import mujoco as m
import numpy as np


def static_fk(model):
    data = m.MjData(model)
    ids = [model.body(f"gripper_link{i}").geomadr[0] + 1 for i in (1, 2)]
    for q in (0, 0.01, 0.025, 0.05):
        data.qpos[-2:] = [q, -q]  # policy: allow B2 private -- static FK only
        m.mj_forward(model, data)
        line = np.zeros(6)
        print(q, ids, m.mj_geomDistance(model, data, *ids, 1, line), line, data.ncon, data.contact.geom)


def empty_cycle(model):
    data = m.MjData(model)
    for target in (0.05, 0):
        data.ctrl[-1] = target
        for step in range(500):
            m.mj_step(model, data)
            if step in (0, 24, 49, 99, 249, 499):
                print(data.time, data.qpos[-2:], data.actuator_force[-1], data.ncon, data.qpos[:7])


if __name__ == "__main__":
    path = Path(__file__).parent / "work/grip8e1/a/mujoco/agilex_arm/agilex_nero/nero_arm.xml"
    model = m.MjModel.from_xml_path(str(path))
    print(m.__version__, model.nq, model.nu, model.opt.timestep, model.neq)
    print(model.actuator_ctrlrange[-1], model.actuator_forcerange[-1])
    static_fk(model)
    empty_cycle(model)
