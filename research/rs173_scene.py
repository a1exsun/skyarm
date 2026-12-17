"""Stock B601-RS empty stroke. No web console, hardware or scene edits."""

import json
from pathlib import Path

import mujoco as m
import numpy as np


def gap(model, data):
    """Signed front mesh separation on right slide axis, in mm."""
    ends = []
    for side, extreme in (("right", min), ("left", max)):
        geom = model.geom(f"gripper_{side}_front_collision")
        mesh = model.mesh(int(geom.dataid[0]))
        start = int(mesh.vertadr[0])
        vertices = model.mesh_vert[start : start + int(mesh.vertnum[0])]
        points = vertices @ data.geom_xmat[geom.id].reshape(3, 3).T + data.geom_xpos[geom.id]
        ends.append(extreme(points @ data.xaxis[8]))
    return float(1000 * (ends[0] - ends[1]))


def main():
    path = Path(__file__).parent / "work/b7/rs/Rebot_Arm_description/RS/mjcf/rs_grasp_scene.xml"
    model = m.MjModel.from_xml_path(str(path))
    data = m.MjData(model)
    m.mj_forward(model, data)
    assert (model.nq, model.nu, model.neq, model.nmocap) == (30, 7, 2, 1)
    print(
        json.dumps(
            dict(
                version=m.__version__,
                dt=model.opt.timestep,
                limits=model.jnt_range.tolist(),
                ctrl=model.actuator_ctrlrange.tolist(),
                free_initial=data.qpos[9:].tolist(),
                exclusions=[
                    [model.body(int(sig) >> 16).name, model.body(int(sig) & 65535).name]
                    for sig in model.exclude_signature
                ],
                initial_mm=gap(model, data),
                contacts=[[*[model.body(model.geom_bodyid[g]).name for g in c.geom], c.dist] for c in data.contact],
            )
        )
    )
    for force in (2.0, 0.0, -2.0, 0.0):
        history = []
        pairs = set()
        count = round((0.85 if force else 0.15) / model.opt.timestep)
        for _ in range(count):
            data.ctrl[:6] = data.qfrc_bias[:6]
            data.ctrl[6] = force
            m.mj_step(model, data)
            m.mj_forward(model, data)
            pairs.update(tuple(model.body(model.geom_bodyid[g]).name for g in c.geom) for c in data.contact)
            history.append([*data.qpos[:9], *data.ctrl[:6], gap(model, data), data.ncon])
        h = np.asarray(history)
        print(
            json.dumps(
                dict(
                    force_N=force,
                    free_end=data.qpos[9:].tolist(),
                    pairs=sorted(pairs),
                    steps=count,
                    time=data.time,
                    slides_mm=(1000 * h[-1, 6:9]).tolist(),
                    min_mm=(1000 * h[:, 6:9].min(axis=0)).tolist(),
                    max_mm=(1000 * h[:, 6:9].max(axis=0)).tolist(),
                    arm_abs_rad=np.abs(h[:, :6]).max(axis=0).tolist(),
                    arm_abs_Nm=np.abs(h[:, 9:15]).max(axis=0).tolist(),
                    front_mm=h[-1, 15],
                    peak_contacts=int(h[:, 16].max()),
                    gap_min_max=[h[:, 15].min(), h[:, 15].max()],
                    warnings=data.warning.number.tolist(),
                )
            )
        )


if __name__ == "__main__":
    main()
