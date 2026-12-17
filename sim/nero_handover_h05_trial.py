"""H05 A then B. Run only in the assigned exclusive slot, see NERO_HANDOVER_H05.md."""

import hashlib
import io
import json
from pathlib import Path

import mujoco as m
import numpy as np

from sim import nero, nero_handover_h05, nero_trial

h04 = nero_handover_h05.h04
trial = h04.trial
OUT = h04.OUT / "h05"
LIMIT = 100 * 2**20
MOUNTS, HALF, MASS, BODIES = h04.MOUNTS, h04.HALF, h04.MASS, h04.BODIES


def digest(file):
    return hashlib.sha256(file.read_bytes()).hexdigest()


def write(folder, name, blob):
    used = sum(f.stat().st_size for f in OUT.rglob("*") if f.is_file())
    if used + len(blob) > LIMIT:
        raise ValueError("100 MiB evidence cap")
    with (folder / name).open("xb") as f:
        f.write(blob)


def save(folder, name, arrays):
    with io.BytesIO() as buf:
        np.savez_compressed(buf, **arrays)
        write(folder, name, buf.getbuffer())


def run(case):
    phases, planned = nero_handover_h05.plan(case)
    name = "h05" + case.lower()
    folder = OUT / name
    folder.mkdir(parents=True)
    xml = trial.scene()
    write(folder, "scene.xml", xml.encode())
    station = nero.Station(xml, MOUNTS)
    model, data = station.model, station.data
    save(
        folder,
        "model.npz",
        {
            prefix + k: v
            for prefix, obj in (("dual_", model), ("stock_", station.arm))
            for k, v in nero_trial.compiled(obj).items()
        },
    )
    sources = [
        Path(module.__file__)
        for module in (
            nero,
            nero_trial,
            h04.nero_press,
            h04.nero_outfeed,
            h04.nero_handover,
            trial,
            h04,
            nero_handover_h05,
        )
    ] + [
        Path(__file__),
        nero.ROOT / "nero.sha256",
    ]
    report = dict(
        name=name,
        phases=phases,
        mounts=MOUNTS,
        parcel=[*2 * HALF, MASS],
        mujoco=m.__version__,
        bodies=BODIES,
        options={
            k: float(getattr(model.opt, k))
            for k in (
                "timestep",
                "integrator",
                "cone",
                "impratio",
                "noslip_iterations",
                "iterations",
                "tolerance",
                "solver",
            )
        },
        geoms=[model.body(b).name if b else model.geom(i).name for i, b in enumerate(model.geom_bodyid)],
        sha256={f.name: digest(f) for f in sources + [folder / "scene.xml", folder / "model.npz"]},
    )
    ids = [model.body(b).id for b in BODIES]
    count = len(planned["ctrl"])
    log = {k: np.empty((count, *getattr(data, k).shape)) for k in ("qpos", "qvel", "qacc_warmstart", "actuator_force")}
    log.update(
        t=np.empty(count),
        xpos=np.empty((count, len(ids), 3)),
        xquat=np.empty((count, len(ids), 4)),
        niter=np.empty(count, int),
        warnings=np.empty((count, len(data.warning)), int),
    )
    spec = m.mjtState.mjSTATE_INTEGRATION
    states = np.empty((count + 1, m.mj_stateSize(model, spec)))
    hits = []
    force = np.empty(6)
    for step, command in enumerate(planned["ctrl"]):
        m.mj_getState(model, data, states[step], spec)
        data.ctrl[:] = command
        log["t"][step] = data.time
        for key in ("qpos", "qvel", "qacc_warmstart"):
            log[key][step] = getattr(data, key)
        station.step()
        log["actuator_force"][step] = data.actuator_force
        log["xpos"][step] = data.xpos[ids]
        log["xquat"][step] = data.xquat[ids]
        log["niter"][step] = data.solver_niter.max()
        log["warnings"][step] = data.warning.number
        for i, c in enumerate(data.contact):
            m.mj_contactForce(model, data, i, force)
            hits.append(
                np.concatenate(([step, c.dist, c.dim], c.geom, c.pos, c.frame, force, c.friction, c.solref, c.solimp))
            )
    m.mj_getState(model, data, states[-1], spec)
    log["integration"] = states
    contact = np.array(hits).reshape(-1, 35)
    del hits
    for key, value in zip(
        ("step", "dist", "dim", "geom", "pos", "frame", "force", "friction", "solref", "solimp"),
        np.split(contact, [1, 2, 3, 5, 8, 17, 23, 28, 30], axis=1),
        strict=True,
    ):
        if key in ("step", "geom", "dim"):
            value = value.astype(int)
        log["contact_" + key] = value.ravel() if value.shape[1] == 1 else value
    log.update(
        final_t=np.array(data.time),
        final_qpos=data.qpos,
        final_qvel=data.qvel,
        final_qacc_warmstart=data.qacc_warmstart,
    )
    save(folder, "trace.npz", log | planned)
    report["sha256"]["trace.npz"] = digest(folder / "trace.npz")
    report["warnings"] = {m.mjtWarning(i).name: int(w.number) for i, w in enumerate(data.warning) if w.number}
    write(folder, "report.json", (json.dumps(report, indent=1) + "\n").encode())
    print(name, report["warnings"], sum(f.stat().st_size for f in folder.iterdir()))


if __name__ == "__main__":
    run("A")
    run("B")
