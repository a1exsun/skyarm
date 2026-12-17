"""H06 normal once. Run only in the assigned exclusive slot, see NERO_HANDOVER_H06.md."""

import hashlib
import io
import json
from pathlib import Path

import mujoco as m
import numpy as np

from sim import nero_handover_h06_trial as plant
from sim import nero_trial

h04 = plant.nero_handover_h05.h04
trial = h04.trial
OUT = h04.OUT / "h06"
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


def prefix(log, states, used, hits):
    """Never serialize unused or partially recorded rows."""
    log = {key: value[:used] for key, value in log.items()}
    log["integration"] = states[: used + 1]
    contact = np.array([row for row in hits if row[0] < used]).reshape(-1, 35)
    for key, value in zip(
        ("step", "dist", "dim", "geom", "pos", "frame", "force", "friction", "solref", "solimp"),
        np.split(contact, [1, 2, 3, 5, 8, 17, 23, 28, 30], axis=1),
        strict=True,
    ):
        if key in ("step", "geom", "dim"):
            value = value.astype(int)
        log["contact_" + key] = value.ravel() if value.shape[1] == 1 else value

    return log


def run():
    program = plant.Commands("normal")
    reader = plant.Reader()
    gate = program.gate
    folder = OUT / "normal"
    folder.mkdir(parents=True)
    model = plant.instruments()
    data = m.MjData(model)
    fields = nero_trial.compiled(model)
    fields.update(
        {
            key: getattr(model, key)
            for key in dir(model)
            if key.startswith(("sensor_", "site_")) and isinstance(getattr(model, key), np.ndarray)
        }
    )
    save(folder, "model.npz", fields)
    save(folder, "commands.npz", dict(command=program.rows))
    sources = [
        Path(module.__file__)
        for module in (
            plant,
            plant.nero_handover_h06,
            plant.nero_handover_h05,
            plant.nero,
            nero_trial,
            h04.nero_press,
            h04.nero_outfeed,
            h04.nero_handover,
            trial,
            h04,
        )
    ]
    sources.extend([Path(__file__), plant.nero.ROOT / "nero.sha256", folder / "model.npz", folder / "commands.npz"])
    report = dict(
        name="normal",
        phases=program.phases,
        mounts=MOUNTS,
        parcel=[*2 * HALF, MASS],
        mujoco=m.__version__,
        bodies=BODIES,
        sensors=[model.sensor(i).name for i in range(model.nsensor)],
        geoms=[model.body(b).name if b else model.geom(i).name for i, b in enumerate(model.geom_bodyid)],
        sha256={f.name: digest(f) for f in sources},
    )
    write(folder, "manifest.json", json.dumps(report, indent=1).encode())
    count = 26000
    ids = [model.body(b).id for b in BODIES]
    log = {k: np.empty((count, *getattr(data, k).shape)) for k in ("qpos", "qvel", "qacc_warmstart", "actuator_force")}
    log.update(
        t=np.empty(count),
        index=np.empty(count, int),
        ctrl=np.empty((count, model.nu)),
        packet=np.empty((count, 8)),
        sensordata=np.empty((count, model.nsensordata)),
        gate=np.empty((count, 9)),
        xpos=np.empty((count, len(ids), 3)),
        xquat=np.empty((count, len(ids), 4)),
        niter=np.empty(count, int),
        warnings=np.empty((count, len(data.warning)), int),
    )
    spec = m.mjtState.mjSTATE_INTEGRATION
    states = np.empty((count + 1, m.mj_stateSize(model, spec)))
    hits = []
    force = np.empty(6)

    used = 0
    packet = None
    stop = None
    interruption = None
    try:
        for step in range(count):
            index, command = program.next_command(packet)
            if stop is None and (gate.reason or gate.cursor == len(program.rows)):
                stop = step
            log["gate"][step] = [
                gate.cursor,
                gate.wait,
                gate.stale,
                gate.rest,
                gate.weight or 0.0,
                bool(gate.reason),
                *[key in gate.cleared for key in ("unload", "open", "leave")],
            ]
            log["index"][step] = index
            log["ctrl"][step] = command
            m.mj_getState(model, data, states[step], spec)
            data.ctrl[:] = command
            log["t"][step] = data.time
            for key in ("qpos", "qvel", "qacc_warmstart"):
                log[key][step] = getattr(data, key)
            m.mj_step(model, data)
            log["actuator_force"][step] = data.actuator_force
            log["xpos"][step] = data.xpos[ids]
            log["xquat"][step] = data.xquat[ids]
            log["niter"][step] = data.solver_niter.max()
            log["warnings"][step] = data.warning.number
            for i, c in enumerate(data.contact):
                m.mj_contactForce(model, data, i, force)
                hits.append(
                    np.concatenate(
                        ([step, c.dist, c.dim], c.geom, c.pos, c.frame, force, c.friction, c.solref, c.solimp)
                    )
                )

            log["sensordata"][step] = data.sensordata
            packet = reader.read(step, data.sensordata)
            log["packet"][step] = packet if packet is not None else np.nan
            used = step + 1
            if stop is not None and step - stop >= 2500 and (gate.stationary_window or step - stop >= 5000):
                break
    except BaseException as exc:
        interruption = repr(exc)
        raise
    finally:
        m.mj_getState(model, data, states[used], spec)
        trace = prefix(log, states, used, hits)
        trace.update(
            final_t=np.array(data.time),
            final_qpos=data.qpos,
            final_qvel=data.qvel,
            final_qacc_warmstart=data.qacc_warmstart,
        )
        save(folder, "trace.npz", trace)
        report["sha256"]["trace.npz"] = digest(folder / "trace.npz")
        report.update(
            steps=used,
            stop=stop,
            reason=gate.reason,
            weight=gate.weight,
            rest=gate.rest,
            interruption=interruption,
            cleared=sorted(gate.cleared),
        )
        write(folder, "report.json", json.dumps(report, indent=1).encode())
        print(used, stop, gate.reason, gate.rest, sum(f.stat().st_size for f in folder.iterdir()))


if __name__ == "__main__":
    run()
