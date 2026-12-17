"""One H08 normal run only after gate review and exclusive handoff. See NERO_HANDOVER_H08.md."""

import json
import sys
from pathlib import Path

import mujoco as m
import numpy as np

from sim import nero_handover_h06_trial as plant
from sim import nero_handover_h07_run as prior
from sim import nero_handover_h08 as profile
from sim import nero_trial

h04 = prior.h04
BODIES = prior.BODIES
OUT = h04.OUT / "h08"
EXPECTED = {
    "model.npz": prior.BASELINE["model.npz"],
    "baseline.npz": prior.BASELINE["commands.npz"],
    "commands.npz": "2eae1dece9d484a01d8b902ce3dc5ae071bd78009126b4f30e3fb6cd9780d3de",
}


def check(original, proposed):
    allowed = np.zeros((17250, 16), dtype=bool)
    for start, axis in ((3950, 7), (7300, 15)):
        allowed[start : start + 500, axis] = True
        segment = proposed[start - 1 : start + 500, axis]
        if not np.allclose(segment[[0, 165, 325, 440, 500]], [0.045, 0.033, 0.027, 0.021, 0.021], rtol=0, atol=1e-12):
            raise ValueError("closure knots")
        if np.any(np.diff(segment) > 1e-12) or np.any(-np.diff(segment) > 0.0001125):
            raise ValueError("closure rate")
    if not np.isfinite(proposed).all() or not np.array_equal(original[~allowed], proposed[~allowed]):
        raise ValueError("outside closure")


def run():
    phases, rows = plant.plan()
    program = prior.Delivery("normal", phases, profile.plan(rows))
    check(rows, program.gate.rows)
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
    prior.save(folder, "baseline.npz", dict(command=rows))
    prior.save(folder, "model.npz", fields)
    prior.save(folder, "commands.npz", dict(command=gate.rows))
    if any(prior.archive.digest(folder / name) != expected for name, expected in EXPECTED.items()):
        raise ValueError("H08 plant or schedule mismatch")
    if model.opt.timestep != 0.002 or gate.phases["unload"] != [15150, 15600]:
        raise ValueError("unexpected clock")
    sources = [
        Path(module.__file__)
        for module in (
            plant,
            prior,
            prior.archive,
            profile,
            prior.control,
            plant.nero_handover_h06,
            plant.nero_handover_h05,
            plant.nero,
            nero_trial,
            h04.nero_press,
            h04.nero_outfeed,
            h04.nero_handover,
            prior.trial,
            h04,
        )
    ]
    sources.extend([Path(__file__), plant.nero.ROOT / "nero.sha256", folder / "model.npz", folder / "commands.npz"])
    sources.append(folder / "baseline.npz")
    report = dict(
        name="normal",
        timestep=model.opt.timestep,
        numpy=np.__version__,
        direction=gate.direction.tolist(),
        phases=gate.phases,
        mounts=prior.MOUNTS,
        parcel=[*2 * prior.HALF, prior.MASS],
        mujoco=m.__version__,
        bodies=BODIES,
        sensors=[model.sensor(i).name for i in range(model.nsensor)],
        geoms=[model.body(b).name if b else model.geom(i).name for i, b in enumerate(model.geom_bodyid)],
        sha256={f.name: prior.archive.digest(f) for f in sources},
    )
    prior.write(folder, "manifest.json", json.dumps(report, indent=1).encode())
    count = 26000
    ids = [model.body(b).id for b in BODIES]
    log = {k: np.empty((count, *getattr(data, k).shape)) for k in ("qpos", "qvel", "qacc_warmstart", "actuator_force")}
    log.update(
        t=np.empty(count),
        index=np.empty(count, int),
        ctrl=np.empty((count, model.nu)),
        packet=np.empty((count, 8)),
        sensordata=np.empty((count, model.nsensordata)),
        delivered=np.empty((count, 8)),
        emergency=np.empty(count, bool),
        trim=np.empty((count, 3)),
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

    m.mj_getState(model, data, states[0], spec)
    used = 0
    packet = None
    stop = None
    interruption = None
    try:
        for step in range(count):
            index, command = program.next_command(packet)
            if stop is None and (gate.reason or gate.cursor == len(gate.rows)):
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
            log["delivered"][step] = program.delivered if program.delivered is not None else np.nan
            log["emergency"][step] = program.emergency
            log["trim"][step] = [gate.trim, gate.applied, gate.last_change]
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
            m.mj_getState(model, data, states[step + 1], spec)
            used = step + 1
            if prior.finished(step, stop, gate.stationary_window):
                break
    except BaseException as exc:
        interruption = repr(exc)
        raise
    finally:
        trace = prior.archive.prefix(log, states, used, hits)
        trace["margin"] = prior.margins(trace["qpos"], trace["ctrl"], trace["actuator_force"])
        trace.update(
            final_t=np.array(data.time),
            final_qpos=data.qpos,
            final_qvel=data.qvel,
            final_qacc_warmstart=data.qacc_warmstart,
        )
        if interruption is not None:
            # The live data may already be one partial step beyond the committed prefix.
            for key in ("t", "qpos", "qvel", "qacc_warmstart"):
                trace["interrupted_" + key] = trace.pop("final_" + key)
            snapshot = np.empty(states.shape[1])
            m.mj_getState(model, data, snapshot, spec)
            trace["interrupted_integration"] = snapshot
        prior.save(folder, "trace.npz", trace)
        report["sha256"]["trace.npz"] = prior.archive.digest(folder / "trace.npz")
        report.update(
            steps=used,
            first=prior.first_events(trace),
            stop=stop,
            observation_complete=interruption is None and prior.finished(used - 1, stop, gate.stationary_window),
            stationary_candidate=gate.stationary_window,
            reason=gate.reason,
            weight=gate.weight,
            rest=gate.rest,
            interruption=interruption,
            cleared=sorted(gate.cleared),
        )
        prior.write(folder, "report.json", json.dumps(report, indent=1).encode())
        print(used, stop, gate.reason, gate.rest, sum(f.stat().st_size for f in folder.iterdir()))


if __name__ == "__main__":
    if sys.argv[1:] != ["normal"]:
        raise SystemExit("only H08 normal is registered")
    run()
