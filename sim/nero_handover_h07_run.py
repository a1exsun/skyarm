"""H07 single-case recorder. Each invocation requires an exclusive slot and a case approval."""

import io
import json
import sys
from pathlib import Path

import mujoco as m
import numpy as np

from sim import nero_handover_h06_run as archive
from sim import nero_handover_h06_trial as plant
from sim import nero_handover_h07 as control
from sim import nero_trial

BASELINE = {
    "model.npz": "3aafc5d6cf6dcf432da5b3abdf2040f0efd79679bbed6480300c6967359c427d",
    "commands.npz": "fbc978d883032492f433c96b869f7b64e031d6433377909622251cd6209f22f3",
}
h04 = plant.nero_handover_h05.h04
trial = h04.trial
OUT = h04.OUT / "h07"
LIMIT = 100 * 2**20
MOUNTS, HALF, MASS, BODIES = h04.MOUNTS, h04.HALF, h04.MASS, h04.BODIES


def write(folder, name, blob):
    used = sum(f.stat().st_size for f in folder.rglob("*") if f.is_file())
    if used + len(blob) > LIMIT:
        raise ValueError("100 MiB evidence cap")
    with (folder / name).open("xb") as f:
        f.write(blob)


def save(folder, name, arrays):
    with io.BytesIO() as buf:
        np.savez_compressed(buf, **arrays)
        write(folder, name, buf.getbuffer())


class Delivery:
    """Faults are scheduled by the controller clock alone."""

    def __init__(self, case, phases, rows):
        if case not in ("normal", "late", "brake"):
            raise ValueError("unregistered case")
        self.case = case
        self.gate = control.Commands(phases, rows)
        self.delivered = None
        self.emergency = False

    def next_command(self, packet):
        tick = self.gate.clock
        if not (self.case == "late" and 15150 <= tick < 15170):
            self.delivered = None if packet is None else np.array(packet, copy=True)
        self.emergency = self.case == "brake" and tick == 14500
        return self.gate.next_command(self.delivered, self.emergency)


def margins(q, targets, forces):
    """Signed distances to close/open (m), close command (m) and closing force limit (N)."""
    slides = q[..., [14, 15, 23, 24]] * [1, -1, 1, -1]
    return np.concatenate((slides, 0.05 - slides, targets[..., [7, 15]], forces[..., [7, 15]] + 10), axis=-1)


def finished(step, stop, stationary):
    return stop is not None and step - stop >= 2500 and (stationary or step - stop >= 5000)


def first_events(trace):
    """Decision ticks, never a verdict on actual contact or safe stopping."""
    events = {
        "unload": trace["gate"][:, 6],
        "open": trace["gate"][:, 7],
        "leave": trace["gate"][:, 8],
        "lock": trace["gate"][:, 5],
        "trim": trace["trim"][:, 1],
        "stale": trace["gate"][:, 2],
        "emergency": trace["emergency"],
    }
    return {key: int(np.argmax(values != 0)) if values.any() else None for key, values in events.items()}


def run(case):
    program = Delivery(case, *plant.plan())
    reader = plant.Reader()
    gate = program.gate
    folder = OUT / case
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
    save(folder, "commands.npz", dict(command=gate.rows))
    if any(archive.digest(folder / name) != expected for name, expected in BASELINE.items()):
        raise ValueError("H06 plant or schedule mismatch")
    if model.opt.timestep != 0.002 or gate.phases["unload"] != [15150, 15600]:
        raise ValueError("unexpected clock")
    sources = [
        Path(module.__file__)
        for module in (
            plant,
            archive,
            control,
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
        name=case,
        timestep=model.opt.timestep,
        numpy=np.__version__,
        direction=gate.direction.tolist(),
        phases=gate.phases,
        mounts=MOUNTS,
        parcel=[*2 * HALF, MASS],
        mujoco=m.__version__,
        bodies=BODIES,
        sensors=[model.sensor(i).name for i in range(model.nsensor)],
        geoms=[model.body(b).name if b else model.geom(i).name for i, b in enumerate(model.geom_bodyid)],
        sha256={f.name: archive.digest(f) for f in sources},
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
            if finished(step, stop, gate.stationary_window):
                break
    except BaseException as exc:
        interruption = repr(exc)
        raise
    finally:
        trace = archive.prefix(log, states, used, hits)
        trace["margin"] = margins(trace["qpos"], trace["ctrl"], trace["actuator_force"])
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
        save(folder, "trace.npz", trace)
        report["sha256"]["trace.npz"] = archive.digest(folder / "trace.npz")
        report.update(
            steps=used,
            first=first_events(trace),
            stop=stop,
            observation_complete=interruption is None and finished(used - 1, stop, gate.stationary_window),
            stationary_candidate=gate.stationary_window,
            reason=gate.reason,
            weight=gate.weight,
            rest=gate.rest,
            interruption=interruption,
            cleared=sorted(gate.cleared),
        )
        write(folder, "report.json", json.dumps(report, indent=1).encode())
        print(used, stop, gate.reason, gate.rest, sum(f.stat().st_size for f in folder.iterdir()))


if __name__ == "__main__":
    if len(sys.argv) != 2:
        raise SystemExit("select one approved case")
    run(sys.argv[1])
