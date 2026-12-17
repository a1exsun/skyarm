"""One preregistered H04 run. See NERO_HANDOVER_H04.md. No live state enters the plan."""

import hashlib
import io
import json
from pathlib import Path

import mujoco as m
import numpy as np

from sim import nero, nero_handover, nero_outfeed, nero_press, nero_trial
from sim import nero_handover_trial as trial

OUT, LIMIT, BODIES = trial.OUT, trial.LIMIT, trial.BODIES
HALF, MASS, MOUNTS, DT, OPEN = trial.HALF, trial.MASS, trial.MOUNTS, trial.DT, trial.OPEN
DURATION = {"turn": 1.2, "receive": 1.0, "flip": 6.0}


def path():
    """Apply the offsets from the offline geometry check to each tool in its base frame."""
    offsets = (0.012, 0.014)
    arm = nero_press.Arm()
    samples = list(trial.path())
    ready = samples[120][2]
    for k, (label, duration, original, ctrl, center, state) in enumerate(samples):
        joints = original.copy()
        ctrl = ctrl.copy()
        for i, offset in enumerate(offsets):
            sl = slice(9 * i, 9 * i + 7)
            seed = ready[sl] if k < 120 else original[sl]
            tip, turn, *_ = arm.pose(seed)
            goal = tip + [offset - trial.OFFSET, 0, 0]
            q = arm.follow(seed, goal, turn, seed)
            at, axes, *_ = arm.pose(q)
            if np.linalg.norm(at - goal) > 1e-6 or np.linalg.norm(axes - turn) > 1e-6:
                raise ValueError("pose")
            if k < 120:
                q = q * np.clip(k / 60 - i, 0, 1)
            joints[sl] = q
            at, _, jac, bias = arm.pose(q)
            weight = np.array([0, 0, 0 if k < 120 else state[5 + i] * trial.MASS * 9.81])
            lever = np.array([-0.64, 0, center[2] - 0.15]) - at
            command = q + (bias + jac.T @ np.r_[weight, np.cross(lever, weight)]) / arm.gain
            ctrl[8 * i : 8 * i + 7] = command
        yield label, DURATION.get(label, duration), joints, ctrl, center, state


def plan():
    """Interpolate targets and inverse static compensation before constructing the station."""
    groups = {}
    for label, duration, joints, command, center, row in path():
        targets = joints.reshape(2, 9)[:, :8].ravel()
        for i in (7, 15):
            if label != "ready":
                command[i] = np.interp(targets[i], [0.03, OPEN], [0.019, OPEN])
        groups.setdefault(label, (duration, []))[1].append(np.r_[targets, command, center, row])
    rows = []
    phases = {}
    start = 0
    for label, (duration, values) in groups.items():
        knots_array = np.array(values)
        count = round(duration / DT)
        phases[label] = [start, start + count]
        start += count
        progress = trial.smooth(np.minimum(1, (np.arange(count) + 1) / (0.8 * count))) * (len(values) - 1)
        index = np.minimum(progress.astype(int), len(values) - 2)
        rows.append(knots_array[index] + (progress - index)[:, None] * (knots_array[index + 1] - knots_array[index]))
    all_rows = np.vstack(rows)
    commands = all_rows[:, 16:32]
    low, high = nero_press.Arm().model.actuator_ctrlrange.T
    if (
        not np.isfinite(all_rows).all()
        or np.any(commands.reshape(-1, 8) < low)
        or np.any(commands.reshape(-1, 8) > high)
    ):
        raise ValueError("command range")
    return phases, dict(goal=all_rows[:, :16], ctrl=commands, center=all_rows[:, 32:35], nominal=all_rows[:, 35:])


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


def run():
    name = "h04"
    phases, planned = plan()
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
        Path(module.__file__) for module in (nero, nero_trial, nero_press, nero_outfeed, nero_handover, trial)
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
