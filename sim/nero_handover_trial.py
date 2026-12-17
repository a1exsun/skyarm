"""Offline handover from an intact belt. SI units, see NERO_HANDOVER.md."""

import hashlib
import io
import json
from pathlib import Path

import mujoco as m
import numpy as np

from sim import nero, nero_handover, nero_outfeed, nero_press, nero_trial

HALF = np.array([0.03, 0.05, 0.04])
MASS = 0.18
SPAN = 0.64
OFFSET = 0.018
OPEN = 0.045
DT = 0.002
MOUNTS = {s: ((0, sign * SPAN, 0.15), nero.MOUNTS[s][1]) for s, sign in zip(nero.SIDES, (1, -1), strict=True)}


def knots(flip):
    # duration, bottom, left and right retraction, openings, load fractions, receiver tilt and roll
    lift = 0.23 if flip else 0.10
    tilt = 110 if flip else 60
    roll = 180 if flip else 0
    yield "ready", 6, 0, 0.08, 0.08, OPEN, OPEN, 0, 0, 60, 0
    yield "near", 1.5, 0, 0, 0.08, OPEN, OPEN, 0, 0, 60, 0
    yield "grasp", 1, 0, 0, 0.08, 0.03, OPEN, 0, 0, 60, 0
    yield "load", 0.5, 0, 0, 0.08, 0.03, OPEN, 1, 0, 60, 0
    yield "raise", 3, lift, 0, 0.08, 0.03, OPEN, 1, 0, 60, 0
    if flip:
        yield "turn", 2, lift, 0, 0.08, 0.03, OPEN, 1, 0, tilt, 0
    yield "receive", 1.5, lift, 0, 0, 0.03, OPEN, 1, 0, tilt, 0
    yield "close", 1, lift, 0, 0, 0.03, 0.03, 1, 0, tilt, 0
    yield "share", 1, lift, 0, 0, 0.03, 0.03, 0, 1, tilt, 0
    yield "release", 1, lift, 0, 0, OPEN, 0.03, 0, 1, tilt, 0
    yield "withdraw", 1.5, lift, 0.08, 0, OPEN, 0.03, 0, 1, tilt, 0
    yield "solo", 1, lift, 0.08, 0, OPEN, 0.03, 0, 1, tilt, 0
    if flip:
        yield "flip", 5, lift, 0.08, 0, OPEN, 0.03, 0, 1, tilt, roll
    yield "lower", 3, 0, 0.08, 0, OPEN, 0.03, 0, 1, tilt, roll
    yield "unload", 0.5, 0, 0.08, 0, OPEN, 0.03, 0, 0, tilt, roll
    yield "open", 1, 0, 0.08, 0, OPEN, OPEN, 0, 0, tilt, roll
    yield "leave", 1.5, 0, 0.08, 0.08, OPEN, OPEN, 0, 0, tilt, roll


def solve(arm, q, bottom, retract, load, tilt, roll):
    s, c = np.sin(np.deg2rad(tilt)), np.cos(np.deg2rad(tilt))
    turn = np.array([[-s, c, 0], [0, 0, -1], [-c, -s, 0]])
    a, b = np.cos(np.deg2rad(roll)), np.sin(np.deg2rad(roll))
    rotation = np.array([[1, 0, 0], [0, a, -b], [0, b, a]])
    delta = rotation @ np.array([OFFSET - 0.005 * s + retract * s, 0, -0.005 * c + retract * c])
    goal = np.array([-SPAN, 0, bottom + 0.04 - 0.15]) + delta
    turn = rotation @ turn
    if roll == 180 and retract == 0 and load == 1 and 0 < bottom < 0.23:
        jac = arm.pose(q)[2]
        direction = (np.eye(7) - np.linalg.pinv(jac) @ jac)[:, 1]
        q = q - 0.038 * direction / np.linalg.norm(direction)
    q = arm.follow(q, goal, turn, q)
    tip, axes, jac, bias = arm.pose(q)
    if np.linalg.norm(tip - goal) > 1e-6 or np.linalg.norm(axes - turn) > 1e-6:
        raise ValueError("tool pose")
    weight = np.array([0, 0, load * MASS * 9.81])
    ctrl = q + (bias + jac.T @ np.r_[weight, np.cross(-delta, weight)]) / arm.gain
    return q, ctrl


def path(flip=True):
    arm = nero_press.Arm()
    q = [np.array([0.0, 1.5, 0, 0.8, 0, 0, 0])] * 2
    last = None
    for label, duration, *values in knots(flip):
        end = np.array(values)
        count = {"raise": 47, "lower": 47, "flip": 91, "turn": 31, "solo": 2}.get(label, 21)
        for row in np.linspace(end if last is None else last, end, 1 if last is None else count):
            joints = []
            command = []
            for i in range(2):
                q[i], ctrl = solve(arm, q[i], row[0], row[1 + i], row[5 + i], row[7] if i else 60, row[8] if i else 0)
                gap = row[3 + i]
                joints.extend([*q[i], gap, -gap])
                command.extend([*ctrl, gap])
            center = np.array([0, 0, row[0] + 0.04])
            if last is None:
                for u in np.linspace(0, 2, 121)[:-1]:
                    entry = []
                    goal = []
                    for index, angle in enumerate(q):
                        v = np.clip(u - index, 0, 1)
                        at = angle * v
                        entry.extend([*at, OPEN * v, -OPEN * v])
                        goal.extend([*(at + arm.pose(at)[3] / arm.gain), OPEN * v])
                    yield label, duration, np.array(entry), np.array(goal), center, row
            yield label, duration, np.array(joints), np.array(command), center, row
        last = end


def rotated_gap(model, joints, center, roll):
    data = nero_handover.pose(model, joints)
    c, s = np.cos(np.deg2rad(roll)), np.sin(np.deg2rad(roll))
    axes = np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])
    gaps = [1.0, 1.0]
    for g in np.flatnonzero(model.geom_contype):
        body = model.geom_bodyid[g]
        if not body:
            continue
        mesh = model.mesh(model.geom_dataid[g])
        start = mesh.vertadr[0]
        vertices = model.mesh_vert[start : start + mesh.vertnum[0]]
        points = (vertices @ data.geom_xmat[g].reshape(3, 3).T + data.geom_xpos[g] - center) @ axes
        key = int("gripper_link" in model.body(body).name)
        gaps[key] = min(gaps[key], np.max(np.maximum(points.min(0), -points.max(0)) - HALF))
    return gaps


def check(flip=True):
    model = nero_outfeed.fixture(SPAN)
    arm = nero_press.Arm()
    result = {}
    last = np.zeros(18)
    for label, _, joints, cmd, center, state in path(flip):
        gaps = nero_outfeed.clearance(model, joints, center, HALF)
        if 0 < state[8] < 180:
            gaps["parcel"], gaps["finger"] = rotated_gap(model, joints, center, -state[8])
        arr = np.vstack([cmd.reshape(2, 8), joints.reshape(2, 9)[:, :8]])[:, :7]
        margin = min((arr - arm.low).min(), (arm.high - arr).min())
        row = np.array([*gaps.values(), margin, -max(abs(joints - last))])
        result[label] = np.minimum(result.get(label, row), row)
        last = joints
    return result


OUT = Path(__file__).resolve().parent / "out/nero_handover"
LIMIT = 100 * 2**20
BODIES = ["feed_000", *(f"{s}_{b}" for s in nero.SIDES for b in ("link7", "gripper_link1", "gripper_link2"))]


def scene():
    length, width, height = 2 * HALF
    mass = MASS
    x = 0
    return f"""<mujoco model="handover">
<option timestep="{DT}"/>
<worldbody>
  <geom name="feed_belt" type="box" pos="-9.955 0 -.02" size="10.045 .36 .02" friction="1 .005 .0001"/>
  <geom name="receive_C" type="box" pos=".71 0 -.02" size=".60 .27 .02" friction="1 .005 .0001"/>
  <geom name="post0" type="box" pos="0 .64 -.425" size=".065 .065 .575"/>
  <geom name="post1" type="box" pos="0 -.64 -.425" size=".065 .065 .575"/>
  <body name="feed_000" pos="{x} 0 {height / 2 + 0.0002:.12g}">
    <freejoint name="feed_000_free"/>
    <geom name="feed_000" type="box" size="{length / 2} {width / 2} {height / 2}" mass="{mass}"
      friction=".52 .003 .0001" solref=".004 1" priority="1"/>
  </body>
</worldbody>
</mujoco>
"""


def smooth(u):
    return u**3 * (10 - 15 * u + 6 * u * u)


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
        progress = smooth(np.minimum(1, (np.arange(count) + 1) / (0.8 * count))) * (len(values) - 1)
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
    name = "h03"
    phases, planned = plan()
    folder = OUT / name
    folder.mkdir(parents=True)
    xml = scene()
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
    sources = [Path(module.__file__) for module in (nero, nero_trial, nero_press, nero_outfeed, nero_handover)] + [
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
