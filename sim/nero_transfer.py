"""t01 and t02 nominal transfers to stationary C, with an open-loop departure. See NERO_TRANSFER.md."""

import hashlib
import io
import json
import sys
from pathlib import Path

import mujoco as m
import numpy as np

from sim import nero, nero_trial
from sim import nero_outfeed as path
from sim import nero_press as press

OUT = Path(__file__).resolve().parent / "out/nero_transfer/t01"
LIMIT = 200 * 2**20
DT = press.DT
MOUNTS = {s: ((0, y, 0.15), nero.MOUNTS[s][1]) for s, y in zip(nero.SIDES, (0.64, -0.64), strict=True)}
CASES = (*nero.SIDES, "b7", "large")
BODIES = ["feed_000", *(f"{s}_{b}" for s in nero.SIDES for b in ("link7", "gripper_link1", "gripper_link2"))]


def parcel(name):
    if name in nero.SIDES:
        return 0.06, 0.06, 0.06, 0.18
    return press.BOXES[name][:4]


def scene(name):
    length, width, height, mass = parcel(name)
    x = 0 if name in nero.SIDES else -0.30
    return f"""<mujoco model="transfer">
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


def program(name, batch="t01"):
    """Return phases with static knot records [18 joint angles, pressure fraction, weight fraction]."""

    revised = batch == "t02"

    def angles(samples):
        return np.array([row[0] for row in samples])

    def phase(label, duration, qs, push=0, load=0):
        knots = np.atleast_2d(qs)
        n = max(len(knots), np.size(push), np.size(load))
        return (
            label,
            duration,
            np.column_stack((np.broadcast_to(knots, (n, 18)), np.broadcast_to(push, n), np.broadcast_to(load, n))),
        )

    if name in nero.SIDES:
        samples, _, _ = path.cube(0.64, name, 0, 60)
        q = angles(samples)
        if len(q) != 235:
            raise ValueError("changed single-arm knot count")
        first = 7 if name == "left" else 16
        q[81:154, first : first + 2] = 0
        yield phase("approach", 3, q[:61])
        yield phase("near", 2, q[60:77])
        yield phase("close", 1.5, q[[76, 81]])
        yield phase("raise", 1.25 if revised else 2, q[81:98], load=np.minimum(np.arange(17) / 4, 1) if revised else 0)
        yield phase("hold", 10, q[97], load=int(revised))
        yield phase("transfer", 1.6 if revised else 3, q[97:138], load=int(revised))
        yield phase("lower", 1.75 if revised else 2, q[137:154], load=int(revised))
        yield phase("release", 1.5, q[[153, 158]], load=[int(revised), 0])
        yield phase("settle", 0.5, q[158])
        yield phase("leave", 2, q[158:175])
        yield phase("retreat", 3, q[174:])
        home = q[-1]
    else:
        samples, _, _ = path.transfer(name)
        q = angles(samples)
        if len(q) != 205:
            raise ValueError("changed press knot count")
        back = angles(path.approach(samples[-1]))[::-1]
        yield phase("approach", 5, angles(path.approach(samples[0])))
        yield phase("near", 2, q[:13])
        yield phase("press", 1.5, q[12], [0, 1])
        yield phase("load", 1, q[12], 1, [0, 1])
        yield phase("raise", 3, q[12:39], 1, 1)
        yield phase("hold", 10, q[38], 1, 1)
        yield phase("transfer", 6, q[38:167], 1, 1)
        yield phase("lower", 3, q[166:193], 1, 1)
        yield phase("unload", 1, q[192], 1, [1, 0])
        clear = 194 if revised else 192
        if revised:
            yield phase("release", 1.5, q[192:195], [1, 0.5, 0])
        else:
            yield phase("release", 1.5, q[192], [1, 0])
        yield phase("settle", 0.5, q[clear])
        yield phase("leave", 2, q[clear:])
        yield phase("retreat", 5, back)
        home = back[-1]
    yield phase("convey", 2.5, home)
    yield phase("stop", 0.5, home)


def plan(name, batch="t01"):
    """Interpolate static feedforward and uncompensated joint targets, with no station in scope."""
    arm = press.Arm()
    mass = parcel(name)[3]
    single = name in nero.SIDES
    supported = mass * press.G / (1 if single else 2)
    rows = []
    phases = {}
    start = 0
    for label, duration, knots in program(name, batch):
        n = round(duration / DT)
        phases[label] = [start, start + n]
        start += n
        targets = knots[:, [0, 1, 2, 3, 4, 5, 6, 7, 9, 10, 11, 12, 13, 14, 15, 16]]
        commands = targets.copy()
        for row, (_, push, load) in enumerate(knots[:, -3:]):
            for i in (0, 8):
                _, _, jac, bias = arm.pose(targets[row, i : i + 7])
                force = np.array([-push * press.PRESS, 0, load * supported])
                if single:
                    if nero.SIDES[i // 8] != name:
                        force = np.zeros(3)
                    # The nominal center is 5 mm up the inclined pad and 11 mm below the pad reference.
                    offset = np.array([0.005 * np.sin(np.pi / 3), 0, -0.0085])
                    bias = bias + jac[3:].T @ np.cross(offset, force)
                commands[row, i : i + 7] += (bias + jac[:3].T @ force) / arm.gain
        t = (np.arange(n) + 1) * DT
        u = smooth(np.minimum(1, t / (duration * 0.8))) * (len(knots) - 1)
        idx = np.minimum(u.astype(int), len(knots) - 1)
        values = np.column_stack((targets, commands, knots[:, -2:]))
        interp = values[idx] + (u - idx)[:, None] * (values[np.minimum(idx + 1, len(knots) - 1)] - values[idx])
        speed = 0.15 * smooth(np.clip(np.minimum(t, duration - t) / 0.5, 0, 1)) if label == "convey" else np.zeros(n)
        rows.append(np.column_stack((interp, speed)))
    all_rows = np.vstack(rows)
    cmd = all_rows[:, 16:32]
    low, high = arm.model.actuator_ctrlrange.T
    if not np.isfinite(all_rows).all() or np.any(cmd.reshape(-1, 8) < low) or np.any(cmd.reshape(-1, 8) > high):
        raise ValueError("stock command limit")
    return phases, dict(
        goal=all_rows[:, :16],
        ctrl=cmd,
        press=all_rows[:, 32] * press.PRESS,
        carry=all_rows[:, 33] * supported,
        speed=all_rows[:, 34],
    )


def digest(file):
    return hashlib.sha256(file.read_bytes()).hexdigest()


def write(folder, name, blob):
    used = sum(f.stat().st_size for f in folder.parent.rglob("*") if f.is_file())
    if used + len(blob) > LIMIT:
        raise ValueError("200 MiB evidence cap")
    with (folder / name).open("xb") as f:
        f.write(blob)


def save(folder, name, arrays):
    with io.BytesIO() as buf:
        np.savez_compressed(buf, **arrays)
        write(folder, name, buf.getbuffer())


def run(name):
    phases, planned = plan(name, "t02")
    folder = OUT.parent / "t02" / name
    folder.mkdir(parents=True)
    xml = scene(name)
    write(folder, "scene.xml", xml.encode())
    station = nero.Station(xml, MOUNTS)
    model, data = station.model, station.data
    receiver = model.geom("receive_C").id
    model.flg_surfacevel = 1
    save(
        folder,
        "model.npz",
        {
            prefix + k: v
            for prefix, obj in (("dual_", model), ("stock_", station.arm))
            for k, v in nero_trial.compiled(obj).items()
        },
    )
    sources = [Path(module.__file__) for module in (nero, nero_trial, press, path)] + [
        Path(__file__),
        nero.ROOT / "nero.sha256",
    ]
    report = dict(
        name=name,
        batch="t02",
        phases=phases,
        mounts=MOUNTS,
        parcel=parcel(name),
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
    count = len(planned["speed"])
    log = {k: np.empty((count, *getattr(data, k).shape)) for k in ("qpos", "qvel", "qacc_warmstart", "actuator_force")}
    log.update(
        t=np.empty(count),
        xpos=np.empty((count, len(ids), 3)),
        xquat=np.empty((count, len(ids), 4)),
        niter=np.empty(count, int),
        warnings=np.empty((count, len(data.warning)), int),
    )
    hits = []
    force = np.empty(6)
    for step, command in enumerate(planned["ctrl"]):
        speed = planned["speed"][step]
        data.ctrl[:] = command
        model.geom_surfacevel[receiver, 0] = speed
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


def measure(name, batch="t01"):
    """Read sealed records only. No result from this function enters program() or run()."""
    folder = OUT.parent / batch / name
    meta = json.loads((folder / "report.json").read_text())
    for f in ("model.npz", "scene.xml", "trace.npz"):
        if digest(folder / f) != meta["sha256"][f]:
            raise ValueError("changed evidence")
    with np.load(folder / "trace.npz", allow_pickle=False) as data:
        a = {k: data[k] for k in data.files}
    phases = {k: slice(*v) for k, v in meta["phases"].items()}
    n = len(a["t"])
    hold = phases["hold"]
    full = slice(phases["raise"].start, phases["lower"].stop)
    settle, stop = phases["settle"], phases["stop"]
    single = name in nero.SIDES
    sides = (name,) if single else nero.SIDES
    pos = a["xpos"]
    box = pos[:, 0]
    rot = [nero_trial.rotations(a["xquat"][:, i]) for i in range(len(BODIES))]
    half = np.array(meta["parcel"][:3]) / 2
    extent = abs(rot[0]) @ half
    bottom = box[:, 2] - extent[:, 2]
    tilt = np.degrees(np.arccos(np.clip(rot[0][:, 2, 2], -1, 1)))
    faults = {}

    def flag(label, bad, offset=0):
        ids = np.flatnonzero(bad)
        if len(ids):
            faults[label] = int(ids[0]) + offset

    flag("warning", a["warnings"].any(1))
    flag("iteration_limit", a["niter"] >= meta["options"]["iterations"])
    flag("clock", abs(a["t"] - np.arange(n) * DT) > 1e-8)
    steps = a["contact_step"]
    names = np.array(meta["geoms"])[a["contact_geom"]]
    item = names == "feed_000"
    other = names[np.arange(len(names)), item[:, 0].astype(int)]
    frame = a["contact_frame"].reshape(-1, 3, 3)
    normal = frame[:, 0] * np.where(item[:, 1], 1, -1)[:, None]
    world = np.einsum("nji,nj->ni", frame, a["contact_force"][:, :3]) * np.where(item[:, 1], 1, -1)[:, None]

    def summed(mask, values):
        return np.bincount(steps[mask], weights=values[mask], minlength=n)

    feed = summed(other == "feed_belt", world[:, 2])
    receive = summed(other == "receive_C", world[:, 2])
    allowed = item.any(1) & np.isin(other, ["feed_belt", "receive_C"])
    finger = np.zeros(n)
    for side in sides:
        for i in (1, 2):
            label = f"{side}_gripper_link{i}"
            j = BODIES.index(label)
            ids = np.flatnonzero(other == label)
            time = steps[ids]
            point = a["contact_pos"][ids] - normal[ids] * a["contact_dist"][ids, None] / 2
            local = np.einsum("nji,nj->ni", rot[j][time], point - pos[time, j])
            direction = np.einsum("nji,nj->ni", rot[j][time], normal[ids])
            if single:
                ok = (abs(local[:, 2]) <= 0.001) & (-direction[:, 2] >= np.cos(np.deg2rad(5)))
                if batch == "t02":
                    ok &= pad(local, direction)
            else:
                near = np.clip(local, press.FACE[:, 0], press.FACE[:, 1])
                ok = (np.linalg.norm(local - near, axis=1) <= press.FACE_SLACK) & (
                    direction[:, 1] >= np.cos(np.deg2rad(5))
                )
            good = ids[ok]
            allowed[good] = True
            loads = np.bincount(steps[good], weights=a["contact_force"][good, 0], minlength=n)
            flag(label, loads[hold] <= 0, hold.start)
            finger += summed(other == label, a["contact_force"][:, 0])
    flag("unexpected_contact", summed(~allowed, np.ones(len(steps))) > 0)
    flag("penetration", summed(a["contact_dist"] < -0.001, np.ones(len(steps))) > 0)
    flag("hold_clearance", bottom[hold] < (0.05 if single else 0.10), hold.start)
    flag("hold_tilt", tilt[hold] > 5, hold.start)
    flag("hold_support", (feed[hold] > 0) | (receive[hold] > 0), hold.start)
    slips = {}
    for side in sides:
        i = BODIES.index(side + "_link7")
        relative = np.einsum("nji,nj->ni", rot[i], box - pos[:, i])
        for label, span in (("hold", hold), ("full", full)):
            distance = 1000 * np.linalg.norm(relative[span] - relative[span.start], axis=1)
            key = side + "_" + label
            slips[key] = float(distance.max())
            flag(key, distance > 1, span.start)
    release = phases["release"].start
    flag("drop", bottom[release : settle.start] > 0.010, release)
    inside = (
        (box[:, 0] - extent[:, 0] >= 0.11)
        & (box[:, 0] + extent[:, 0] <= 1.31)
        & (abs(box[:, 1]) + extent[:, 1] <= 0.27)
    )
    flag("off_receiver", ~inside[settle.start :], settle.start)
    good = (receive > 0) & (finger == 0) & (feed <= 0)
    for key, span in (("settle", settle), ("stop", stop)):
        flag(key, ~good[span], span.start)
    velocity = np.linalg.norm(a["qvel"][stop, :3], axis=1)
    flag("moving", velocity > 0.01, stop.start)
    displacement = 1000 * (a["final_qpos"][0] - box[phases["convey"].start, 0])
    flag("travel", [abs(displacement - 300) > 10], n)
    result = dict(
        name=name,
        steps=n,
        slip_mm=slips,
        hold_min_mm=1000 * bottom[hold].min(),
        tilt_deg=tilt[hold].max(),
        release_mm=bottom[release] * 1000,
        landing_mm=box[settle.start] * 1000,
        final_mm=a["final_qpos"][:3] * 1000,
        settle_steps=int(good[settle].sum()),
        stop_steps=int(good[stop].sum()),
        travel_mm=displacement,
        stop_mm_s=velocity.max() * 1000,
        depth_mm=-a["contact_dist"].min() * 1000,
        warnings=meta["warnings"],
        iterations=int(a["niter"].max()),
        faults=dict(sorted(faults.items(), key=lambda p: p[1])),
    )
    print(json.dumps(result, default=lambda v: v.tolist(), allow_nan=False))


def pad(local, direction):
    """Stock inner polygon, 10 micrometre tolerance, same convention as validation/pick.py."""
    width = np.interp(-local[:, 1], [0, 0.005501196, 0.010022178], [0.01, 0.011686926, 0.012714881])
    return (
        (abs(local[:, 2]) < 1e-5)
        & (abs(local[:, 0]) <= width + 1e-5)
        & (local[:, 1] >= -0.010033)
        & (local[:, 1] <= 1e-5)
        & (direction[:, 2] <= -np.cos(np.deg2rad(5)))
    )


def mv(matrix, v):
    return np.einsum("nij,nj->ni", matrix, v)


def back(matrix, v):
    return np.einsum("nji,nj->ni", matrix, v)


def analyze(batch, name):
    folder = Path(__file__).resolve().parent / "out/nero_transfer" / batch / name
    report = json.loads((folder / "report.json").read_text())
    trace = folder / "trace.npz"
    if hashlib.sha256(trace.read_bytes()).hexdigest() != report["sha256"][trace.name]:
        raise ValueError("changed trace")
    with np.load(trace, allow_pickle=False) as f:
        a = {key: f[key] for key in f.files}
    spans = report["phases"]
    x = a["xpos"]
    rot = [nero_trial.rotations(a["xquat"][:, i]) for i in range(x.shape[1])]
    n = len(x)
    t = a["contact_step"]
    names = np.array(report["geoms"])[a["contact_geom"]]
    sign = np.where(names[:, 1] == "feed_000", 1, -1)
    other = np.where(sign == 1, names[:, 0], names[:, 1])
    axes = a["contact_frame"].reshape(-1, 3, 3)
    normal = axes[:, 0] * sign[:, None]
    force = back(axes, a["contact_force"][:, :3]) * sign[:, None]
    on_c = other == "receive_C"
    c = np.bincount(t[on_c], weights=force[on_c, 2], minlength=n)
    landed = int(np.flatnonzero(c > 0)[0]) if np.any(c > 0) else n
    on_hand = np.char.find(other, "gripper_link") >= 0
    z = np.bincount(t[on_hand], weights=force[on_hand, 2], minlength=n)
    load = np.bincount(t[on_hand], weights=a["contact_force"][on_hand, 0], minlength=n)
    settle = slice(*spans["settle"])
    full = slice(spans["raise"][0], spans["lower"][1])
    qvel = abs(a["qvel"][:, 6:].reshape(n, 2, 9))
    v = np.linalg.norm(a["qvel"][:, :3], axis=1)
    out = dict(
        landing=landed,
        impact_N=c.max(),
        joint_rad_s=qvel[:, :, :7].max(),
        finger_m_s=qvel[:, :, 7:].max(),
        torque_Nm=abs(a["actuator_force"].reshape(-1, 8)[:, :7]).max(),
        grip_N=abs(a["actuator_force"][:, [7, 15]]).max(),
        peak_m_s=v[full].max(),
        settle_N=[c[settle].min(), c[settle].max(), z[settle].min(), z[settle].max(), load[settle].max()],
        downward_N=z[landed : settle.stop].min(initial=0.0),
    )
    if landed < n:
        out["landing_m_s"] = a["qvel"][landed, :3].tolist()
    intervals = {k: spans[k] for k in ("raise", "hold", "transfer")}
    intervals["lower_air"] = [spans["lower"][0], min(landed, full.stop)]
    intervals["lower_touch"] = [max(landed, spans["lower"][0]), full.stop]
    sides = [name] if name in ("left", "right") else ["left", "right"]
    for side in sides:
        wrist = report["bodies"].index(side + "_link7")
        rel = back(rot[wrist], x[:, 0] - x[:, wrist])
        orientation = rot[wrist].transpose(0, 2, 1) @ rot[0]
        weighted = np.zeros(n)
        total = np.zeros(n)
        for j in (wrist + 1, wrist + 2):
            ids = np.flatnonzero((other == report["bodies"][j]) & (t > 0))
            step = t[ids]
            p = a["contact_pos"][ids]
            if len(sides) == 1:
                local = back(rot[j][step], p - normal[ids] * a["contact_dist"][ids, None] / 2 - x[step, j])
                bad = ~pad(local, back(rot[j][step], normal[ids]))
                if bad.any():
                    times = step[bad]
                    out[report["bodies"][j]] = dict(
                        count=len(times),
                        first=int(times.min()),
                        last=int(times.max()),
                        before_C=int(sum(times < landed)),
                        min_y_mm=float(local[bad, 1].min() * 1000),
                        peak_N=a["contact_force"][ids[bad], 0].max(),
                    )

            def previous(body, step=step, p=p):
                anchor = back(rot[body][step], p - x[step, body])
                return x[step - 1, body] + mv(rot[body][step - 1], anchor)

            delta = previous(j) - previous(0)
            tangent = np.linalg.norm(mv(axes[ids], delta)[:, 1:], axis=1)
            weights = a["contact_force"][ids, 0]
            np.add.at(weighted, step, tangent * weights)
            np.add.at(total, step, weights)
        sliding = np.divide(weighted, total, where=total > 0, out=np.zeros(n))
        detail = {}
        for label, (start, end) in intervals.items():
            if end <= start:
                continue
            turn = orientation[start:end] @ orientation[start].T
            angle = np.rad2deg(np.arccos(np.clip((np.trace(turn, axis1=1, axis2=2) - 1) / 2, -1, 1)))
            detail[label] = [
                float(round(v, 5))
                for v in (
                    1000 * np.linalg.norm(rel[start:end] - rel[start], axis=1).max(),
                    angle.max(),
                    1000 * sliding[start:end].sum(),
                    v[start:end].max(),
                )
            ]
        out[side] = detail
    return out


if __name__ == "__main__":
    if len(sys.argv) == 3 and sys.argv[1] == "measure" and sys.argv[2] in CASES:
        measure(sys.argv[2])
        raise SystemExit(0)
    if len(sys.argv) != 4 or sys.argv[2] not in ("t01", "t02") or sys.argv[3] not in CASES:
        raise SystemExit("run|measure|analyze t01|t02 left|right|b7|large")
    action, batch, name = sys.argv[1:]
    if action == "run" and batch == "t02":
        run(name)
    elif action == "measure":
        measure(name, batch)
    elif action == "analyze":
        print(json.dumps(analyze(batch, name), allow_nan=False))
    else:
        raise SystemExit("only t02 may be run")
