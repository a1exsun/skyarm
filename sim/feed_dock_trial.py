"""k01. Independent static build and two separate trials. No camera, no arm motion plan."""

import json
import math
import sys
from pathlib import Path

import mujoco as m
import numpy as np

from sim import feed_dock as d
from sim import feed_tail as tail
from sim import feed_trial
from sim import nero_index as idx
from sim import nero_integrated as planner
from sim import nero_integrated_trial as joint
from sim import nero_transfer as tr

ROOT = Path(__file__).resolve().parent / "out/feed_dock/k01"


def plate(body, name, x, y, z, length, theta, mass):
    # Local x runs along the upper face. Rotate the centre offset too.
    for rail in (False, True):
        depth = 0.01 if rail else 0.02
        body.add_geom(
            name=("mirror_" if rail else "") + name,
            type=m.mjtGeom.mjGEOM_BOX,
            pos=[x + depth * math.sin(theta), y + (0.282 if rail else 0), z - depth * math.cos(theta)],
            size=[length / 2, 0.002 if rail else 0.27, 0.03 if rail else 0.02],
            quat=[math.cos(theta / 2), 0, -math.sin(theta / 2), 0],
            mass=mass * (0.04 if rail else 0.96),
            friction=[1, 0.005, 0.0001],
        )


def build(case):
    if case not in ("empty", "seam"):
        raise ValueError("case")
    spec = idx.spec()
    parcel = spec.body("feed_000")
    if case == "empty":
        spec.delete(parcel)
    else:
        parcel.pos = [6.70, 0, 0.0302]
    rack = spec.body("receiver_rack")
    ends = []
    for lane, y in zip(idx.LANES, idx.OFFSETS, strict=True):
        parts = list(d.spans(lane))
        length = sum(p[2] for p in parts)
        for i, (x, z, w, a) in enumerate(parts):
            name = f"grade_{lane}_{i}"
            plate(rack, name, x, y, z, w, a, 132 * w / length)
        ends.append(name)
        end = tail.outlet(lane)
        plate(spec.worldbody, "fixed_" + lane, (d.ENTRY + end) / 2, 0, tail.level(lane), end - d.ENTRY, 0, 0)
    model = spec.compile()
    reference = idx.spec().compile()
    idx.validate(reference)
    for key in (
        "actuator_gainprm",
        "actuator_biasprm",
        "actuator_ctrlrange",
        "actuator_forcerange",
        "actuator_trntype",
        "actuator_gear",
        "actuator_forcelimited",
        "actuator_ctrllimited",
        "sensor_type",
    ):
        np.testing.assert_array_equal(getattr(model, key), getattr(reference, key))
    for motor in range(model.nu):
        expected = reference.joint(reference.actuator_trnid[motor, 0]).name
        if model.joint(model.actuator_trnid[motor, 0]).name != expected:
            raise ValueError("transmission")
    if model.njnt != 19 + (case == "seam") or model.neq != 2 or model.opt.timestep != 0.002:
        raise ValueError("plant")
    np.testing.assert_allclose(model.body("receiver_rack").mass, 760)
    edges = []
    for lane, name in zip(idx.LANES, ends, strict=True):
        moving = model.geom(name)
        fixed = model.geom("fixed_" + lane)
        for geom in (moving, fixed):
            np.testing.assert_allclose(geom.quat, [1, 0, 0, 0])
        a = moving.pos + moving.size * [1, 0, 1]
        b = fixed.pos + fixed.size * [-1, 0, 1]
        edges.append([float(b[0] - a[0]), float(b[2] - a[2]), float(b[1] - a[1] - idx.target(lane))])
    if any(not 0 <= gap <= 0.006000001 or abs(dz) > 0.0005 or abs(dy) > 0.001 for gap, dz, dy in edges):
        raise ValueError("geometry")
    return model, edges


def origins():
    points = np.empty((*d.SHAPE, 3))
    for i, (lane, y) in enumerate(zip(idx.LANES, idx.OFFSETS, strict=True)):
        for j, x in enumerate(d.GRID):
            moving = j < len(d.RACK)
            h = tail.profile(lane, x)[0] if moving else tail.level(lane)
            for k, z in enumerate(d.HEIGHTS):
                points[i, j, k] = [x, (y if moving else 0) - 0.275, h + z]
    return points


def sample(model, data, grid, offset):
    points = grid.copy()
    points[:, : len(d.RACK), :, 1] += offset
    ray = np.array([0.0, 1.0, 0.0])
    return np.array([m.mj_ray(model, data, p, ray, None, True, -1, None) for p in points.reshape(-1, 3)]).reshape(
        d.SHAPE
    )


def save(folder, name, arrays):
    with tr.io.BytesIO() as buf:
        np.savez_compressed(buf, **arrays)
        if sum(p.stat().st_size for p in ROOT.rglob("*") if p.is_file()) + buf.tell() > 99 * 2**20:
            raise ValueError("budget")
        tr.write(folder, name, buf.getbuffer())


def run(case):
    model, edges = build(case)
    folder = ROOT / case
    folder.mkdir(parents=True)
    model.flg_surfacevel = 1
    station = joint.Cell(model)
    data = station.data
    grid = origins()
    receivers = np.array([model.geom(n).id for n in ("receive_C", "grade_C_0", "fixed_C")])
    save(
        folder,
        "model.npz",
        tr.nero_trial.compiled(model)
        | dict(
            qpos0=model.qpos0,
            sensor_type=model.sensor_type,
            sensor_objid=model.sensor_objid,
            grid=grid,
            name_geom=np.array([model.geom(i).name for i in range(model.ngeom)]),
        ),
    )
    arm = planner.home(planner.press.Arm())
    log = {
        k: []
        for k in "t qpos qvel ctrl qacc_warmstart xpos xquat actuator_force niter warnings sensordata speed".split()
    }
    hit = {k: [] for k in "step index geom flex elem vert dist pos frame force friction solref solimp".split()}
    ranges = []
    states = []
    error = None
    watch = d.Crossing()
    count = 3000 if case == "empty" else 500 + d.SEND + 350
    stable = 0
    for k in range(count):
        try:
            position, speed = d.schedule(case, k)
            if k >= 500 and stable < 125 and (case == "seam" or k == 500):
                raise ValueError("not stable")
            data.ctrl[:] = np.r_[arm, position]
            model.geom_surfacevel[receivers, 0] = speed
            log["t"].append(data.time)
            log["speed"].append(model.geom_surfacevel[receivers, 0].copy())
            for key in ("qpos", "qvel", "ctrl", "qacc_warmstart"):
                log[key].append(getattr(data, key).copy())
            station.step()
            feed_trial.capture(model, data, k, log, hit)
            enc = data.sensordata.copy()
            log["sensordata"].append(enc)
            d.parked(enc)
            stable = stable + 1 if idx.aligned("C", enc) else 0
            if data.warning.number.any():
                raise ValueError("warning")
            if k % 10 == 0:
                obs = sample(model, data, grid, enc[0])
                ranges.append(obs)
                if case == "empty":
                    if d.occupied(obs).any():
                        raise ValueError("occupied")
                    states.append("empty")
                else:
                    states.append(watch.check(k, enc, obs, speed))
        except ValueError as exc:
            error = [k, str(exc)]
            break
    arrays = {k: np.asarray(v) for k, v in log.items()}
    arrays.update({"contact_" + k: np.asarray(v) for k, v in hit.items()})
    arrays.update(
        ranges=np.asarray(ranges),
        states=np.asarray(states),
        final_t=data.time,
        final_qpos=data.qpos,
        final_qvel=data.qvel,
        final_ctrl=data.ctrl,
        final_qacc_warmstart=data.qacc_warmstart,
    )
    save(folder, "trace.npz", arrays)
    files = [
        Path(module.__file__) for module in (d, tail, idx, tr, feed_trial, joint, planner, joint.nero, planner.press)
    ]
    files.extend([Path(__file__), Path(__file__).with_name("FEED_DOCK.md"), *folder.iterdir()])
    report = dict(
        case=case,
        steps=len(log["t"]),
        expected=count,
        error=error,
        edges=edges,
        iterations=model.opt.iterations,
        receivers=receivers.tolist(),
        mujoco=m.__version__,
        sha256={p.name: tr.digest(p) for p in files},
    )
    tr.write(folder, "report.json", json.dumps(report, allow_nan=False, indent=1).encode())
    print(case, len(log["t"]), error)


if __name__ == "__main__":
    run(sys.argv[1])
