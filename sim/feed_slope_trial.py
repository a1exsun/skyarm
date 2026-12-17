"""K06. Standalone short B approach. No renderer or upstream actuation."""

import hashlib
import io
import json
from pathlib import Path

import mujoco as m
import numpy as np

from sim import feed_dock as dock
from sim import feed_dock_trial as plant
from sim import feed_slope as slope
from sim import feed_tail as tail
from sim import feed_trial
from sim import nero_index as idx
from sim import nero_integrated as planner
from sim import nero_integrated_trial as joint
from sim import nero_transfer as tr

ROOT = Path(__file__).resolve().parent / "out/feed_pair/k06"


def build(case):
    if case not in slope.CASES:
        raise ValueError("case")
    spec = idx.spec()
    spec.body("feed_000").pos = [1.12, -0.6, 0.0302]
    rack = spec.body("receiver_rack")
    groups = []
    for lane, y in zip(idx.LANES, idx.OFFSETS, strict=True):
        parts = list(slope.spans(case) if lane == "B" else dock.spans(lane))
        length = sum(part[2] for part in parts)
        group = ["receive_" + lane]
        for i, (x, z, w, a) in enumerate(parts):
            name = f"grade_{lane}_{i}"
            plant.plate(rack, name, x, y, z, w, a, 132 * w / length)
            group.append(name)
        end = tail.outlet(lane)
        h = tail.level(lane)
        support = spec.worldbody.add_body(name="stand_" + lane)
        plant.plate(support, "fixed_" + lane, (dock.ENTRY + end) / 2, 0, h, end - dock.ENTRY, 0, 0)
        groups.append(group + ["fixed_" + lane])
        for zone, body, start, stop, cy, cz, half in (
            ("deck", rack, 0.11, tail.DOCK, y, h / 2, abs(h) / 2 + 0.02),
            ("exit", rack, tail.DOCK - 0.1, tail.DOCK, y, h, 0.02),
            ("entry", support, dock.ENTRY, dock.ENTRY + 0.1, 0, h, 0.02),
            ("slot", support, dock.ENTRY, dock.ENTRY + 0.86, 0, h, 0.02),
            ("full", support, dock.ENTRY, end, 0, h, 0.02),
        ):
            key = zone + "_" + lane
            body.add_site(
                name=key,
                type=m.mjtGeom.mjGEOM_BOX,
                pos=[(start + stop) / 2, cy, cz],
                size=[(stop - start) / 2 + 0.0001, 0.2701, half],
                rgba=[0, 0, 0, 0],
            )
            spec.add_sensor(name=key, type=m.mjtSensor.mjSENS_TOUCH, objtype=m.mjtObj.mjOBJ_SITE, objname=key)
    model = spec.compile()
    ref = idx.spec().compile()
    idx.validate(ref)
    if (model.njnt, model.neq, model.nsensordata, model.opt.timestep) != (20, 2, 55, 0.002):
        raise ValueError("paired assembly")
    for attr in (
        "actuator_gainprm",
        "actuator_biasprm",
        "actuator_gear",
        "actuator_ctrlrange",
        "actuator_forcerange",
        "actuator_trntype",
        "actuator_forcelimited",
        "actuator_ctrllimited",
    ):
        np.testing.assert_array_equal(getattr(model, attr), getattr(ref, attr))
    for motor in range(model.nu):
        if model.joint(model.actuator_trnid[motor, 0]).name != ref.joint(ref.actuator_trnid[motor, 0]).name:
            raise ValueError("transmission")
    for actual, expected in zip(model.sensor_objid[:30], ref.sensor_objid, strict=True):
        if model.joint(actual).name != ref.joint(expected).name:
            raise ValueError("encoder mapping")
    for j in range(25):
        if (
            model.sensor_type[30 + j] != m.mjtSensor.mjSENS_TOUCH
            or model.sensor(30 + j).name != model.site(model.sensor_objid[30 + j]).name
        ):
            raise ValueError("pressure strip mapping")
    np.testing.assert_array_equal(model.sensor_type[:30], ref.sensor_type)
    np.testing.assert_allclose(model.body("receiver_rack").mass, 760)
    np.testing.assert_array_equal(model.geom("feed_belt").size, ref.geom("feed_belt").size)
    np.testing.assert_array_equal(model.geom("feed_belt").pos, ref.geom("feed_belt").pos)
    np.testing.assert_allclose(model.body("feed_000").mass, 0.18)
    np.testing.assert_allclose(model.geom("feed_000").size, 0.03)
    np.testing.assert_allclose(model.body("feed_000").pos, [1.12, -0.6, 0.0302])
    model.flg_surfacevel = 1
    grid = plant.origins()
    for i, x in enumerate(dock.RACK):
        grid[1, i, :, 2] = slope.height(case, x) + np.asarray(dock.HEIGHTS)
    return model, grid, np.array([model.geom(n).id for n in groups[1]])


def save(folder, name, arrays):
    with io.BytesIO() as buf:
        np.savez_compressed(buf, **arrays)
        if sum(p.stat().st_size for p in ROOT.rglob("*") if p.is_file()) + buf.tell() > 95 * 2**20:
            raise ValueError("budget")
        with (folder / name).open("xb") as f:
            f.write(buf.getbuffer())


def run(case):
    model, grid, receivers = build(case)
    folder = ROOT / case
    folder.mkdir(parents=True)
    station = joint.Cell(model)
    data = station.data
    save(
        folder,
        "model.npz",
        tr.nero_trial.compiled(model)
        | dict(
            qpos0=model.qpos0,
            grid=grid,
            receivers=receivers,
            sensor_type=model.sensor_type,
            sensor_objid=model.sensor_objid,
            site_bodyid=model.site_bodyid,
            site_size=model.site_size,
            site_pos=model.site_pos,
            name_geom=np.array([model.geom(i).name for i in range(model.ngeom)]),
        ),
    )
    arm = planner.home(planner.press.Arm())
    log = {
        k: []
        for k in "t qpos qvel ctrl qacc_warmstart xpos xquat actuator_force niter warnings sensordata speed".split()
    }
    hit = {k: [] for k in "step index geom flex elem vert dist pos frame force friction solref solimp".split()}
    watch = slope.Watch(case)
    raw = []
    error = None
    for k in range(slope.LIMIT):
        try:
            data.ctrl[:] = np.r_[arm, 0.0]
            model.geom_surfacevel[receivers, 0] = watch.speed
            log["t"].append(data.time)
            log["speed"].append(model.geom_surfacevel[receivers, 0].copy())
            for key in ("qpos", "qvel", "ctrl", "qacc_warmstart"):
                log[key].append(getattr(data, key).copy())
            station.step()
            feed_trial.capture(model, data, k, log, hit)
            enc = data.sensordata.copy()
            log["sensordata"].append(enc)
            ranges = None
            if k % 10 == 0:
                ranges = plant.sample(model, data, grid, enc[0])
                raw.append(ranges)
            if data.warning.number.any() or data.solver_niter.max() >= model.opt.iterations:
                raise ValueError("solver")
            watch.update(k, enc, ranges)
            if watch.done:
                break
        except Exception as exc:
            error = [k, type(exc).__name__, str(exc)]
            break
    arrays = {key: np.asarray(value) for key, value in log.items()}
    arrays.update({"contact_" + key: np.asarray(value) for key, value in hit.items()})
    arrays.update(
        ranges=np.asarray(raw),
        final_t=data.time,
        final_qpos=data.qpos,
        final_qvel=data.qvel,
        final_ctrl=data.ctrl,
        final_qacc_warmstart=data.qacc_warmstart,
    )
    save(folder, "trace.npz", arrays)
    files = [
        Path(module.__file__)
        for module in (
            slope,
            slope.pair,
            dock,
            plant,
            tail,
            idx,
            tr,
            feed_trial,
            joint,
            planner,
            joint.nero,
            planner.press,
        )
    ]
    files.extend([Path(__file__), Path(__file__).with_name("FEED_SLOPE.md"), *folder.iterdir()])
    report = dict(
        case=case,
        setting=slope.CASES[case],
        steps=len(log["t"]),
        error=error,
        first=watch.first,
        alarms=watch.alarms,
        zero=watch.zero,
        iterations=model.opt.iterations,
        mujoco=m.__version__,
        sha256={p.name: hashlib.sha256(p.read_bytes()).hexdigest() for p in files},
    )
    with (folder / "report.json").open("x") as f:
        json.dump(report, f, allow_nan=False)
    return report
