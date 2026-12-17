"""Continuous f01 arrival, public selection and i01 rack. No station restart between phases."""

import json
import time
from pathlib import Path
from xml.etree import ElementTree as ET

import mujoco as m
import numpy as np

from sim import feed_transfer, feed_transfer_trial, feed_trial, nero
from sim import nero_index as idx
from sim import nero_integrated as planner
from sim import nero_transfer as tr

OUT = Path(__file__).resolve().parent / "out/nero_integrated/j01"


def build():
    initial = feed_transfer_trial.scene(*feed_transfer_trial.CASES[0])
    world = ET.fromstring(initial).find("worldbody")
    source = world.find("body")
    reference = idx.spec().compile()
    idx.validate(reference)
    assembly = idx.spec()
    parcel = assembly.body("feed_000")
    parcel.pos = np.fromstring(source.get("pos"), sep=" ")
    parcel.quat = np.fromstring(source.get("quat"), sep=" ")
    assembly.worldbody.add_camera(name="feed_top", pos=[0, 0, 1.4], fovy=45)
    model = assembly.compile()
    baseline = nero.build(initial, tr.MOUNTS).compile()
    for key, want in tr.nero_trial.compiled(reference).items():
        actual = getattr(model, key, None)
        if key.startswith("name_"):
            continue
        if key in ("body_pos", "body_quat", "body_invweight0"):
            want = want.copy()
            want[reference.body("feed_000").id] = getattr(baseline, key)[baseline.body("feed_000").id]
        if key in ("dof_M0", "dof_invweight0"):
            want = want.copy()
            want[1:7] = getattr(baseline, key)[:6]
        np.testing.assert_array_equal(actual, want, err_msg=key)
    expected = reference.qpos0.copy()
    expected[1:8] = baseline.qpos0[:7]
    np.testing.assert_array_equal(model.qpos0, expected)
    for key in (
        "timestep",
        "integrator",
        "cone",
        "impratio",
        "solver",
        "iterations",
        "tolerance",
        "noslip_iterations",
        "gravity",
    ):
        np.testing.assert_array_equal(getattr(model.opt, key), getattr(reference.opt, key))
    for key in ("sensor_type", "sensor_objid", "cam_pos", "cam_quat", "cam_fovy"):
        np.testing.assert_array_equal(
            getattr(model, key), getattr(reference if key.startswith("sensor") else baseline, key)
        )
    return initial, model


class Cell:
    belt = nero.Station.belt
    step = nero.Station.step
    trigger = nero.Station.trigger

    def __init__(self, model):
        self.model = model
        self.data = m.MjData(model)
        self.shots = 0


def delivery(lane, enc, ranges, speed):
    speeds = np.zeros(5)
    if speed and idx.permit(lane, enc, ranges, True, True):
        speeds[idx.LANES.index(lane)] = speed
    return speeds


def run(name, lane, click, hold):
    destination = idx.target(lane)
    folder = OUT / name / "trial"
    if OUT.exists() and sum(f.stat().st_size for f in OUT.rglob("*") if f.is_file()) > 300 * 2**20:
        raise ValueError("insufficient budget")
    folder.mkdir(parents=True)
    initial, model = build()
    station = Cell(model)
    data = station.data
    gate = feed_transfer.Gate()
    receivers = np.array([model.geom("receive_" + s).id for s in idx.LANES])
    tr.write(folder, "initial.xml", initial.encode())
    tr.write(folder, "rack.xml", idx.scene().encode())
    tr.save(
        folder,
        "model.npz",
        tr.nero_trial.compiled(model)
        | dict(qpos0=model.qpos0, sensor_type=model.sensor_type, sensor_objid=model.sensor_objid),
    )
    log = {
        k: []
        for k in (
            "t feed speed goal carry qpos qvel ctrl qacc_warmstart xpos xquat actuator_force sensordata niter warnings"
        ).split()
    }
    hit = {k: [] for k in "step index geom flex elem vert dist pos frame force friction solref solimp".split()}
    receipts = []
    distances = []
    scans = []
    ranges = None
    views = []
    timings = []
    phases = {}
    error = None
    base = None
    stable = 0
    path = None
    side = None
    rest = planner.home(planner.press.Arm())
    for k in range(22500):
        try:
            speeds = np.zeros(5)
            goal = np.zeros(16)
            carry = 0.0
            command = np.r_[rest, 0.0]
            if base is not None:
                j = k - base
                enc = data.sensordata.copy()
                if j < 3000:
                    stable, _ = idx.controls(lane, False, j, enc, ranges, stable)
                    command[-1] = destination * planner.smooth(np.clip((j + 1 - 500) / 2000, 0, 1))
                else:
                    i = j - 3000
                    if not idx.aligned(lane, enc):
                        raise ValueError("lost lock")
                    idx.observation(enc, ranges)
                    row = path[i]
                    goal = row[:16]
                    command = np.r_[row[16:32], destination]
                    carry = row[32]
                    speeds = delivery(lane, enc, ranges, row[33])
            data.ctrl[:] = command
            model.geom_surfacevel[receivers, 0] = speeds
            log["t"].append(data.time)
            log["speed"].append(speeds)
            log["feed"].append(gate.speed)
            log["goal"].append(goal)
            log["carry"].append(carry)
            for key in ("qpos", "qvel", "ctrl", "qacc_warmstart"):
                log[key].append(getattr(data, key).copy())
            if path is None:
                receipt = feed_transfer_trial.advance(station, gate)
                if k % 10 == 0:
                    receipts.append(receipt)
                    distances.append(gate.distances)
            else:
                station.step()
            feed_trial.capture(model, data, k, log, hit)
            log["sensordata"].append(data.sensordata.copy())
            if k % 25 == 0:
                ranges = idx.curtain(model, data, data.sensordata[0])
                scans.append(ranges)
            if data.warning.number.any():
                raise ValueError("solver warning")
            if path is not None:
                if k + 1 == phases["stop"][1]:
                    break
                continue
            if gate.zero is None or k - gate.zero < 380 or k % 10:
                continue
            if base is not None:
                if k + 1 != base + 3000:
                    continue
                idx.controls(lane, False, 3000, data.sensordata, ranges, stable)
            started = time.perf_counter()
            frame = station.trigger("feed_top", 1280, 800)
            timings.append(dict(step=k, capture=time.perf_counter() - started))
            tr.save(folder, f"frame{station.shots}.npz", frame)
            started = time.perf_counter()
            try:
                view = planner.observe(frame, receipt, k, click)
            finally:
                timings[-1]["review"] = time.perf_counter() - started
            views.append(view)
            if base is None:
                click = view["click"]
                base = k + 1
                phases = dict(
                    feed=[0, base],
                    check=[base, base + 500],
                    index=[base + 500, base + 2500],
                    lock=[base + 2500, base + 3000],
                )
            else:
                started = time.perf_counter()
                try:
                    side, stages, path = planner.plan(views[0], views[1], hold)
                finally:
                    timings[-1]["plan"] = time.perf_counter() - started
                phases.update({key: [k + 1 + a, k + 1 + b] for key, (a, b) in stages.items()})
        except ValueError as exc:
            error = [k, str(exc)]
            break
    else:
        error = [k, "timeout"]
    arrays = {key: np.asarray(value) for key, value in log.items()}
    arrays.update({"contact_" + key: np.asarray(value) for key, value in hit.items()})
    arrays.update(
        ranges=np.asarray(scans),
        distances=np.asarray(distances),
        final_t=data.time,
        final_ctrl=data.ctrl,
        final_qpos=data.qpos,
        final_qvel=data.qvel,
        final_qacc_warmstart=data.qacc_warmstart,
    )
    tr.save(folder, "trace.npz", arrays)
    tr.write(folder, "receipts.json", json.dumps(receipts, allow_nan=False).encode())
    sources = [
        Path(__file__),
        Path(planner.__file__),
        Path(idx.__file__),
        Path(feed_transfer_trial.__file__),
        Path(planner.feed_read.__file__),
        Path(planner.top_read.__file__),
        Path(nero.__file__),
        Path(tr.__file__),
        Path(feed_transfer.__file__),
        Path(planner.press.__file__),
    ]
    report = dict(
        steps=len(log["t"]),
        error=error,
        phases=phases,
        lane=lane,
        hold=hold,
        point=click,
        side=side,
        views=views,
        timings=timings,
        receivers=receivers.tolist(),
        geoms=[model.geom(i).name or model.body(b).name for i, b in enumerate(model.geom_bodyid)],
        mujoco=m.__version__,
        sha256={p.name: tr.digest(p) for p in [*sources, *folder.iterdir()]},
    )
    tr.write(folder, "report.json", json.dumps(report, allow_nan=False, indent=1).encode())
    print(name, report["steps"], error, timings, flush=True)


if __name__ == "__main__":
    run("normal", "A", None, False)
    run("hold", "A", None, True)
    run("wrong", "Q", None, False)
    run("reject", "A", [0, 0], False)
