"""K07. Standalone short B approach. No renderer or upstream actuation."""

import hashlib
import io
import json
from pathlib import Path

import mujoco as m
import numpy as np

from sim import feed_dock as dock
from sim import feed_dock_trial as plant
from sim import feed_parallax as optics
from sim import feed_slope as slope
from sim import feed_slope_trial as fixture
from sim import feed_tail as tail
from sim import feed_trial
from sim import nero_index as idx
from sim import nero_integrated as planner
from sim import nero_integrated_trial as joint
from sim import nero_transfer as tr

ROOT = Path(__file__).resolve().parent / "out/feed_pair/k07"


def survey(model, data, line, grid, offset):
    side, roof = optics.origins(line, grid)
    origins = np.vstack((side.reshape(-1, 3), roof.reshape(-1, 3)))
    origins[:, 1] += offset
    directions = np.zeros_like(origins)
    directions[:402, 1] = 1.0
    directions[402:, 2] = -1.0
    stamps = [data.time]
    values = []
    for i, (point, ray) in enumerate(zip(origins, directions, strict=True)):
        if i == 402:
            stamps.append(data.time)
        values.append(m.mj_ray(model, data, point, ray, None, True, -1, None))
    stamps.append(data.time)
    return origins, directions, np.asarray(values), stamps


class Watch(slope.Watch):
    def __init__(self, case):
        super().__init__("reference")
        self.limit, self.rise = optics.PROFILES[case]
        self.latch = optics.Latch()

    def update(self, k, enc, ranges):
        issued = self.speed
        super().update(k, enc, ranges)
        if k >= slope.START:
            alarm = self.latch.observe(k - slope.START, enc[35], ranges)
            if alarm and self.zero is None:
                self.first = [k, alarm[1]]
                self.alarms.append([k, [alarm[1]]])
                self.zero = k + slope.STOP
                self.initial = issued
                self.speed = issued * dock.ramp((slope.STOP - 1) / slope.STOP)
        if self.zero is None:
            self.speed = self.limit * dock.ramp((self.step - slope.START) / self.rise)


def save(folder, name, arrays):
    with io.BytesIO() as buf:
        np.savez_compressed(buf, **arrays)
        if sum(p.stat().st_size for p in ROOT.rglob("*") if p.is_file()) + buf.tell() > 95 * 2**20:
            raise ValueError("budget")
        with (folder / name).open("xb") as f:
            f.write(buf.getbuffer())


def run(case):
    watch = Watch(case)
    model, grid, receivers = fixture.build("reference")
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
    samples = []
    rejected = []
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
                line = ranges[1, :273]
                try:
                    optics.edge(line)
                except ValueError as exc:
                    if ((line[:, 0] < 0.554) != (line[:, 1] < 0.554)).any():
                        rejected.append([k, str(exc)])
                else:
                    samples.append((k, *survey(model, data, line, grid[1, :273], enc[0])))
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
    for i, key in enumerate(("survey_step", "origin", "direction", "distance", "post_time")):
        arrays[key] = np.asarray([row[i] for row in samples])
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
            optics,
            fixture,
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
    files.extend([Path(__file__), Path(__file__).with_name("FEED_PARALLAX_CAPTURE.md"), *folder.iterdir()])
    report = dict(
        case=case,
        setting=optics.PROFILES[case],
        steps=len(log["t"]),
        error=error,
        first=watch.first,
        alarms=watch.alarms,
        rejected=rejected,
        zero=watch.zero,
        iterations=model.opt.iterations,
        mujoco=m.__version__,
        sha256={p.name: hashlib.sha256(p.read_bytes()).hexdigest() for p in files},
    )
    with (folder / "report.json").open("x") as f:
        json.dump(report, f, allow_nan=False)
    return report
