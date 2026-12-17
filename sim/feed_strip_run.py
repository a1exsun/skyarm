"""One serial k03 matrix. No camera or transport commands."""

import hashlib
import io
import json
from pathlib import Path

import mujoco as m
import numpy as np

from sim import feed_strip as strip
from sim import feed_strip_trial as trial
from sim import feed_trial
from sim import nero_integrated as planner
from sim import nero_integrated_trial as joint

ROOT = Path(__file__).resolve().parent / "out/feed_strip/k03"


def record(case, separate):
    model = trial.build(case, separate)
    station = joint.Cell(model)
    data = station.data
    home = np.r_[planner.home(planner.press.Arm()), 0.0]
    log = {
        key: [] for key in "t qpos qvel qacc_warmstart ctrl xpos xquat actuator_force niter warnings sensordata".split()
    }
    hit = {key: [] for key in "step index geom flex elem vert dist pos frame force friction solref solimp".split()}
    for k in range(500):
        data.ctrl[:] = home
        log["t"].append(data.time)
        for key in ("qpos", "qvel", "qacc_warmstart", "ctrl"):
            log[key].append(getattr(data, key).copy())
        station.step()
        feed_trial.capture(model, data, k, log, hit)
        log["sensordata"].append(data.sensordata.copy())
        if data.warning.number.any():
            break
    arrays = {k: np.asarray(v) for k, v in log.items()}
    arrays.update({"contact_" + k: np.asarray(v) for k, v in hit.items()})
    arrays.update(
        final_t=data.time,
        final_qpos=data.qpos,
        final_qvel=data.qvel,
        final_qacc_warmstart=data.qacc_warmstart,
        geom_name=np.array([model.geom(i).name for i in range(model.ngeom)]),
        geom_bodyid=model.geom_bodyid,
        geom_pos=model.geom_pos,
        geom_size=model.geom_size,
        site_pos=model.site_pos,
        site_size=model.site_size,
        site_bodyid=model.site_bodyid,
        sensor_objid=model.sensor_objid,
        sensor_type=model.sensor_type,
        body_name=np.array([model.body(i).name for i in range(model.nbody)]),
        iterations=model.opt.iterations,
    )
    with io.BytesIO() as buf:
        np.savez_compressed(buf, **arrays)
        return buf.getvalue(), len(log["t"])


def run():
    ROOT.mkdir(parents=True)
    files = [Path(__file__), Path(__file__).with_name("FEED_STRIP.md")]
    files.extend(
        Path(module.__file__)
        for module in (
            strip,
            trial,
            feed_trial,
            joint,
            planner,
            trial.idx,
            trial.plant,
            trial.dock,
            trial.tail,
            joint.nero,
        )
    )
    report = dict(
        mujoco=m.__version__, cases=[], sha256={f.name: hashlib.sha256(f.read_bytes()).hexdigest() for f in files}
    )
    try:
        for separate in (False, True):
            for i, case in enumerate(strip.CASES):
                name = f"{int(separate)}_{i:02d}.npz"
                blob, count = record(case, separate)
                if sum(f.stat().st_size for f in ROOT.iterdir()) + len(blob) > 63 * 2**20:
                    raise ValueError("matrix budget")
                with (ROOT / name).open("xb") as f:
                    f.write(blob)
                report["sha256"][name] = hashlib.sha256(blob).hexdigest()
                report["cases"].append([name, case, count])
                if count != 500:
                    raise ValueError("aborted")
    finally:
        with (ROOT / "report.json").open("x") as f:
            json.dump(report, f, allow_nan=False)
