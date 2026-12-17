"""One-shot, serial, private development measurements. Run as python -m sim.feed_trial a01."""

import hashlib
import io
import json
import sys
from pathlib import Path

import mujoco as m
import numpy as np

from sim import feed_cell, feed_sense, nero

OUT = Path(__file__).resolve().parent / "out/feed_arrival"
CASES = {
    "legacy": (1, ("small",), "legacy"),
    "side": (1, ("small",), "parcel_v2"),
    "cube": (0, ("probe",), "parcel_v2"),
    "offset": (2, ("probe",), "parcel_v2"),
    "edge": (2, ("letter",), "parcel_v2"),
    "roll": (1, ("drum",), "parcel_v2"),
    "pair": (0, ("letter", "small"), "parcel_v2"),
}


def sample(model, data):
    result = np.full((2, len(feed_sense.X)), -1.0)
    for i, sign in enumerate((-1, 1)):
        ray = np.array([0.0, -sign, 0.0])
        for j, x in enumerate(feed_sense.X):
            start = np.array([x, sign * feed_sense.Y, feed_sense.Z])
            r = m.mj_ray(model, data, start, ray, None, True, -1, None)
            for f in range(model.nflex):
                v = m.mj_rayFlex(model, data, 0, False, False, True, False, f, start, ray, None)
                if v >= 0 and (r < 0 or v < r):
                    r = v
            if 0 <= r <= 2 * feed_sense.Y:
                result[i, j] = r
    return result


def capture(model, data, step, log, hit):
    log["xpos"].append(data.xpos.copy())
    log["xquat"].append(data.xquat.copy())
    log["actuator_force"].append(data.actuator_force.copy())
    log["niter"].append(data.solver_niter.max())
    log["warnings"].append(data.warning.number.copy())
    for i, c in enumerate(data.contact):
        force = np.zeros(6)
        m.mj_contactForce(model, data, i, force)
        for k, v in zip(
            hit,
            (step, i, c.geom, c.flex, c.elem, c.vert, c.dist, c.pos, c.frame, force, c.friction, c.solref, c.solimp),
            strict=True,
        ):
            hit[k].append(np.array(v))


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def run(folder):
    scene = (folder / "scene.xml").read_text()
    station = nero.Station(scene)
    model, data = station.model, station.data
    gate = feed_sense.StopGate()
    dt = model.opt.timestep
    every = round(feed_sense.PERIOD / dt)
    if dt != 0.002 or model.nflex:
        raise ValueError("only registered rigid cases")
    belt = model.geom("feed_belt").id
    log = {
        k: []
        for k in (
            "t",
            "speed",
            "qpos",
            "qvel",
            "ctrl",
            "xpos",
            "xquat",
            "actuator_force",
            "niter",
            "warnings",
            "sample_step",
            "distances",
            "status",
        )
    }
    hit = {
        k: []
        for k in (
            "step",
            "index",
            "geom",
            "flex",
            "elem",
            "vert",
            "dist",
            "pos",
            "frame",
            "force",
            "friction",
            "solref",
            "solimp",
        )
    }
    stop = None
    for step in range(round(7 / dt)):
        log["t"].append(data.time)
        log["speed"].append(model.geom_surfacevel[belt, 0])
        log["qpos"].append(data.qpos.copy())
        log["qvel"].append(data.qvel.copy())
        log["ctrl"].append(data.ctrl.copy())
        station.step()
        capture(model, data, step, log, hit)
        if data.warning.number.any():
            break
        if step % every == 0:
            distances = sample(model, data)
            status = gate.update(distances)
            log["sample_step"].append(step)
            log["distances"].append(distances)
            log["status"].append(status)
            if stop is None and status not in feed_sense.MOVING:
                station.belt(0.0)
                stop = step
        if stop is not None and step - stop >= round(0.75 / dt):
            break
    arrays = {k: np.array(v) for k, v in log.items()} | {"contact_" + k: np.array(v) for k, v in hit.items()}
    path = folder / "trace.npz"
    with io.BytesIO() as buf:
        np.savez_compressed(buf, **arrays)
        if sum(p.stat().st_size for p in OUT.rglob("*") if p.is_file()) + buf.tell() > 191 * 2**20:
            raise ValueError("archive cap")
        path.write_bytes(buf.getbuffer())
    report = dict(
        status=gate.status,
        stop_sample=stop,
        steps=len(log["t"]),
        warnings=data.warning.number.tolist(),
        bodies=[model.body(i).name for i in range(model.nbody)],
        geoms={str(i): model.body(model.geom_bodyid[i]).name for i in range(model.ngeom)},
        belt=belt,
        priority=model.geom_priority.tolist(),
        friction=model.geom_friction.tolist(),
        solref=model.geom_solref.tolist(),
        solimp=model.geom_solimp.tolist(),
        trace=digest(path),
        xml=digest(folder / "scene.xml"),
    )
    (folder / "report.json").write_text(json.dumps(report, indent=1) + "\n")
    print(folder.name, gate.status, stop, path.stat().st_size, flush=True)


def main(tag):
    if not tag.isidentifier():
        raise ValueError("fresh tag required")
    root = OUT / tag
    root.mkdir(parents=True)
    scenes = {}
    for name, (seed, kinds, material) in CASES.items():
        folder = root / name
        folder.mkdir()
        path = folder / "scene.xml"
        path.write_text(feed_cell.build(seed, kinds, material=material))
        scenes[name] = digest(path)
    plan = dict(
        cases=CASES,
        scenes=scenes,
        mujoco=m.__version__,
        stock=nero.MANIFEST,
        source={
            p.name: digest(p) for p in map(Path, (__file__, feed_cell.__file__, feed_sense.__file__, nero.__file__))
        },
    )
    (root / "plan.json").write_text(json.dumps(plan, indent=1) + "\n")
    for name in CASES:
        try:
            run(root / name)
        except Exception as e:
            (root / name / "failed.txt").write_text(str(e))
            raise


if __name__ == "__main__":
    main(sys.argv[1])
