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


def sample(model, data, axis=feed_sense.X):
    result = np.full((2, len(axis)), -1.0)
    for i, sign in enumerate((-1, 1)):
        ray = np.array([0.0, -sign, 0.0])
        for j, x in enumerate(axis):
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


def advance(station, gate):
    """One step; gate.speed is the command for this step before calling, and the next after."""
    if station.model.opt.timestep != gate.dt:
        raise ValueError("gate clock mismatch")
    station.belt(gate.speed)
    station.step()
    if gate.step % gate.every == 0:
        distances = sample(station.model, station.data, feed_sense.LONG_X)
        gate.update(distances)
    gate.step += 1
    return gate.receipt()


def run(folder, drive=None, *, adaptive=False):
    scene = (folder / "scene.xml").read_text()
    station = nero.Station(scene)
    model, data = station.model, station.data
    controller = feed_sense.AdaptiveGate if adaptive else feed_sense.RampGate
    gate = feed_sense.StopGate() if drive is None else controller(**drive)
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
    receipts = []
    for step in range(round((7 if drive is None else 7.5) / dt)):
        log["t"].append(data.time)
        log["speed"].append(model.geom_surfacevel[belt, 0] if drive is None else gate.speed)
        log["qpos"].append(data.qpos.copy())
        log["qvel"].append(data.qvel.copy())
        log["ctrl"].append(data.ctrl.copy())
        if drive is None:
            station.step()
        else:
            reply = advance(station, gate)
        capture(model, data, step, log, hit)
        if data.warning.number.any():
            break
        if step % every == 0:
            if drive is None:
                distances = sample(model, data)
                status = gate.update(distances)
            else:
                receipts.append(reply)
                distances = gate.distances
                status = reply["status"]
                stop = gate.zero
            log["sample_step"].append(step)
            log["distances"].append(distances)
            log["status"].append(status)
            if drive is None and stop is None and status not in feed_sense.MOVING:
                station.belt(0.0)
                stop = step
        if stop is not None and step - stop >= round(0.75 / dt):
            break
    arrays = {k: np.array(v) for k, v in log.items()} | {"contact_" + k: np.array(v) for k, v in hit.items()}
    if drive is not None:
        if isinstance(gate, feed_sense.AdaptiveGate):
            arrays |= dict(final_t=data.time, final_qpos=data.qpos, final_qvel=data.qvel, final_ctrl=data.ctrl)
        (folder / "receipts.json").write_text(json.dumps(receipts, allow_nan=False))
    path = folder / "trace.npz"
    with io.BytesIO() as buf:
        np.savez_compressed(buf, **arrays)
        if sum(p.stat().st_size for p in OUT.rglob("*") if p.is_file()) + buf.tell() > 191 * 2**20:
            raise ValueError("archive cap")
        if (
            drive is not None
            and sum(p.stat().st_size for p in folder.parent.rglob("*") if p.is_file()) + buf.tell() > 127 * 2**20
        ):
            raise ValueError("incremental cap")
        path.write_bytes(buf.getbuffer())
    report = dict(
        status=gate.status,
        brake_sample=None if drive is None else gate.brake,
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
    if isinstance(gate, feed_sense.AdaptiveGate):
        report["boost_sample"] = gate.boost
    (folder / "report.json").write_text(json.dumps(report, indent=1) + "\n")
    print(folder.name, gate.status, stop, path.stat().st_size, flush=True)


def main(tag):
    if not tag.isidentifier():
        raise ValueError("fresh tag required")
    root = OUT / tag
    root.mkdir(parents=True)
    scenes = {}
    cases = dict(CASES)
    drives = {}
    if tag == "a02":
        cases["large"] = (10, ("b7",), "parcel_v2")
        # Public line commands in preregistered order, no case input to the controller.
        speeds = (
            0.2028419214991082,
            0.2028419214991082,
            0.3235517147592581,
            0.3425258262211723,
            0.3425258262211723,
            0.2028419214991082,
            0.3088522484998514,
            0.2771384410972852,
        )
        drives = {
            name: dict(target=target, cruise=speed)
            for name, target, speed in zip(cases, (0.0,) * 7 + (0.30,), speeds, strict=True)
        }
    frozen = OUT / "a02"
    if tag == "a03":
        if digest(frozen / "plan.json") != "32289339462acb2070eae4227c99016918e6e8381837a7f8bca6a171ada60e6a":
            raise ValueError("a02 manifest")
        original = json.loads((frozen / "plan.json").read_text())
        cases, drives = original["cases"], original["drives"]
    for name, (seed, kinds, material) in cases.items():
        folder = root / name
        folder.mkdir()
        path = folder / "scene.xml"
        if tag == "a03":
            path.write_bytes((frozen / name / "scene.xml").read_bytes())
            if digest(path) != original["scenes"][name]:
                raise ValueError("a02 scene")
        else:
            path.write_text(feed_cell.build(seed, kinds, material=material))
        scenes[name] = digest(path)
        if drives and name in CASES and scenes[name] != digest(OUT / "a01" / name / "scene.xml"):
            raise ValueError("changed frozen scene")
    plan = dict(
        cases=cases,
        drives=drives,
        scenes=scenes,
        mujoco=m.__version__,
        stock=nero.MANIFEST,
        source={
            p.name: digest(p) for p in map(Path, (__file__, feed_cell.__file__, feed_sense.__file__, nero.__file__))
        },
    )
    (root / "plan.json").write_text(json.dumps(plan, indent=1) + "\n")
    for name in cases:
        try:
            run(root / name, drives.get(name), adaptive=tag == "a03")
        except Exception as e:
            (root / name / "failed.txt").write_text(str(e))
            raise


if __name__ == "__main__":
    main(sys.argv[1])
