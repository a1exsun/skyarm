"""Serial development arrivals on the t02 stationary receiver."""

import json
import shutil
import sys
from pathlib import Path
from xml.etree import ElementTree as ET

import mujoco as m
import numpy as np

from sim import feed_cell, feed_transfer, feed_trial, nero, nero_transfer

ROOT = Path(__file__).resolve().parent / "out/feed_transfer/f01"
CASES = (
    (0, ("probe",)),
    (10, ("b7",)),
    (10, ("large",)),
    (2, ("probe",)),
    (5, ("b7",)),
    (13, ("large",)),
    (0, ("large",)),
    (14, ("probe",)),
    (22, ("probe", "drum")),
    (1, ("drum",)),
    (2, ("letter",)),
    (0, ("letter", "small")),
)


def scene(seed, kinds):
    root = ET.fromstring(nero_transfer.scene("left"))
    world = root.find("worldbody")
    world.remove(world.find("body"))
    source = ET.fromstring(feed_cell.build(seed, kinds, material="parcel_v2")).find("worldbody")
    world.append(source.find("camera"))
    world.extend(source.findall("body"))
    return ET.tostring(root, encoding="unicode")


def sample(model, data):
    d = np.full((5, 2, len(feed_transfer.X)), -1.0)
    for i, z in enumerate(feed_transfer.Z):
        for j, sign in enumerate((-1, 1)):
            ray = np.array([0.0, -sign, 0.0])
            for k, x in enumerate(feed_transfer.X):
                start = np.array([x, sign * feed_transfer.Y, z])
                r = nero.ray(model, data, start, ray)
                if 0 <= r <= 2 * feed_transfer.Y:
                    d[i, j, k] = r
    return d


def advance(station, gate):
    if station.model.opt.timestep != feed_transfer.DT:  # a flex bag is fine: sample() rays reach it via nero.ray
        raise ValueError("unsupported clock")
    station.belt(gate.speed)
    station.step()
    if gate.step % feed_transfer.EVERY == 0:
        distances = sample(station.model, station.data)
        gate.update(distances)
    gate.step += 1
    return gate.receipt()


def write(path, obj):
    with path.open("x") as f:
        json.dump(obj, f, allow_nan=False)


def run(folder):
    station = nero.Station((folder / "scene.xml").read_text(), nero_transfer.MOUNTS)
    model, data = station.model, station.data
    gate = feed_transfer.Gate()
    log = {k: [] for k in "t speed qpos qvel ctrl xpos xquat actuator_force niter warnings".split()}
    hit = {k: [] for k in "step index geom flex elem vert dist pos frame force friction solref solimp".split()}
    samples = []
    receipts = []
    for k in range(3601):
        log["t"].append(data.time)
        log["speed"].append(gate.speed)
        for name, value in (("qpos", data.qpos), ("qvel", data.qvel), ("ctrl", data.ctrl)):
            log[name].append(value.copy())
        reply = advance(station, gate)
        feed_trial.capture(model, data, k, log, hit)
        if k % 10 == 0:
            samples.append(gate.distances)
            receipts.append(reply)
        if data.warning.number.any() or (gate.zero is not None and k - gate.zero >= 380):
            break
    arrays = {key: np.asarray(v) for key, v in log.items()} | {
        "contact_" + key: np.asarray(v) for key, v in hit.items()
    }
    path = folder / "trace.npz"
    np.savez_compressed(
        path, **arrays, final_t=data.time, final_qpos=data.qpos, final_qvel=data.qvel, final_ctrl=data.ctrl
    )
    public = folder / "public.npz"
    np.savez_compressed(
        public, geometry_step=np.arange(len(samples)) * 10, distances=samples, speed=arrays["speed"][::10]
    )
    write(folder / "receipts.json", receipts)
    write(
        folder / "report.json",
        dict(
            status=gate.status,
            zero=gate.zero,
            brake=gate.brake,
            steps=gate.step,
            geoms=[model.body(model.geom_bodyid[i]).name for i in range(model.ngeom)],
            belt=model.geom("feed_belt").id,
            receiver=model.geom("receive_C").id,
            limit=model.opt.iterations,
            hashes={
                p.name: feed_trial.digest(p) for p in (path, public, folder / "receipts.json", folder / "scene.xml")
            },
        ),
    )
    print(folder.name, gate.status, gate.step, flush=True)


def main(batch):
    if batch not in range(4):
        raise ValueError("batch")
    plan = dict(
        mujoco=m.__version__,
        stock=nero.MANIFEST,
        cases=CASES,
        mounts=nero_transfer.MOUNTS,
        sources={
            p.name: feed_trial.digest(p)
            for p in map(
                Path,
                (
                    __file__,
                    feed_transfer.__file__,
                    feed_trial.__file__,
                    feed_cell.__file__,
                    nero.__file__,
                    nero_transfer.__file__,
                ),
            )
        },
    )
    if batch == 0:
        ROOT.mkdir(parents=True)
        write(ROOT / "plan.json", plan)
        for i, args in enumerate(CASES):
            folder = ROOT / f"{i:02}"
            folder.mkdir()
            (folder / "scene.xml").write_text(scene(*args))
    if json.loads((ROOT / "plan.json").read_text()) != json.loads(json.dumps(plan)):
        raise ValueError("plan changed")
    for i in range((batch + 1) * 3):
        folder = ROOT / f"{i:02}"
        if (folder / "scene.xml").read_text() != scene(*CASES[i]):
            raise ValueError("scene changed")
        if i < batch * 3:
            if not (folder / "report.json").exists():
                raise ValueError("earlier batch")
            continue
        if (
            sum(p.stat().st_size for p in ROOT.rglob("*") if p.is_file()) > 68 * 2**20
            or shutil.disk_usage(ROOT).free < 80 * 2**20
        ):
            raise ValueError("capacity")
        write(folder / "started.json", dict(plan=feed_trial.digest(ROOT / "plan.json")))
        try:
            run(folder)
        except Exception as exc:
            write(folder / "failed.json", dict(reason=repr(exc)))
            raise


if __name__ == "__main__":
    main(int(sys.argv[1]))
