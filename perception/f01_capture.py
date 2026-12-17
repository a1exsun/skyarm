"""Fixed f01 development replay. Only the original curtain controller drives the belt."""

import hashlib
import json
import time
from pathlib import Path

import mujoco as m
import numpy as np

from perception import feed_read, nero_print
from sim import feed_transfer, feed_transfer_trial, feed_trial, nero, nero_transfer

ROOT = Path("sim/out/feed_transfer/f01")
OUT = Path("perception/out/f01_read")
PIN = "6862f37960a874c0cabe29b9e9b824830f53c6daf6abf7c43ecb0d9a86e488c8"
PRINTS = (
    ((0, "-y", 0),),
    ((1, "+z", 0),),
    ((0, "+z", -0.036), (1, "+z", 0.036)),
    ((1, "+x", 0),),
    ((0, "-z", 0),),
    ((3, "-z", 0),),
    ((0, "-y", 0),),
    ((1, "-z", 0),),
    ((), (1, "+x", 0)),
    (),
    ((0, "+z", 0),),
    ((0, "+z", 0), (1, "+y", 0)),
)


def verify():
    plan = (ROOT / "plan.json").read_bytes()
    h = hashlib.sha256(plan)
    for i in range(12):
        h.update((ROOT / f"{i:02}" / "report.json").read_bytes())
    if h.hexdigest() != PIN or json.loads(plan)["mujoco"] != m.__version__:
        raise ValueError("changed evidence")
    for name, digest in json.loads(plan)["sources"].items():
        nero.pinned((Path("sim") / name).absolute(), digest)


class Cell:
    belt = nero.Station.belt
    step = nero.Station.step
    trigger = nero.Station.trigger

    def __init__(self, xml, i):
        spec = nero.build(xml, nero_transfer.MOUNTS)
        for name, (x, y) in feed_read.CAMERAS.items():
            spec.worldbody.add_camera(name=name, pos=[x, y, 1.4], fovy=11.5)
        names = []
        for j, item in enumerate(PRINTS[i]):
            if not item:
                continue
            body = f"feed_{j if i in (8, 11) else 0:03}"
            half = np.array(spec.geom(body).size)
            small = max(half) < 0.035
            if i == 2 and j:
                continue
            prints = PRINTS[i] if i == 2 else (item,)
            nero_print.mount(spec, spec.body(body), np.maximum(half, 0.035) if small else half, prints)
            for k, (_, face, _) in enumerate(prints):
                name = f"{body}_paper_{k}"
                names.append(name)
                if small:
                    mesh = spec.mesh(name)
                    xyz = np.array(mesh.uservert).reshape(4, 3)
                    axis = "xyz".index(face[1])
                    xyz *= 55 / 70
                    xyz[:, axis] = 0.0301 if face[0] == "+" else -0.0301
                    mesh.uservert = xyz.ravel()
        self.model = spec.compile()
        self.data = m.MjData(self.model)
        self.shots = 0
        self.paper = [self.model.geom(name).id for name in names]


def observe(cell, receipt, step, folder):
    start = time.perf_counter()
    frame = cell.trigger("feed_top", 1280, 800)
    a = time.perf_counter()
    result = feed_read.locate(frame, receipt, step)
    b = time.perf_counter()
    frames = [frame]
    c = b
    if result["lens"]:
        scan = cell.trigger(result["lens"], 1280, 800)
        c = time.perf_counter()
        result = feed_read.associate(result, scan)
        frames.append(scan)
    end = time.perf_counter()
    hashes = []
    for j, shot in enumerate(frames):
        path = folder / f"{j}.npz"
        np.savez_compressed(path, rgb=shot["rgb"], depth=shot["depth"], focal=shot["focal"])
        hashes.append(feed_trial.digest(path))
    return dict(
        result=result,
        receipt=receipt,
        step=step,
        t=frame["t"],
        frames=hashes,
        capture_ms=1000 * (a - start + c - b),
        infer_ms=1000 * (b - a + end - c),
    )


def run(i):
    src = ROOT / f"{i:02}"
    folder = OUT / f"{i:02}"
    folder.mkdir()
    report = json.loads((src / "report.json").read_text())
    for name, digest in report["hashes"].items():
        nero.pinned((src / name).absolute(), digest)
    cell = Cell((src / "scene.xml").read_text(), i)
    model, d = cell.model, cell.data
    gate = feed_transfer.Gate()
    hit = {k: [] for k in "step index geom flex elem vert dist pos frame force friction solref solimp".split()}
    log = {k: [] for k in "xpos xquat actuator_force niter warnings".split()}
    receipts = json.loads((src / "receipts.json").read_text())
    with np.load(src / "trace.npz", allow_pickle=False) as archive:
        z = {k: archive[k] for k in archive.files}
    with np.load(src / "public.npz", allow_pickle=False) as public:
        distances = public["distances"]
        np.testing.assert_array_equal(public["geometry_step"], np.arange(len(receipts)) * 10)
        np.testing.assert_array_equal(public["speed"], z["speed"][::10])
    for k in range(report["steps"]):
        if (
            d.time != z["t"][k]
            or gate.speed != z["speed"][k]
            or any(
                not np.array_equal(v, z[key][k]) for key, v in (("qpos", d.qpos), ("qvel", d.qvel), ("ctrl", d.ctrl))
            )
        ):
            raise ValueError(f"trajectory at {k}")
        reply = feed_transfer_trial.advance(cell, gate)
        feed_trial.capture(model, d, k, log, hit)
        if k % 10 == 0 and (reply != receipts[k // 10] or not np.array_equal(gate.distances, distances[k // 10])):
            raise ValueError(f"curtain at {k}")
    if (
        gate.zero != k - 380
        or k % 10
        or gate.brake != report["brake"]
        or gate.status != report["status"]
        or d.warning.number.any()
    ):
        raise ValueError("clock or stop")
    for key, value in dict(t=d.time, qpos=d.qpos, qvel=d.qvel, ctrl=d.ctrl).items():
        np.testing.assert_array_equal(value, z["final_" + key])
    geom = np.asarray(hit["geom"])
    if np.isin(geom, cell.paper).any():
        raise ValueError("paper contact")
    hit["geom"] = geom - sum(geom > p for p in cell.paper)
    for key, value in log.items():
        np.testing.assert_array_equal(value, z[key])
    for key, value in hit.items():
        np.testing.assert_array_equal(value, z["contact_" + key])
    prediction = observe(cell, reply, k, folder)
    path = folder / "prediction.json"
    feed_transfer_trial.write(path, prediction)
    box = model.body("feed_000").id
    feed_transfer_trial.write(
        folder / "sealed.json",
        dict(
            prediction=feed_trial.digest(path),
            steps=gate.step,
            contacts=len(geom),
            center=d.xpos[box].tolist(),
            rotation=d.xmat[box].tolist(),
            half=model.geom("feed_000").size.tolist(),
        ),
    )
    print(i, gate.status, gate.step, flush=True)


if __name__ == "__main__":
    verify()
    OUT.mkdir(parents=True)
    for index in range(12):
        run(index)
