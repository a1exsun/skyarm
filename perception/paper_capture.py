"""Two fixed public batches. No dispatch, replay, operator or private question bank."""

import hashlib
import json
import time
from pathlib import Path

import numpy as np

from perception import feed_read, paper_read, private_fixture
from sim import feed_transfer, feed_transfer_trial, feed_trial, nero_integrated, nero_integrated_trial

ROOT = Path("perception/out/paper_pair/p01")
LAYOUTS = (dict(x=-550, y=0, yaw=0, up="+z", turn=0, shift=0), dict(x=-550, y=-285, yaw=45, up="-y", turn=1, shift=15))
A, B = "SA18572643", "SA28371564"


def fixture(i):
    layout = LAYOUTS[i // 4] | dict(first=int(i % 4 == 2))
    texts = ([], [A], [B], [A, B])[i % 4]
    return private_fixture.prepare(layout, f"{i + 1:032x}", bytes([i + 1]) * 32, texts)


def reserve(size):
    used = sum(p.stat().st_size for p in ROOT.rglob("*") if p.is_file())
    if used + size > 96 * 2**20:
        raise ValueError("p01 capacity")


def write(path, value):
    raw = json.dumps(value, allow_nan=False).encode()
    reserve(len(raw))
    with path.open("xb") as stream:
        stream.write(raw)
    return hashlib.sha256(raw).hexdigest()


def frame(folder, station, name, height):
    width = height * 8 // 5
    reserve(width * height * 7 + 65536)
    start = time.perf_counter()
    shot = station.trigger(name, width, height)
    elapsed = time.perf_counter() - start
    path = folder / f"{height}_{shot['shot']}.npz"
    with path.open("xb") as stream:
        np.savez_compressed(stream, rgb=shot["rgb"], depth=shot["depth"], focal=shot["focal"])
    info = {k: shot[k] for k in ("camera", "shot", "t", "focal")}
    return shot, info | dict(capture_ms=elapsed * 1000, sha256=feed_trial.digest(path))


def observe(folder, station, reply, k):
    wide, info = frame(folder, station, "feed_top", 800)
    start = time.perf_counter()
    request = feed_read.locate(wide, reply, k)
    result = dict(
        receipt=reply, step=k, wide=info, request=request, locate_ms=1000 * (time.perf_counter() - start), scans=[]
    )
    if request["lens"]:
        for height, reader in ((800, feed_read.associate), (1000, paper_read.high)):
            shot, info = frame(folder, station, request["lens"], height)
            start = time.perf_counter()
            prediction = reader(request, shot)
            elapsed = time.perf_counter() - start
            result["scans"].append(dict(height=height, info=info, result=prediction, infer_ms=1000 * elapsed))
            del shot
    return result


def run(i, folder):
    manifest, raw = fixture(i)
    key = private_fixture.digest(manifest)
    _, model = private_fixture.build(key, manifest, raw)
    model.vis.global_.offwidth = 1600
    model.vis.global_.offheight = 1000
    station = nero_integrated_trial.Cell(model)
    gate = feed_transfer.Gate()
    command = np.r_[nero_integrated.home(nero_integrated.press.Arm()), 0.0]
    d = station.data
    log = {k: [] for k in "xpos xquat actuator_force niter warnings".split()}
    hit = {k: [] for k in "step index geom flex elem vert dist pos frame force friction solref solimp".split()}
    states = hashlib.sha256()
    curtain = hashlib.sha256()
    for k in range(3601):
        station.data.ctrl[:] = command
        reply = feed_transfer_trial.advance(station, gate)
        feed_trial.capture(model, d, k, log, hit)
        for a in (d.qpos, d.qvel, d.ctrl, d.qacc_warmstart, d.sensordata):
            states.update(a.tobytes())
        if k % 10 == 0:
            curtain.update(gate.distances.tobytes())
            curtain.update(json.dumps(reply, sort_keys=True, allow_nan=False).encode())
        if d.warning.number.any():
            raise ValueError("solver warning")
        if gate.zero is not None and k - gate.zero == 380:
            break
    if gate.zero is None or k - gate.zero != 380 or k % 10:
        raise ValueError("stop timeout")
    for values in log.values():
        states.update(np.asarray(values).tobytes())
    contacts = hashlib.sha256()
    for values in hit.values():
        contacts.update(np.asarray(values).tobytes())
    trace = dict(
        states=states.hexdigest(),
        contacts=contacts.hexdigest(),
        count=len(hit["step"]),
        curtain=curtain.hexdigest(),
        steps=k + 1,
    )
    predicted = write(folder / "prediction.json", observe(folder, station, reply, k))
    body = d.body("feed_000")
    write(
        folder / "sealed.json",
        dict(
            predicted=predicted,
            key=key,
            trace=trace,
            center=body.xpos.tolist(),
            rotation=body.xmat.tolist(),
            vertices=manifest["geometry"]["vertices"],
        ),
    )
    print(i, gate.status, k + 1, flush=True)


def batch(group):
    if type(group) is not int or group not in (0, 1):
        raise ValueError("unknown group")
    if group == 0:
        ROOT.mkdir(parents=True)
    elif not (ROOT / "03/sealed.json").is_file():
        raise ValueError("first group incomplete")
    for i in range(group * 4, group * 4 + 4):
        folder = ROOT / f"{i:02}"
        folder.mkdir()
        try:
            run(i, folder)
        except Exception as error:
            write(folder / "failed.json", dict(error=repr(error)))
            raise
