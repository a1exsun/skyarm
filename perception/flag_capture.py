"""Three fixed public batches. No dispatch, replay, operator or private question bank."""

import hashlib
import json
import time
from pathlib import Path

import mujoco as m
import numpy as np

from perception import outline_capture, outline_read, paper_capture, paper_offset, private_fixture
from sim import (
    feed_transfer,
    feed_transfer_trial,
    feed_trial,
    nero_index,
    nero_integrated,
    nero_integrated_trial,
    nero_trial,
)

ROOT = Path("perception/out/paper_pair/p04")
SCREENS = {i: (0.09150 if i < 8 else 0.09365) for i in range(4, 12)}


def envelope(x, extent):
    if x not in SCREENS.values():
        raise ValueError("unknown screen")
    wide = 1.6 * np.tan(np.radians(22.5)) * 0.1005
    narrow = np.tan(np.radians(5.75)) * 0.0995
    gaps = dict(
        wide=x - 0.003 - wide,
        narrow=1.6 * narrow - (0.100 - x + 0.00095),
        post=0.057 - narrow,
        head=0.057 - 0.040,
        rail=x - 0.003 - 0.080,
        clip=0.0995 - extent * 0.003,
        curtain=1.2995 - 0.225,
    )
    if not np.isfinite(list(gaps.values())).all() or min(gaps.values()) <= 0:
        raise ValueError("screen clearance")
    return gaps


def assembly(manifest, raw, x):
    _, base = private_fixture.build(private_fixture.digest(manifest), manifest, raw)
    spec = nero_index.spec()
    geom = manifest["geometry"]
    parcel = spec.body("feed_000")
    parcel.pos = geom["position"]
    parcel.quat = geom["quaternion"]
    for j, vertices in enumerate(geom["vertices"]):
        private_fixture.mount(spec, parcel, vertices, raw[j], j)
    for name, (cx, cy, fovy) in paper_offset.CAMERAS.items():
        spec.worldbody.add_camera(name=name, pos=[cx, cy, 1.4], fovy=fovy)
    if x is not None:
        if x not in SCREENS.values():
            raise ValueError("invalid flag")
        stand = spec.worldbody.add_body(name="screen")
        for name, y, z, size in (
            ("flag", -0.028, 1.300, [0.00095, 0.032, 0.0005]),
            ("mast", -0.060, 1.41025, [0.003, 0.003, 0.10975]),
        ):
            stand.add_geom(
                name=name, type=m.mjtGeom.mjGEOM_BOX, pos=[x, y, z], size=size, mass=0, rgba=[0.2, 0.2, 0.2, 1]
            )
    model = spec.compile()
    fields = nero_trial.compiled(model)
    for field, want in nero_trial.compiled(base).items():
        np.testing.assert_array_equal(fields[field][: len(want)], want, err_msg=field)
    for field in ("sensor_objid", "sensor_type", "qpos0", "mesh_vert", "tex_data"):
        np.testing.assert_array_equal(getattr(model, field), getattr(base, field))
    if model.ncam != 9 or model.ngeom != base.ngeom + 2 * int(x is not None):
        raise ValueError("assembly")
    if x is not None and [model.geom(n).id for n in ("flag", "mast")] != [base.ngeom, base.ngeom + 1]:
        raise ValueError("screen geometry order")
    if x is not None:
        envelope(x, model.stat.extent)
        if model.nbody != base.nbody + 1 or model.body("screen").id != base.nbody:
            raise ValueError("unexpected post")
    return model


def clearance(aabb, positions, matrices, screen):
    if not screen:
        return outline_capture.clearance(aabb, positions, matrices, False)
    gaps = outline_capture.clearance(aabb[:-2], positions[:-2], matrices[:-2], False)
    # The post terminates at its rail. Bound the two added parts separately.
    bottom = positions[-2:, 2] - aabb[-2:, 5]
    distances = bottom - (1.4 - gaps[0])
    if not np.isfinite(distances).all() or min(distances) <= 0:
        raise ValueError("post or flag clearance")
    return [*gaps, *distances]


def reserve(size):
    used = sum(p.stat().st_size for p in ROOT.rglob("*") if p.is_file())
    if used + size > 144 * 2**20:
        raise ValueError("p04 capacity")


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
    info["near_m"] = station.model.stat.extent * station.model.vis.map.znear
    return {k: info[k] for k in ("camera", "shot", "t", "focal")} | {k: shot[k] for k in ("rgb", "depth")}, info | dict(
        capture_ms=elapsed * 1000, sha256=feed_trial.digest(path)
    )


def observe(folder, station, reply, k):
    wide, info = frame(folder, station, "feed_top", 800)
    start = time.perf_counter()
    request = outline_read.aim(wide, reply, k)
    result = dict(
        receipt=reply, step=k, wide=info, request=request, locate_ms=1000 * (time.perf_counter() - start), scans=[]
    )
    if request["lens"]:
        station.model.vis.map.znear = 0.003
        for height in (800, 1000):
            shot, info = frame(folder, station, request["lens"], height)
            start = time.perf_counter()
            prediction = outline_read.scan(request, shot)
            elapsed = time.perf_counter() - start
            result["scans"].append(dict(height=height, info=info, result=prediction, infer_ms=1000 * elapsed))
            del shot
    return result


def run(i, folder):
    manifest, raw = paper_capture.fixture(i % 4)
    key = private_fixture.digest(manifest)
    model = assembly(manifest, raw, SCREENS.get(i))
    evidence = []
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
        evidence.append(clearance(model.geom_aabb, d.geom_xpos, d.geom_xmat, i in SCREENS))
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
    stopped = gate.zero is not None and k - gate.zero == 380 and k % 10 == 0 and reply["status"] == "stopped"
    for field, values in log.items():
        series = np.asarray(values)
        if i in SCREENS and field in ("xpos", "xquat"):
            series = series[:, :-1]
        states.update(series.tobytes())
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
    public = folder / "public"
    public.mkdir()
    result = (
        observe(public, station, reply, k)
        if stopped
        else dict(receipt=reply, step=k, scans=[], request=dict(lens=None, pose=None, reasons=["arrival_unconfirmed"]))
    )
    predicted = write(folder / "prediction.json", result)
    reserve(256 * 1024)
    with (folder / "clearance.npy").open("xb") as stream:
        np.save(stream, np.asarray(evidence), allow_pickle=False)
    body = d.body("feed_000")
    write(
        folder / "sealed.json",
        dict(
            predicted=predicted,
            key=key,
            clearance=feed_trial.digest(folder / "clearance.npy"),
            trace=trace,
            center=body.xpos.tolist(),
            rotation=body.xmat.tolist(),
            vertices=manifest["geometry"]["vertices"],
        ),
    )
    print(i, gate.status, k + 1, flush=True)


def batch(group):
    if type(group) is not int or group not in (0, 1, 2):
        raise ValueError("unknown group")
    if group == 0:
        ROOT.mkdir(parents=True)
    elif not (ROOT / f"{group * 4 - 1:02}/sealed.json").is_file():
        raise ValueError("first group incomplete")
    for i in range(group * 4, group * 4 + 4):
        folder = ROOT / f"{i:02}"
        folder.mkdir()
        try:
            run(i, folder)
        except Exception as error:
            write(folder / "failed.json", dict(error=repr(error)))
            raise
    if group == 2:
        print(write(ROOT / "seal.json", [feed_trial.digest(ROOT / f"{i:02}/sealed.json") for i in range(12)]))
