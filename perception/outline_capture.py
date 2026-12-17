"""Three fixed public batches. No dispatch, replay, operator or private question bank."""

import hashlib
import json
import time
from pathlib import Path

import mujoco as m
import numpy as np

from perception import outline_read, paper_capture, paper_offset, private_fixture
from sim import (
    feed_transfer,
    feed_transfer_trial,
    feed_trial,
    nero_index,
    nero_integrated,
    nero_integrated_trial,
    nero_trial,
)

ROOT = Path("perception/out/paper_pair/p03")
EXTRA = ((285, -45, 3, -15), (80, 30, 0, 0), (0, 0, 0, 0), (0, 0, 0, 0))
SCREENS = {10: -0.010, 11: 0.019}


def fixture(i):
    if i < 8:
        return paper_capture.fixture(i)
    y, yaw, turn, shift = EXTRA[i - 8]
    layout = dict(x=-550, y=y, yaw=yaw, turn=turn, shift=shift, up="+z", first=int(i == 11))
    texts = (
        [paper_capture.A, paper_capture.B],
        [paper_capture.A],
        [paper_capture.A, paper_capture.B],
        [paper_capture.B],
    )[i - 8]
    return private_fixture.prepare(layout, f"{i + 1:032x}", bytes([i + 1]) * 32, texts)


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
            ("flag", -0.20, 0.120, [0.006, 0.240, 0.001]),
            ("mast", -0.44, -0.3655, [0.012, 0.012, 0.4845]),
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
    return model


def clearance(aabb, positions, matrices, screen):
    r = matrices.reshape(-1, 3, 3)
    c = positions + np.einsum("nij,nj->ni", r, aabb[:, :3])
    h = np.einsum("nij,nj->ni", abs(r), aabb[:, 3:])
    # Vertical separations to the lowest point of any head and any support.
    top = np.max(c[:, 2] + h[:, 2])
    gaps = [1.4 - top, 1.52 - top]
    if screen:
        for j in (-2, -1):
            delta = abs(c[:-2] - c[j]) - h[:-2] - h[j]
            gaps.append(float(np.min(np.linalg.norm(np.maximum(delta, 0), axis=1))))
    if not np.isfinite(gaps).all() or min(gaps) <= 0:
        raise ValueError("unproven clearance")
    return gaps


def reserve(size):
    used = sum(p.stat().st_size for p in ROOT.rglob("*") if p.is_file())
    if used + size > 144 * 2**20:
        raise ValueError("p03 capacity")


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
    return info | {k: shot[k] for k in ("rgb", "depth")}, info | dict(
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
        for height in (800, 1000):
            shot, info = frame(folder, station, request["lens"], height)
            start = time.perf_counter()
            prediction = outline_read.scan(request, shot)
            elapsed = time.perf_counter() - start
            result["scans"].append(dict(height=height, info=info, result=prediction, infer_ms=1000 * elapsed))
            del shot
    return result


def run(i, folder):
    manifest, raw = fixture(i)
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
