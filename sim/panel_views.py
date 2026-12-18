"""Export only the sealed J02 public run. No controller, stepping or original-file writes."""

import hashlib
import io
import json
from pathlib import Path

import mujoco as mj
import numpy as np
from PIL import Image

from sim import nero_printed_trial

ROOT = Path(__file__).resolve().parents[1]
RUN = ROOT / "runner/out/j02-panel-interact-eb07836111c155c522f770f914fba48f"
TRIAL = RUN / "snapshot/sim/out/nero_operator/205ae2baad2ea7c23180db90ae85e951/trial"
OUT = ROOT / "runner/out/panel-views-v1"
REPORT = "96ea866471af4283139c28de60efa27677e93ffeca0abf4add08c3afea060d78"
CONTROLLER = "970b9544f0616065ac6b425e5112cf3cf0c11fa7c441c8d3c6b1a103bff37de7"
VENDOR = ROOT / "research/clones/619lyz__skydive-in-robotics/web/vendor/three.min.js"
LIB = "518569adc298d0e4ff9c868e844ecd6f173fa5aafe98d3db93a2005e69a37731"
SHOTS = (2050, 10560, 13560)
WIDTH, HEIGHT = 800, 500


def checked(path, pin):
    if path != path.resolve() or not path.is_file():
        raise ValueError(path)
    raw = path.read_bytes()
    if hashlib.sha256(raw).hexdigest() != pin:
        raise ValueError(path)
    return raw


def save(name, raw, pins):
    with (OUT / name).open("xb") as stream:
        stream.write(raw)
    pins[name] = hashlib.sha256(raw).hexdigest()


def geometry(model, pins):
    meshes = []
    binary = bytearray()
    for i in range(12):
        v, n = model.mesh_vertadr[i], model.mesh_vertnum[i]
        f, k = model.mesh_faceadr[i], model.mesh_facenum[i]
        vertices = model.mesh_vert[v : v + n]
        faces = model.mesh_face[f : f + k]
        for key, values in (("vert", vertices), ("face", faces)):
            offset = getattr(model, "mesh_" + key + "adr")[i + 12]
            np.testing.assert_array_equal(values, getattr(model, "mesh_" + key)[offset : offset + len(values)])
        meshes.append([len(binary), int(n), int(k)])
        binary.extend(vertices.astype("<f4").tobytes())
        binary.extend(faces.astype("<u4").tobytes())
    save("links.bin", binary, pins)
    parts = []
    for i in range(model.ngeom):
        g = model.geom(i)
        if i < 15 or g.group[0] == 1:
            parts.append(
                dict(
                    name=g.name,
                    body=int(g.bodyid[0]),
                    mesh=int(g.dataid[0]),
                    size=g.size.tolist(),
                    pos=g.pos.tolist(),
                    quat=g.quat.tolist(),
                )
            )
    return meshes, parts


def pose(model, data, q):
    data.qpos[:] = q  # policy: allow B2 private -- pose a private graphics copy, never advance the plant
    mj.mj_forward(model, data)


def export():
    checked(RUN / "controller.json", CONTROLLER)
    report = json.loads(checked(TRIAL / "report.json", REPORT))
    if report["mujoco"] != mj.__version__ or report["fixture"] != 0:
        raise ValueError("wrong assembly")
    _, model = nero_printed_trial.build(0)
    data = mj.MjData(model)
    names = [model.camera(i).name for i in range(model.ncam)]
    if names != ["feed_top", *(f"scan_{i}_{j}" for i in range(2) for j in range(3))]:
        raise ValueError(names)
    if OUT.resolve() != OUT:
        raise ValueError("redirect")
    OUT.mkdir(exist_ok=False)
    pins = {}
    save("three.js", checked(VENDOR, LIB), pins)
    meshes, parts = geometry(model, pins)

    def archive(name):
        return np.load(io.BytesIO(checked(TRIAL / name, report["sha256"][name])), allow_pickle=False)

    frames = []
    ticks = sorted(set(range(0, 24111, 20)) | set(SHOTS) | {24110})
    with mj.Renderer(model, 800, 1280) as ref:
        for start, end, name in report["blocks"]:
            with archive(name) as block:
                qs, xyz, quat = block["qpos"], block["xpos"], block["xquat"]
                for t in ticks:
                    if not start <= t < end:
                        continue
                    j = t - start
                    pose(model, data, qs[j])
                    np.testing.assert_allclose(xyz[j], data.xpos, atol=1e-11, rtol=0)
                    np.testing.assert_allclose(quat[j], data.xquat, atol=1e-11, rtol=0)
                    frames.append([t, qs[j], np.column_stack((xyz[j], quat[j])).round(8).tolist()])
                    if t in SHOTS:
                        for i in (0, 1):
                            shot = 2 * SHOTS.index(t) + i + 1
                            with archive(f"frame{shot}.npz") as frame:
                                ref.update_scene(data, camera=i)
                                np.testing.assert_array_equal(frame["rgb"], ref.render())
    if [row[0] for row in frames] != ticks:
        raise ValueError("incomplete")
    print("Matched six exposures and", len(ticks), "transforms", flush=True)
    side = mj.MjvCamera()
    mj.mjv_defaultCamera(side)
    side.lookat[:] = [0.04, 0, 0.36]
    side.distance, side.azimuth, side.elevation = 2.48, 36, -29
    with mj.Renderer(model, HEIGHT, WIDTH) as view:
        tile = Image.new("RGB", (4 * WIDTH, 2 * HEIGHT))
        for t, q, _body in frames:
            if t % 40 == 0 or t in SHOTS or t == 24110:
                pose(model, data, q)
                for i, camera in enumerate([*names, side]):
                    view.update_scene(data, camera=camera)
                    tile.paste(Image.fromarray(view.render()), ((i % 4) * WIDTH, (i // 4) * HEIGHT))
                buf = io.BytesIO()
                tile.save(buf, "JPEG", quality=92, subsampling=0)
                save(f"cam{t}.jpg", buf.getvalue(), pins)
    last = 0
    sequence = []
    for t, _, body in frames:
        if f"cam{t}.jpg" in pins:
            last = t
        sequence.append([t, last, body])
    scene = dict(report=REPORT, cameras=names, meshes=meshes, parts=parts, phases=report["phases"], frames=sequence)
    save("scene.json", json.dumps(scene, allow_nan=False, separators=(",", ":")).encode(), pins)
    save("index.json", json.dumps(pins, sort_keys=True).encode(), pins)
    print(len(pins), pins["index.json"])


if __name__ == "__main__":
    export()
