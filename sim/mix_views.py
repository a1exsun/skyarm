"""Contact audit and seven optical views from the sealed development traces. No dynamics."""

import hashlib
import io
import json
from pathlib import Path

import mujoco as mj
import numpy as np
from PIL import Image

from sim import mix_trial, panel_views

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "runner/out/mix-views-v2"
WIDTH, HEIGHT = 640, 400
PINS = {
    51: "8797d77cecad59fe1981c0f713bdcb41fae52f04837ba46135c18f4c64e8f5c6",
    52: "dab0f13cd28c39d8a4aadf47d793fcae1324ca8816c372ec4caf6350569a53b9",
    53: "2e949df02d50042499405d6e5264105ad6ace67ae1ac46fafab7ab0fc71a2910",
    54: "26bc8fc5ffc13171dfce7e95904a92b002bd10239bcebc5cca2fd8bcb1a7c8e3",
    55: "f4273b1d2eaab5b3dc534f5f0265be7cf514b68b9d02ce5082638cc9624275c5",
    56: "51379f1478dfc8ef11308fc811c650a6611ffb73d82e7de3f5e3ee071f333ae7",
    57: "5a6aad98df5280177daa2c35827e3f260e22d260cce3added4bf3fc8e8f95418",
    58: "15ec36f2fc01792fda663c8573e403602df14cb81f3c6e4d39e87a16fbf09e7f",
    59: "ebbcdae4ce10996c4e51b865b0b4fc9d9466551857ae5b74e8dbc929df616198",
    45: "d0be61734eabbec748adfd2bcd633f08e0f966f4c1f0671b606a1c4a2c1fb6df",
    41: "909a2a8bd9b6f27973de23568a774bf30fddcfb8688df620557d3da111ea741a",
    42: "e36e34894e3af985d901bb2ace703290106f7504a72db86afd850135f58a7992",
    43: "6aa9c90343f9b5d680a6cb361e2dda981c7744bf87da8168f95cef8a0f4a918f",
    44: "9f56da4a03c058bcfad5e86d1ef678676a8fb76a4fae750abc3f16d5d4ddb4d3",
}


def audit(model, record, q, hits):
    steps = record["steps"]
    if q.shape != (steps, model.nq) or not np.isfinite(q).all() or not np.isfinite(hits).all():
        raise ValueError("invalid trace")
    if not hits.size:
        if steps != 1:
            raise ValueError("missing contacts")
        hits = hits.reshape(0, 6)
    t, g1, g2 = hits[:, :3].astype(int).T
    if np.any(t < 0) or np.any(t >= steps) or np.any(np.diff(t) < 0):
        raise ValueError("contact step")
    parcels = [model.geom(row["name"]).id for row in record["items"]]
    receivers = {model.geom("receive_" + s).id: s for s in "ABCDQ"}
    paths = []
    items = {}
    for item in record["items"]:
        name = item["name"]
        body = model.body(name)
        start = model.jnt_qposadr[body.jntadr[0]]
        path = q[:, start : start + 3] * 1000
        paths.append(path)
        gid = model.geom(name).id
        mask = (g1 == gid) | (g2 == gid)
        partner = np.where(g1 == gid, g2, g1)
        touched = np.unique(t[mask & np.isin(partner, parcels)]).tolist()
        others = set(partner[mask])
        surfaces = sorted(receivers[k] for k in others if k in receivers)
        arms = sorted(
            {
                model.body(int(model.geom(int(k)).bodyid[0])).name
                for k in others
                if k not in receivers and k not in parcels and k != model.geom("feed_belt").id
            }
        )
        items[name] = dict(
            item,
            touched=touched,
            surfaces=surfaces,
            arms=arms,
            body=int(body.id),
            rise=float(path[:, 2].max() - path[0, 2]),
            travel=float(path[-1, 0] - path[0, 0]),
        )
    lead = paths[0]
    obj = model.geom("feed_000").id
    # Contact wrench sign is positive on the second geometry.
    on = (g1 == obj) | (g2 == obj)
    other = np.where(g1 == obj, g2, g1)
    loads = {}
    for lane in "ABCDQ":
        mask = on & (other == model.geom("receive_" + lane).id)
        z = np.zeros(steps)
        np.add.at(z, t[mask], np.where(g1[mask] == obj, -1, 1) * hits[mask, 5])
        active = np.flatnonzero(z > 1e-4)
        if not len(active):
            continue
        foreign = on & (other != model.geom("receive_" + lane).id) & (np.linalg.norm(hits[:, 3:], axis=1) > 1e-5)
        solo = z > 1e-4
        solo[t[foreign]] = False
        loads[lane] = dict(
            first=int(active[0]),
            lost=int(np.count_nonzero(z[active[0] :] <= 1e-4)),
            solo=int(steps - 1 - np.flatnonzero(~solo)[-1]),
            minN=float(z[-250:].min()),
        )
    start = record["phases"].get("convey", [steps - 1])[0]
    distance = float(lead[-1, 0] - lead[start, 0])
    lane = record["lane"]
    sent = list(loads) == [lane] and loads[lane]["solo"] >= 250 and abs(distance - 300) <= 5
    return dict(
        items=items,
        loads=loads,
        distance=distance,
        sent=sent,
        finalX=float(lead[-1, 0]),
        tailSpeed=float((lead[-1, 0] - lead[-51, 0]) / 0.1) if steps > 50 else None,
    )


def geometry(model):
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
    if binary != panel_views.checked(
        panel_views.OUT / "links.bin", "72bf97861c4f78108af804765555fc098a6b90e69322089ea5d81a95e1b455c6"
    ):
        raise ValueError("link mismatch")
    return meshes


def parts(model, items):
    result = []
    for i in range(model.ngeom):
        g = model.geom(i)
        if not (i < 14 or g.name in items or g.group[0] == 1):
            continue
        result.append(
            dict(
                name=g.name,
                body=int(g.bodyid[0]),
                mesh=int(g.dataid[0]),
                size=g.size.tolist(),
                pos=g.pos.tolist(),
                quat=g.quat.tolist(),
            )
        )
    return result


def tube_clearance(model, qs, hits):
    a, b = (model.geom(f"feed_{i:03d}").id for i in range(2))
    contact = hits[np.all(np.sort(hits[:, 1:3], axis=1) == sorted((a, b)), axis=1)]
    d = mj.MjData(model)
    gaps = []
    for q in qs:
        panel_views.pose(model, d, q)
        gaps.append(mj.mj_geomDistance(model, d, a, b, 1.0, None))
    return dict(
        min_mm=min(gaps) * 1000, at=int(np.argmin(gaps)), contact_steps=np.unique(contact[:, 0]).astype(int).tolist()
    )


def export(seed):
    source = mix_trial.OUT / str(seed) / "run"
    report = json.loads(panel_views.checked(source / "report.json", PINS[seed]))
    layout_seed = 44 if seed == 45 else seed
    model = mix_trial.build(layout_seed)
    data = mj.MjData(model)
    if report["items"] != mix_trial.layout(layout_seed):
        raise ValueError("assembly changed")

    def archive(name):
        return np.load(io.BytesIO(panel_views.checked(source / name, report["files"][name])), allow_pickle=False)

    with archive("trace.npz") as f:
        qs = f["qpos"]
        result = audit(model, report, qs, f["contacts"])
        if seed in (44, 45):
            result["clearance"] = tube_clearance(model, qs, f["contacts"])
    print(seed, {k: v for k, v in result.items() if k != "items"}, flush=True)
    names = [model.camera(i).name for i in range(model.ncam)]
    if names != ["feed_top", *(f"scan_{i}_{j}" for i in range(2) for j in range(3))]:
        raise ValueError("camera order")
    folder = OUT / str(seed)
    if folder.resolve() != folder:
        raise ValueError("redirect")
    folder.mkdir(parents=True)
    pins = {}

    def save(name, raw):
        with (folder / name).open("xb") as f:
            f.write(raw)
        pins[name] = hashlib.sha256(raw).hexdigest()

    meshes = geometry(model)
    shots = {}
    with mj.Renderer(model, 800, 1280) as ref:
        for check in report["checks"]:
            t = check["step"]
            panel_views.pose(model, data, qs[t])
            shots[t] = []
            for key, lens in (("wide", "feed_top"), ("narrow", check["lens"])):
                if not lens:
                    continue
                i = names.index(lens)
                with archive(f"{key}{t}.npz") as frame:
                    ref.update_scene(data, camera=i)
                    np.testing.assert_array_equal(frame["rgb"], ref.render())
                    buf = io.BytesIO()
                    Image.fromarray(frame["rgb"]).save(buf, "PNG")
                    save(f"shot{t}-{i}.png", buf.getvalue())
                    shots[t].append(i)
    side = mj.MjvCamera()
    mj.mjv_defaultCamera(side)
    side.lookat[:] = [-0.35, 0, 0.25]
    side.distance, side.azimuth, side.elevation = 3.25, 64, -32
    end = len(qs) - 1
    seq = []
    exact = set(shots) | {end} | {a for a, b in report["phases"].values() if a <= end}
    if seed == 44:
        exact.add(result["clearance"]["at"])
    last = 0
    with mj.Renderer(model, HEIGHT, WIDTH) as view:
        tile = Image.new("RGB", (4 * WIDTH, 2 * HEIGHT))
        for t in sorted(set(range(0, end, 20)) | exact):
            panel_views.pose(model, data, qs[t])
            if t % 40 == 0 or t in exact:
                for i, camera in enumerate([*names, side]):
                    view.update_scene(data, camera=camera)
                    tile.paste(Image.fromarray(view.render()), ((i % 4) * WIDTH, (i // 4) * HEIGHT))
                buf = io.BytesIO()
                tile.save(buf, "JPEG", quality=91, subsampling=0)
                save(f"cam{t}.jpg", buf.getvalue())
                last = t
            seq.append([t, last, np.column_stack((data.xpos, data.xquat)).round(8).tolist()])
    scene = dict(
        report=PINS[seed],
        seed=seed,
        cameras=names,
        parts=parts(model, result["items"]),
        meshes=meshes,
        frames=seq,
        shots=shots,
        phases=report["phases"],
        checks=report["checks"],
        outcome=report["outcome"],
        lane=report["lane"],
        **result,
    )
    save("scene.json", json.dumps(scene, allow_nan=False, separators=(",", ":")).encode())
    save("index.json", json.dumps(pins, sort_keys=True).encode())
    print(seed, len(pins), pins["index.json"], flush=True)


if __name__ == "__main__":
    OUT.mkdir(exist_ok=False)
    for i, pin in enumerate(mix_trial.nero_print.HASHES):
        paper = ROOT / "perception/prints" / f"{i}.png"
        with (OUT / f"paper{i}.png").open("xb") as stream:
            stream.write(panel_views.checked(paper, pin))
    for case in PINS:
        export(case)
