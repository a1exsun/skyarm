"""Read-only t01 replay. No controller imports or checkpoint resets."""

import argparse
import hashlib
import json

import numpy as np

from nero_replay import MANIFEST, ROOT, STOCK, clock, read, rebuild, require, same

RUN = ROOT / "sim/out/nero_transfer/t01"
IMAGES = ROOT / "render/out/transfer03"
INDEX = "8441a677d5e0350f63085672abaa458103382c81ca8d2d88b602d4f349455af5"
REPORT = {
    "left": "de1ef926a937229fdc74273f4ada6e781c9130c909fe5ec09210f3af25b06190",
    "right": "571f24e121872a92fa508fe3acb9f1691e9b78383e39e7bc7c484001f059284b",
    "b7": "7520a5b621e726376e083e412ce1ba9fab37ab3d2a67405d476d69402f9abbd7",
    "large": "f99d4f1f578474964f029e29a3c3bdaf730686d23449fd88f511705bb33ecaef",
}
# Independent of package-side hashes, generated from the frozen 95fda36 plan.
TARGET = {
    "left": "eaac51016d0183a641be2d8962ebf5d629c9684a3077dcc7707aa6291769cae4",
    "right": "ca4e546692621f27cf02b25cd5b09c9b70b8c7663ede0a2dfd4bc3e9be272c9e",
    "b7": "7ef0ad0c80995e008ed4861f9f8bb136f09d93e30e59840d9ca6dbde92fa79ea",
    "large": "f8df301e017d186bd59d534c339117f118d3b1d048581e783a8d3fe0d58923cc",
}
SHOTS = {
    4750: ("overview", "917f71ffdfc4118d88c5c0aba72a47553634a5c4b2784bf36e4b58b6b4b5f5a1"),
    6250: ("raise", "56d79d26e4d8535631466a21241bc436668a3ae932a1818b00782d68d4f69e14"),
    12450: ("cross", "113a3c4a8cfbf99d0a6a64e7813797411c710f192ba43ee3a766d11f40227825"),
    17125: ("place", "5d31e2826d8c3c5ca1e81fa5f407eb595a927fbfb1e668debc059ce674077242"),
}


def targets(z, pin):
    h = hashlib.sha256()
    for key in ("goal", "ctrl", "press", "carry"):
        h.update(z[key].tobytes())
    require(h.hexdigest() == pin, "planned inputs")


def belt_program(speed, start):
    t = np.arange(1, 1251) * 0.002
    u = np.clip(np.minimum(t, 2.5 - t) / 0.5, 0, 1)
    expected = np.zeros(start + 1500)
    expected[start : start + 1250] = 0.15 * (u**3 * (10 - 15 * u + 6 * u * u))
    same("speed", speed, expected, "belt")


def frame_stamp(frame, k, t, travel):
    require(frame["shot"] == SHOTS[k][0] and frame["step"] == k and frame["t"] == t, "frame time")
    require(frame["receive_travel_m"] == travel, "frame travel")


def frames(r, z):
    index = json.loads(read(IMAGES / "index.json", INDEX))
    require(
        index["report"] == REPORT["large"] and index["phases"] == r["phases"] and index["hashes"] == r["sha256"],
        "image source",
    )
    result = {}
    for k, frame in zip(SHOTS, index["images"], strict=True):
        name, pin = SHOTS[k]
        read(IMAGES / (name + ".png"), pin)
        frame_stamp(frame, k, z["t"][k], z["speed"][:k].sum() * 0.002)
        mask = z["contact_step"] == k
        require(
            frame["pairs"] == z["contact_geom"][mask].tolist() and frame["contacts"] == z["contact_pos"][mask].tolist(),
            "frame contacts",
        )
        result[k] = np.asarray(frame["bodies"])
    return result


def integrate(mj, m, r, z, images):
    ids = [m.body(b).id for b in r["bodies"]]
    belt = m.geom("receive_C").id
    m.flg_surfacevel = 1
    d = mj.MjData(m)
    steps = z["contact_step"]
    n = len(z["t"])
    require(((steps >= 0) & (steps < n)).all() and (np.diff(steps) >= 0).all(), "step order")
    require(all(len(v) == len(steps) for key, v in z.items() if key.startswith("contact_")), "contact lengths")
    offset = 0
    wrist = np.empty((n, 2, 3))
    errors = {}
    for k, count in enumerate(np.bincount(steps, minlength=n)):
        same("t", z["t"][k], d.time, k)
        for key in ("qpos", "qvel", "qacc_warmstart"):
            same(key, z[key][k], getattr(d, key), k)
        d.ctrl[:] = z["ctrl"][k]
        m.geom_surfacevel[belt, 0] = z["speed"][k]
        mj.mj_step(m, d)
        for key in ("ctrl", "actuator_force"):
            same(key, z[key][k], getattr(d, key), k)
        for key in ("xpos", "xquat"):
            same(key, z[key][k], getattr(d, key)[ids], k)
        same("niter", z["niter"][k], np.int64(d.solver_niter.max()), k)
        same("warnings", z["warnings"][k], d.warning.number.astype(int), k)
        require(not d.warning.number.any() and d.ncon == count, f"{k} contacts or warning")
        for j, id_ in enumerate((ids[1], ids[4])):
            wrist[k, j] = d.xmat[id_].reshape(3, 3).T @ (d.xpos[ids[0]] - d.xpos[id_])
        if k in images:
            poses = np.tile(np.eye(4), (m.nbody, 1, 1))
            poses[:, :3, :3] = d.xmat.reshape(-1, 3, 3)
            poses[:, :3, 3] = d.xpos
            errors[k] = float(abs(poses - images[k]).max())
            require(errors[k] < 1e-12, f"{k} image transform")
        if count:
            forces = np.empty((count, 6))
            for i in range(count):
                mj.mj_contactForce(m, d, i, forces[i])
            for key in ("dist", "dim", "geom", "pos", "frame", "force", "friction", "solref", "solimp"):
                expected = forces if key == "force" else getattr(d.contact, key)
                if key in ("dim", "geom"):
                    expected = expected.astype(int)
                same(key, z["contact_" + key][offset : offset + count], expected, k)
            offset += count
    for key in ("qpos", "qvel", "qacc_warmstart"):
        same(key, z["final_" + key], getattr(d, key), n)
    same("final_t", z["final_t"], d.time, n)
    return wrist, errors


def forces_at(z, k):
    mask = z["contact_step"] == k
    pairs = z["contact_geom"][mask]
    force = z["contact_force"][mask]
    basis = z["contact_frame"][mask].reshape(-1, 3, 3)
    world = np.einsum("nij,ni->nj", basis, force[:, :3])
    world[pairs[:, 0] == 4] *= -1
    require(pairs.tolist() == [[1, 4]] * 4 + [[4, 26], [4, 52]], "place contacts")
    return {
        int(i): [float(force[rows, 0].sum()), *world[rows].sum(axis=0).tolist()]
        for i in (1, 26, 52)
        if (rows := (pairs == i).any(axis=1)).any()
    }


def verify(case):
    import mujoco as mj

    folder = RUN / case
    r = json.loads(read(folder / "report.json", REPORT[case]))
    pins = r["sha256"]
    require(r["name"] == case and pins["nero.sha256"] == MANIFEST and not r["warnings"], "source")
    for row in read(ROOT / "research/nero.sha256", MANIFEST).decode().splitlines():
        pin, file = row.split()
        read(STOCK / file, pin)
    fields = read(folder / "model.npz", pins["model.npz"])
    # Adapt t01's all-geom names to the older verifier's collision owner map.
    owners = {str(i): "world" if i < 4 else r["geoms"][i] for i in np.flatnonzero(fields["dual_geom_contype"])}
    m = rebuild(mj, dict(r, geoms=owners), read(folder / "scene.xml", pins["scene.xml"]).decode(), fields)
    require([m.body(b).name if b else m.geom(i).name for i, b in enumerate(m.geom_bodyid)] == r["geoms"], "names")
    require(all(getattr(m.opt, key) == v for key, v in r["options"].items()), "solver")
    z = read(folder / "trace.npz", pins["trace.npz"])
    phases = r["phases"]
    start, end = phases["convey"]
    n = phases["stop"][1]
    clock(z["t"], n)
    targets(z, TARGET[case])
    belt_program(z["speed"], start)
    images = frames(r, z) if case == "large" else {}
    wrist, errors = integrate(mj, m, r, z, images)
    result = dict(
        case=case,
        steps=n,
        contacts=len(z["contact_step"]),
        travel_mm=float(z["speed"].sum() * 2),
        dx_mm=float(1000 * (z["xpos"][end, 0, 0] - z["xpos"][start, 0, 0])),
    )
    for label, (a, b) in (("hold", phases["hold"]), ("move", (phases["raise"][0], phases["lower"][1]))):
        slips = np.linalg.norm(wrist[a:b] - wrist[a], axis=2) * 1000
        result[label] = {
            side: [float(x.max()), int(a + x.argmax()), int(a + np.argmax(x > 1)) if (x > 1).any() else None]
            for side, x in zip(("left", "right"), slips.T, strict=True)
            if case not in ("left", "right") or side == case
        }
    if images:
        result.update(frame_errors=errors, place=forces_at(z, 17125))
    return result


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("case", choices=REPORT)
    print(json.dumps(verify(parser.parse_args().case)))
