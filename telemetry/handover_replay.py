"""Sealed h03 and t02 continuous replay, without camera rendering."""

import argparse
import hashlib
import json

import numpy as np

import transfer_replay as transfer
from nero_replay import MANIFEST, ROOT, STOCK, clock, read, rebuild, require, same

REPORT = {
    "h03": "c5567b4ad683273972002f264a18bfa1e116d359de93c2acfd5d3a1cd08ee283",
    "left": "5210200826f24f2a950c7a695591c509ca28cf2a35e2291b191655871151fa8e",
    "right": "5d523f5bebac45481434cc5b73fa58f91d7f35b3ba73895ef2644dd4caed4c56",
    "b7": "434ba99736fd204e2562b9c1b04f5b80072a5af861aa8421756b31bd07fc6315",
    "large": "851487f78e45b066d55b139cfe5d9e68df6748ba2d83d84e4c0d22212462af81",
}
COMMAND = {
    "h03": "c74e24b826a385921b706eb24b7d8693863a34823b4c84dd17432200721cccbe",
    "left": "b74bd7de6d209e742efdbe32814bf37b80e62def05842b6a5578e96d77d80b14",
    "right": "7e0dafcba032ad636c88e9571473143e991acb30fc213ce23f9d3d54fbd30742",
    "b7": "bbffcb8070fb618cd285685a9030765c3c73d2376048340b029d40a9525c8cd2",
    "large": "7f636c868a1ad56c113b3b88328366bc71c31e47c1663f9d33ae2ba54725bf85",
}
N = 16000


def inputs(case):
    folder = ROOT / "sim/out/nero_handover/h03" if case == "h03" else ROOT / "sim/out/nero_transfer/t02" / case
    r = json.loads(read(folder / "report.json", REPORT[case]))
    pins = r["sha256"]
    require(r["name"] == case and pins["nero.sha256"] == MANIFEST and not r["warnings"], "source")
    z = read(folder / "trace.npz", pins["trace.npz"])
    if case == "h03":
        clock(z["t"], N)
        require(z["integration"].shape == (N + 1, 248), "full integration state")
        digest = hashlib.sha256()
        for key in ("goal", "ctrl", "center", "nominal"):
            digest.update(z[key].tobytes())
        require(digest.hexdigest() == COMMAND[case], "commands")
    else:
        require(r["batch"] == "t02", "batch")
        clock(z["t"], r["phases"]["stop"][1])
        transfer.targets(z, COMMAND[case])
        transfer.belt_program(z["speed"], r["phases"]["convey"][0])
    return r, z, read(folder / "scene.xml", pins["scene.xml"]).decode(), read(folder / "model.npz", pins["model.npz"])


def contacts(z):
    pairs = z["contact_geom"]
    require(((pairs == 4).sum(axis=1) == 1).all(), "unexpected pair")
    first = pairs[:, 0] == 4
    other = np.where(first, pairs[:, 1], pairs[:, 0])
    force = z["contact_force"]
    world = np.einsum("nij,ni->nj", z["contact_frame"].reshape(-1, 3, 3), force[:, :3])
    world[first] *= -1
    ids = (0, 1, 26, 28, 50, 52)
    require(np.isin(other, ids).all(), "unexpected support")
    support = np.zeros((len(z["t"]), len(ids), 2))
    for i, g in enumerate(ids):
        mask = other == g
        np.add.at(support[:, i, 0], z["contact_step"][mask], force[mask, 0])
        np.add.at(support[:, i, 1], z["contact_step"][mask], world[mask, 2])
    return support


def stamp(k, time, position, rotation):
    require(k in (0, N - 1) and abs(time - (k + 1) * 0.002) < 1e-8, "exposure clock")
    normal = -rotation[:, 2]
    center = position + 0.0401 * normal
    return dict(
        step=k,
        geometry_s=k * 0.002,
        clock_s=time,
        box=position.tolist(),
        rotation=rotation.ravel().tolist(),
        paper=center.tolist(),
        normal=normal.tolist(),
    )


def integrate(mj, m, r, z):
    d = mj.MjData(m)
    flag = mj.mjtState.mjSTATE_INTEGRATION
    state = np.empty(mj.mj_stateSize(m, flag))
    ids = [m.body(body).id for body in r["bodies"]]
    steps = z["contact_step"]
    require(((steps >= 0) & (steps < N)).all() and (np.diff(steps) >= 0).all(), "contact order")
    require(all(len(v) == len(steps) for key, v in z.items() if key.startswith("contact_")), "contact length")
    offset = 0
    frames = []
    rotation = np.empty((N, 3, 3, 3))
    for k, count in enumerate(np.bincount(steps, minlength=N)):
        mj.mj_getState(m, d, state, flag)
        same("integration", z["integration"][k], state, k)
        same("t", z["t"][k], d.time, k)
        for key in ("qpos", "qvel", "qacc_warmstart"):
            same(key, z[key][k], getattr(d, key), k)
        d.ctrl[:] = z["ctrl"][k]
        mj.mj_step(m, d)
        same("actuator_force", z["actuator_force"][k], d.actuator_force, k)
        for key in ("xpos", "xquat"):
            same(key, z[key][k], getattr(d, key)[ids], k)
        same("niter", z["niter"][k], np.int64(d.solver_niter.max()), k)
        same("warnings", z["warnings"][k], d.warning.number.astype(int), k)
        require(not d.warning.number.any() and count == d.ncon, f"{k} warning or count")
        rotation[k] = d.xmat[[ids[0], ids[1], ids[4]]].reshape(3, 3, 3)
        if k in (0, N - 1):
            frames.append(stamp(k, d.time, d.xpos[ids[0]], rotation[k, 0]))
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
    mj.mj_getState(m, d, state, flag)
    same("integration", z["integration"][-1], state, N)
    for key in ("qpos", "qvel", "qacc_warmstart"):
        same(key, z["final_" + key], getattr(d, key), N)
    same("final_t", z["final_t"], d.time, N)
    return frames, rotation


def render_keys(z, rot):
    plan = json.loads(
        read(ROOT / "render/out/h03_plan.json", "44a0851d4437030e749c403598331580078bcad6d52bdfad723fb89a67c7059b")
    )
    require(plan["report"] == REPORT["h03"] and plan["final_t"] == z["final_t"], "render source")
    errors = []
    for row in plan["keys"]:
        k = row["step"]
        same("render clock", row["t"], z["t"][k], k)
        errors.append(float(abs(np.asarray(row["bottom_world"]) + rot[k, 0, :, 2]).max()))
    require(len(errors) == 17 and max(errors) < 1e-12, "render normals")
    return max(errors)


def handover(z, rot, s):
    # Original local -Z is upright when the box's local +Z points down.
    up = -rot[:, 0, 2, 2]
    crossings = np.flatnonzero(np.diff(up > 0)) + 1
    share = s[8250:8750, 2:]
    result = dict(
        crossings=crossings.tolist(),
        render_key_error=render_keys(z, rot),
        five_degree_changes=(np.flatnonzero(np.diff(up >= np.cos(np.deg2rad(5)))) + 1).tolist(),
        four_steps=int((share[:, :, 0] > 0).all(axis=1).sum()),
        share_N=share[:, :, 1].reshape(-1, 2, 2).sum(axis=2).mean(axis=0).tolist(),
        flip_error_deg=float(np.degrees(np.arccos(np.clip(up[12999], -1, 1)))),
        solo_N=float(s[10000:10500, 4:, 1].sum(axis=1).mean()),
        belt_last=int(np.flatnonzero(s[:6000, 0, 0] > 0)[-1]),
        belt_return=int(np.flatnonzero(s[6000:, 0, 0] > 0)[0] + 6000),
    )
    for j, side in enumerate(("left", "right")):
        active = (s[:, 2 + j * 2 : 4 + j * 2, 0] > 0).all(axis=1)
        a = int(np.flatnonzero(active)[0])
        b = a + int(np.flatnonzero(~active[a:])[0])
        relative = rot[a:b, j + 1].transpose(0, 2, 1) @ rot[a:b, 0]
        cosine = (np.trace(relative @ relative[0].T, axis1=1, axis2=2) - 1) / 2
        angle = np.degrees(np.arccos(np.clip(cosine, -1, 1)))
        result[side] = [a, b, float(angle.max()), a + int(np.flatnonzero(angle > 3)[0]) if (angle > 3).any() else None]
    return result


def verify(case):
    import mujoco as mj

    for row in read(ROOT / "research/nero.sha256", MANIFEST).decode().splitlines():
        pin, name = row.split()
        read(STOCK / name, pin)
    r, z, scene, fields = inputs(case)
    owners = {str(i): "world" if i < 4 else r["geoms"][i] for i in np.flatnonzero(fields["dual_geom_contype"])}
    m = rebuild(mj, dict(r, geoms=owners), scene, fields)
    require([m.body(b).name if b else m.geom(i).name for i, b in enumerate(m.geom_bodyid)] == r["geoms"], "owners")
    require(all(getattr(m.opt, key) == v for key, v in r["options"].items()), "options")
    result = dict(case=case, steps=len(z["t"]), contacts=len(z["contact_step"]), sensors=m.nsensor, cameras=m.ncam)
    phases = r["phases"]
    if case == "h03":
        frames, rot = integrate(mj, m, r, z)
        return result | dict(frames=frames, travel_mm=0) | handover(z, rot, contacts(z))
    wrist, _ = transfer.integrate(mj, m, r, z, {})
    a, b = phases["convey"]
    support = contacts(z)
    result.update(
        travel_mm=float(z["speed"].sum() * 0.002 * 1000), dx_mm=float((z["xpos"][b, 0, 0] - z["xpos"][a, 0, 0]) * 1000)
    )
    for key in ("settle", "stop"):
        window = support[slice(*phases[key])]
        result[key] = int(((window[:, 1, 1] > 0) & (window[:, 2:, 0] == 0).all(axis=1)).sum())
    start = phases["raise"][0]
    slip = np.linalg.norm(wrist[start : phases["lower"][1]] - wrist[start], axis=2) * 1000
    result["slip_mm"] = [
        float(slip[:, j].max()) for j, side in enumerate(("left", "right")) if case in ("large", "b7", side)
    ]
    return result


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("case", choices=REPORT)
    print(json.dumps(verify(parser.parse_args().case)))
