"""Offline replay of pinned NERO pressure trials and a02 arrivals."""

import argparse
import json

import numpy as np

from nero_replay import CONTACT, MANIFEST, ROOT, STOCK, clock, read, rebuild, require, same

PRESS = ROOT / "sim/out/nero_press"
FEED = ROOT / "sim/out/feed_arrival/a02"
BOX = {
    "b7_mu03": "b7b78637808444f843fb8097f09e61f390c820400506152afe448b439e2d46c6",
    "b7_mu052": "34f7c701715c43db04d138bbfc0cff82bb84bcc3b47397259913ec3249113dd6",
    "b7_mu06": "652a8313eba80d80048f32ca79ac0f9cc7ffaad9e0b9b9546eace20ba6e763da",
    "b7_nopress": "60ca293d05a3bd6330ff5d8cd5b5ccf213eb465f7859bc8b8a46fdd3faabadba",
    "b7_withdraw": "b5f7045113fe4a5d7983b4f064060da1a85bcda75f4465e859a8341cf2e0dde9",
    "large_mu052": "9875289493ce9db8ef3726fe7b41d6fe7b851059eec38b98b6ab77ad0989271f",
}
ARRIVAL = {
    "cube": "85fd775a1ee1726505963d3152147685be99f1df9e88446ca7a7958ed51d03df",
    "edge": "4ded4bbdacab6075c767f31735d25a1e2da9b4f06dbe3fdfc85e660aa2132c36",
    "large": "ead84ce87db55d9a9513aea69f52ead0da823dc777cc463629f55501e510803b",
    "legacy": "bbbf52e09624dd04572f1c053152bd1082b516b12d9753c59fef67107eab4a64",
    "offset": "fb25843c7665ef1cf03f3ce51d93a45be10862c337d336c33287e48a235bd4de",
    "pair": "dad592c80fed48606bf11411ce159eebb26c5a93d7c5e110aecc26aeac48b1e9",
    "roll": "08392e5fbe77f16f4338a9a03e1fb0e6904856fcf36f7e8e6868da7cb498f68e",
    "side": "ceb66988b4efec934281446a52a82364aa15554108f6964bd58639df21994c46",
}
RECEIPTS = {
    "cube": "cea835e7897d70e419fae6c6f1dbe4750bbe8c406a337243ed843541be6912c7",
    "edge": "505c12f48740939673d2f4e6f361d85e7e901a8ff1e3481408c757bb828b8c3f",
    "large": "350867185c08688c699e7828e1fa81216d86e321e0e97b9c0276bad2225864f2",
    "legacy": "c85b8552e9f30265390bac81c01ca852e7ec6123c534302e8762e30bb2df4bdc",
    "offset": "20062d6cca19380544e53d16cf8a089209c1639a6f8e95a750218b35fec6e0dc",
    "pair": "4e6a910f1f4f3d6b24542ba21b5a7e9b10d62e82ac95fad5c871e01b5aa3c574",
    "roll": "c8b8312005e495de813c755265948685f4e8151b516a2c65def5dfc4f3f00a19",
    "side": "c85b8552e9f30265390bac81c01ca852e7ec6123c534302e8762e30bb2df4bdc",
}
PLAN = "32289339462acb2070eae4227c99016918e6e8381837a7f8bca6a171ada60e6a"


def arrival_model(mj, scene, report):
    spec = mj.MjSpec.from_string(scene)
    for side, sign in (("left", 1), ("right", -1)):
        arm = mj.MjSpec.from_file(str(STOCK / "nero_arm.xml"))
        spec.option.integrator = arm.option.integrator
        spec.option.cone = arm.option.cone
        spec.option.impratio = arm.option.impratio
        frame = spec.worldbody.add_frame(
            pos=[0, sign * 0.45, 0.15], quat=[np.cos(np.pi / 4), 0, 0, sign * np.sin(np.pi / 4)]
        )
        spec.attach(arm, prefix=side + "_", frame=frame)
    m = spec.compile()
    require(m.opt.timestep == 0.002 and not m.nflex and m.flg_surfacevel, "feed options")
    require(report["bodies"] == [m.body(i).name for i in range(m.nbody)], "body order")
    require(report["geoms"] == {str(i): m.body(m.geom_bodyid[i]).name for i in range(m.ngeom)}, "geom map")
    for name in ("priority", "friction", "solref", "solimp"):
        require(report[name] == getattr(m, "geom_" + name).tolist(), name)
    return m


def ramp(ticks):
    u = min(1.0, max(0.0, ticks * 0.002 / 0.5))
    return u**3 * (10 + u * (-15 + 6 * u))


def drive(z, report, receipts, plan):
    n = report["steps"]
    brake = report["brake_sample"]
    stop = report["stop_sample"]
    require(stop == brake + 250 and n == stop + 376 and brake % 5 == 0, "brake timing")
    samples = np.arange(0, n, 5)
    same("sample_step", z["sample_step"], samples, "gate")
    speeds = np.array([plan["cruise"] * ramp(i) * (1 - ramp(i - brake)) for i in range(n + 1)])
    same("speed", z["speed"], speeds[:-1], "drive")
    require(z["distances"].shape == (len(samples), 2, 231), "curtain")
    require(len(z["status"]) == len(samples) and z["status"][-1] == report["status"], "status")
    for i, (k, row) in enumerate(zip(samples, receipts, strict=True)):
        require(row["target"] == plan["target"] and row["status"] == z["status"][i], f"{k}: receipt")
        same("next speed", row["speed"], speeds[k + 1], k)


def curtain(mj, m, d):
    distances = np.full((2, 231), -1.0)
    for side, sign in enumerate((-1, 1)):
        ray = np.array([0.0, -sign, 0.0])
        start = np.array([0.0, sign * 0.359, 0.005])
        for j in range(231):
            start[0] = (j - 110) * 0.005
            distance = mj.mj_ray(m, d, start, ray, None, True, -1, None)
            if 0 <= distance <= 0.718:
                distances[side, j] = distance
    return distances


def support(z, report):
    """World force on the box, grouped by support body and step."""
    pairs = z["contact_geom"]
    box = next(int(i) for i, b in report["geoms"].items() if b == "feed_000")
    mask = (pairs == box).any(axis=1)
    first = pairs[mask, 0] == box
    other = np.where(first, pairs[mask, 1], pairs[mask, 0])
    step = z["contact_step"][mask]
    force = np.einsum("nij,ni->nj", z["contact_frame"][mask].reshape(-1, 3, 3), z["contact_force"][mask, :3])
    force[first] *= -1
    forces = np.zeros((len(z["t"]), 3, 3))
    for g in np.unique(other):
        body = report["geoms"][str(g)]
        group = ("world", "left", "right").index(body.split("_")[0])
        selected = other == g
        np.add.at(forces[:, group], step[selected], force[selected])
    return forces


def summarize(z, report):
    forces = support(z, report)
    result = {}
    for name, start, end, _ in report["phases"]:
        if name in ("hold", "steady", "withdraw", "after", "rest"):
            f = forces[round(start * 500) : round(end * 500)]
            result[name] = {
                "belt_steps": int((f[:, 0, 2] > 0).sum()),
                "vertical_N": f[:, :, 2].mean(axis=0).tolist(),
                "inward_N": [float(-f[:, 1, 1].mean()), float(f[:, 2, 1].mean())],
            }
    return result


def integrate(mj, m, report, z):
    moving = "steps" in report
    n = report["steps"] if moving else round(report["phases"][-1][2] * 500)
    clock(z["t"], n)
    belt = m.geom("feed_belt").id
    fields = list(CONTACT)
    outputs = ["ctrl", "actuator_force"]
    if moving:
        require(belt == report["belt"] and not z["warnings"].any() and not any(report["warnings"]), "belt/warnings")
        fields += ["flex", "elem", "vert", "solref", "solimp", "index"]
        extra = {"speed", "warnings", "sample_step", "distances", "status"}
    else:
        require(z["belt"].shape == (n, 6) and not z["belt"].any(), "stationary belt")
        outputs.append("qfrc_constraint")
        extra = {"goal", "tip", "press", "carry", "belt", "final_qpos", "final_qvel", "final_t"}
        for key in ("tip", "press", "carry", "goal"):
            require(z[key].shape == (n, 16 if key == "goal" else 2) and np.isfinite(z[key]).all(), key)
    rows = ["qpos", "qvel", "xpos", "xquat", "niter", *outputs]
    contacts = {"contact_" + key for key in [*fields, "step"]}
    require(z.keys() == set(rows) | contacts | extra | {"t"}, "schema")
    require(all(len(z[key]) == n for key in rows), "row count")
    steps = z["contact_step"]
    require(all(len(z[key]) == len(steps) for key in contacts), "contacts")
    require(((steps >= 0) & (steps < n)).all() and (np.diff(steps) >= 0).all(), "step order")
    ids = [m.body(name).id for name in report["bodies"]]
    d = mj.MjData(m)
    offset = 0
    for k, count in enumerate(np.bincount(steps, minlength=n)):
        same("t", z["t"][k], d.time, k)
        for key in ("qpos", "qvel"):
            same(key, z[key][k], getattr(d, key), k)
        d.ctrl[:] = z["ctrl"][k]
        if moving:
            m.geom_surfacevel[belt, 0] = z["speed"][k]
        mj.mj_step(m, d)
        require(not d.warning.number.any(), f"{k}: warning")
        if moving:
            same("warnings", z["warnings"][k], d.warning.number, k)
            if k % 5 == 0:
                same("curtain", z["distances"][k // 5], curtain(mj, m, d), k)
        for key in outputs:
            same(key, z[key][k], getattr(d, key), k)
        for key in ("xpos", "xquat"):
            same(key, z[key][k], getattr(d, key)[ids], k)
        same("niter", z["niter"][k], d.solver_niter.max(), k)
        require(count == d.ncon, f"{k}: contacts")
        if count:
            forces = np.empty((count, 6))
            for i in range(count):
                mj.mj_contactForce(m, d, i, forces[i])
            for key in fields:
                expected = forces if key == "force" else np.arange(count) if key == "index" else getattr(d.contact, key)
                field = "contact_" + key
                same(field, z[field][offset : offset + count], expected, k)
            offset += count
    result = {"rows": n, "contacts": int(offset), "terminal": "unrecorded"}
    if not moving:
        for key in ("qpos", "qvel", "t"):
            same(key, z["final_" + key], d.time if key == "t" else getattr(d, key), n)
        result.update(terminal="verified", support=summarize(z, report))
    return result


def verify(case):
    import mujoco as mj

    for line in read(ROOT / "research/nero.sha256", MANIFEST).decode().splitlines():
        pin, file = line.split()
        read(STOCK / file, pin)
    if case in BOX:
        folder = PRESS / case
        report = json.loads(read(folder / "report.json", BOX[case]))
        require(
            report["run"] == case and not report["warnings"] and report["stock_manifest_sha256"] == MANIFEST, "report"
        )
        pins = report["sha256"]
        scene = read(folder / "scene.xml", pins["scene.xml"]).decode()
        model = rebuild(mj, report, scene, read(folder / "model.npz", pins["model.npz"]))
        z = read(folder / "trace.npz", pins["trace.npz"])
    else:
        folder = FEED / case
        plan = json.loads(read(FEED / "plan.json", PLAN))
        report = json.loads(read(folder / "report.json", ARRIVAL[case]))
        require(plan["stock"] == MANIFEST and mj.__version__ == plan["mujoco"] == mj.mj_versionString(), "version")
        require(plan["scenes"][case] == report["xml"], "scene")
        model = arrival_model(mj, read(folder / "scene.xml", report["xml"]).decode(), report)
        z = read(folder / "trace.npz", report["trace"])
        drive(z, report, json.loads(read(folder / "receipts.json", RECEIPTS[case])), plan["drives"][case])
    return {"case": case, **integrate(mj, model, report, z)}


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("case", choices=[*BOX, *ARRIVAL])
    case = parser.parse_args().case
    try:
        print(json.dumps(verify(case)))
    except (ValueError, KeyError, OSError, RuntimeError, ImportError) as exc:
        print(json.dumps({"case": case, "unverified": str(exc)}))
        raise SystemExit(1) from exc
