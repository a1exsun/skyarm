"""Independent verification of the five frozen NERO bench recordings."""

import argparse
import hashlib
import json
import math
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
STOCK = ROOT / "research/work/grip8e1/a/mujoco/agilex_arm/agilex_nero"
MANIFEST = "127e4032d2743a9cae5b79f5de3b3f25ff024d5eaa429e086d38b2ae4670b979"
REPORTS = {
    "base": "4b51ea4805cdfae5afe7483f47e47baf63e164eafbd12314aae6eeae653d4dd8",
    "left": "a9588460e0d6eec9db380cb427cdf98ac736c545350b64ad05b85927abebc37f",
    "right": "ed00ad0e3dc7da9f136b88772b352024f0807019a28c53af67aa973972fcd9e8",
    "left_mu03": "e9dac63d8c58ec65a48d9c0e52b41c120ac101d49d62681a0b03159ae13dbead",
    "left_parcel": "ca022fbe448924df1734854935b76f4f71ffe2645394a9b37ccccd3c12106a07",
}
CONTACT = {"geom": 2, "dist": 0, "pos": 3, "frame": 9, "force": 6, "friction": 5}


def require(ok, message):
    if not ok:
        raise ValueError(message)


def authentic(raw, pin, name):
    require(hashlib.sha256(raw).hexdigest() == pin, f"hash mismatch: {name}")
    return raw


def read(path, pin):
    require(path.resolve() == path and path.is_file(), f"missing or redirected: {path}")
    if path.suffix == ".npz":
        with path.open("rb") as stream:
            require(hashlib.file_digest(stream, "sha256").hexdigest() == pin, f"hash mismatch: {path}")
            stream.seek(0)
            with np.load(stream, allow_pickle=False) as archive:
                return dict(archive)
    return authentic(path.read_bytes(), pin, path.name)


def inputs(case):
    folder = ROOT / "sim/out/nero" / case
    report = json.loads(read(folder / "report.json", REPORTS[case]))
    require(report["run"] == case and not report["warnings"], "run/warnings")
    require(report["stock_manifest_sha256"] == MANIFEST, "manifest")
    for row in read(ROOT / "research/nero.sha256", MANIFEST).decode().splitlines():
        pin, name = row.split()
        read(STOCK / name, pin)
    pins = report["sha256"]
    return (
        report,
        read(folder / "scene.xml", pins["scene.xml"]).decode(),
        read(folder / "model.npz", pins["model.npz"]),
        read(folder / "trace.npz", pins["trace.npz"]),
    )


def same(label, observed, expected, step):
    a, b = np.asarray(observed), np.asarray(expected)
    require(a.dtype == b.dtype and a.shape == b.shape and a.tobytes() == b.tobytes(), f"{step}: {label}")


def rebuild(mj, report, scene, fields):
    require(mj.__version__ == report["mujoco"] == mj.mj_versionString(), "engine version")
    path = str(STOCK / "nero_arm.xml")
    spec = mj.MjSpec.from_string(scene)
    for side in ("left", "right"):
        arm = mj.MjSpec.from_file(path)
        spec.option.integrator = arm.option.integrator
        spec.option.cone = arm.option.cone
        spec.option.impratio = arm.option.impratio
        pos, yaw = report["mounts"][side]
        frame = spec.worldbody.add_frame(pos=pos, quat=[math.cos(yaw / 2), 0, 0, math.sin(yaw / 2)])
        spec.attach(arm, prefix=side + "_", frame=frame)
    model = spec.compile()
    for prefix, m in (("dual_", model), ("stock_", mj.MjModel.from_xml_path(path))):
        for key in dir(m):
            if key.startswith(("body_", "jnt_", "dof_", "actuator_", "eq_", "geom_", "exclude_")) and not key.endswith(
                ("rgba", "user", "plugin")
            ):
                value = getattr(m, key)
                if isinstance(value, np.ndarray):
                    same(prefix + key, fields.pop(prefix + key), value, "model")
        for kind, n in (("body", m.nbody), ("joint", m.njnt), ("actuator", m.nu), ("equality", m.neq)):
            key = prefix + "name_" + kind
            same(key, fields.pop(key), np.array([getattr(m, kind)(i).name for i in range(n)]), "model")
    require(not fields, "unexpected model fields")
    owners = {str(i): model.body(model.geom_bodyid[i]).name for i in range(model.ngeom) if model.geom_contype[i]}
    require(owners == report["geoms"], "contact owner map")
    require(model.opt.timestep == 0.002 and not model.geom_surfacevel.any(), "clock or belt")
    return model


def clock(t, n):
    expected = np.full(n, 0.002)
    expected[0] = 0
    same("t", t, np.cumsum(expected), "clock")


def validate(z, report, m):
    n = 8500 if report["run"] == "base" else 12750
    require(report["phases"][-1][2] == n * 0.002, "duration")
    steps = z["contact_step"]
    shapes = {
        "t": (n,),
        "qpos": (n, m.nq),
        "qvel": (n, m.nv),
        "ctrl": (n, m.nu),
        "goal": (n, m.nu),
        "actuator_force": (n, m.nu),
        "niter": (n,),
        "xpos": (n, 7, 3),
        "xquat": (n, 7, 4),
        "contact_step": (len(steps),),
    }
    for key, width in CONTACT.items():
        shapes["contact_" + key] = (len(steps), width) if width and len(steps) else (len(steps),)
    if report["run"] == "left_parcel":
        shapes.update(belt=(n, 6), final_t=(), final_qpos=(m.nq,), final_qvel=(m.nv,))
        require(not z["belt"].any(), "moving belt")
    require(z.keys() == shapes.keys(), "trace fields")
    for key, shape in shapes.items():
        dtype = {"contact_step": np.int64, "contact_geom": np.int32, "niter": np.int32}.get(key, np.float64)
        require(z[key].shape == shape and z[key].dtype == dtype and np.isfinite(z[key]).all(), key)
    clock(z["t"], n)
    lo, hi = m.actuator_ctrlrange.T
    require(((z["ctrl"] >= lo) & (z["ctrl"] <= hi)).all(), "ctrl range")
    fingers = [7, 15]
    same("finger targets", z["ctrl"][:, fingers], np.clip(z["goal"][:, fingers], lo[fingers], hi[fingers]), "commands")
    require(((steps >= 0) & (steps < n)).all() and (np.diff(steps) >= 0).all(), "contact order")
    return np.bincount(steps, minlength=n)


def integrate(mj, m, report, z):
    counts = validate(z, report, m)
    ids = [m.body(name).id for name in report["bodies"]]
    d = mj.MjData(m)
    offset = 0
    for k, count in enumerate(counts):
        same("t", z["t"][k], d.time, k)
        for key in ("qpos", "qvel"):
            same(key, z[key][k], getattr(d, key), k)
        d.ctrl[:] = z["ctrl"][k]
        mj.mj_step(m, d)
        require(not d.warning.number.any(), f"{k}: engine warning")
        for key in ("ctrl", "actuator_force"):
            same(key, z[key][k], getattr(d, key), k)
        for key in ("xpos", "xquat"):
            same(key, z[key][k], getattr(d, key)[ids], k)
        same("niter", z["niter"][k], d.solver_niter.max(), k)
        require(count == d.ncon, f"{k}: contact count")
        if count:
            forces = np.empty((count, 6))
            for i in range(count):
                mj.mj_contactForce(m, d, i, forces[i])
            for key in CONTACT:
                expected = forces if key == "force" else getattr(d.contact, key)
                field = "contact_" + key
                same(field, z[field][offset : offset + count], expected, k)
            offset += count
    require(offset == len(z["contact_step"]), "unused contacts")
    if "final_t" in z:
        same("final_t", z["final_t"], d.time, len(counts))
        for key in ("qpos", "qvel"):
            same("final_" + key, z["final_" + key], getattr(d, key), len(counts))
    return {
        "verified_rows": len(counts),
        "contacts": int(offset),
        "terminal": "verified" if "final_t" in z else "unrecorded",
    }


def verify(case):
    import mujoco as mj

    report, scene, fields, z = inputs(case)
    model = rebuild(mj, report, scene, fields)
    return {"run": case, "report_sha256": REPORTS[case], **integrate(mj, model, report, z)}


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("case", choices=REPORTS)
    case = parser.parse_args().case
    try:
        print(json.dumps(verify(case)))
    except (OSError, ValueError, KeyError, ImportError, RuntimeError) as exc:
        print(json.dumps({"run": case, "unverified": str(exc)}))
        raise SystemExit(1) from exc
