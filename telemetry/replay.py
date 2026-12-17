"""Reload a package's model and replay it from checkpoints, bit for bit. Needs MuJoCo; the package is the only input.

Usage: python replay.py PACKAGE_DIR [--max-intervals N]
Checks: model.mjb matches the manifest hash and loads; model.xml (when present) compiles to the same static geometry;
from every checkpoint, stepping with the recorded ctrl_pre and surfacevel_pre reproduces each row's body poses and
the next checkpoint exactly.
"""

import argparse
import json
import sys

import mujoco
import numpy as np

from reader import Package, sha256_file
from recorder import STATE_SPEC, static_arrays

STATIC_COMPARE = ("body_parentid", "geom_type", "geom_bodyid", "geom_size", "cam_bodyid", "cam_fovy", "jnt_type")


def load_model(pkg: Package):
    mjb = pkg.path / "model.mjb"
    if sha256_file(mjb) != pkg.manifest["model"]["mjb_sha256"]:
        raise ValueError("model.mjb hash differs from manifest")
    m = mujoco.MjModel.from_binary_path(str(mjb))
    p = []
    live = static_arrays(m, pkg.static["belt_geom"])
    for k in STATIC_COMPARE + ("body_name", "cam_name", "mesh_vert", "mesh_face"):
        if not np.array_equal(live[k], pkg.static[k]):
            p.append(f"model.mjb {k} differs from static.npz")
    xml = pkg.path / "model.xml"
    if xml.exists():
        assets = {}
        for a in pkg.manifest["model"]["assets"]:
            f = pkg.path / "assets" / a["name"]  # only the package copy, never the recorded source path
            if not f.exists() or sha256_file(f) != a["sha256"]:
                p.append(f"asset {a['name']} missing from package or changed")
                continue
            assets[a["name"]] = f.read_bytes()
        try:
            mx = mujoco.MjModel.from_xml_string(xml.read_text(), assets)
            sx = static_arrays(mx, pkg.static["belt_geom"])
            for k in STATIC_COMPARE:
                if not np.allclose(sx[k], pkg.static[k]):
                    p.append(f"model.xml {k} differs from static.npz")
        except ValueError as e:  # e.g. asset paths that no longer exist on this machine
            p.append(f"model.xml does not compile here: {e}")
    return m, p


def replay(path, max_intervals=None) -> dict:
    pkg = Package(path, allow_incomplete=True)
    m, p = load_model(pkg)
    d = mujoco.MjData(m)
    r = pkg.rows
    belts = pkg.static["belt_geom"]
    m.flg_surfacevel = 1  # recorded surfacevel_pre is already the effective value (0 when the flag was off)
    ck_step = np.concatenate([s["ckpt_step"] for s in pkg.segments])
    ck_state = np.concatenate([s["ckpt_state"] for s in pkg.segments])
    row = {int(s): i for i, s in enumerate(r["step"])}
    n = steps = 0
    for a in range(len(ck_step)):
        if max_intervals is not None and n >= max_intervals:
            break
        end = int(ck_step[a + 1]) if a + 1 < len(ck_step) else int(r["step"][-1])  # tail after the last checkpoint
        mujoco.mj_setState(m, d, ck_state[a], STATE_SPEC)  # policy: allow B2 audit -- offline replay copy
        for k in range(int(ck_step[a]) + 1, end + 1):
            i = row[k]
            d.ctrl[:] = r["ctrl_pre"][i]
            m.geom_surfacevel[belts] = r["surfacevel_pre"][i]
            mujoco.mj_step(m, d)
            steps += 1
            mujoco.mj_kinematics(m, d)  # offline copy: refreshing xpos here cannot affect the recorded run
            if not np.array_equal(d.xpos.astype(np.float32), r["body_pos"][i]):
                p.append(f"body poses diverge at step {k} (interval from checkpoint {ck_step[a]})")
                break
        else:
            if a + 1 < len(ck_step):
                s = np.empty(ck_state.shape[1])
                mujoco.mj_getState(m, d, s, STATE_SPEC)
                if not np.array_equal(s, ck_state[a + 1]):
                    p.append(f"state at checkpoint {ck_step[a + 1]} not reproduced")
        n += 1
    return {"ok": not p, "problems": p, "intervals": n, "steps_replayed": steps}


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("package")
    ap.add_argument("--max-intervals", type=int)
    a = ap.parse_args()
    out = replay(a.package, a.max_intervals)
    print(json.dumps(out, indent=1, ensure_ascii=False))
    return 0 if out["ok"] else 1


if __name__ == "__main__":
    sys.exit(main())
