"""Overhead, disk and integration runs for the recorder. Prints JSON; writes packages under telemetry/out/ (ignored).

Usage (repo root):
  sim/.venv/bin/python telemetry/bench.py sample            # rebuild telemetry/sample/ (committed example package)
  sim/.venv/bin/python telemetry/bench.py load [--boxes 60]   # MiniSim with many contacting boxes, 10 s
  sim/.venv/bin/python telemetry/bench.py cell [--seconds 10] # sim/runtime.py Sim, if present: verify, replay, A/B
"""

import argparse
import json
import os
import pathlib
import shutil
import subprocess
import sys
import time

import mujoco
import numpy as np
from PIL import Image

import minisim
import reader
import recorder
import replay

HERE = pathlib.Path(__file__).resolve().parent
OUT = HERE / "out"


def attach(sim, out, **kw):
    meta = sim.meta()
    rec = recorder.Recorder(
        sim.model,
        sim.data,
        out,
        belts=meta["belts"],
        cameras=meta["cameras"],
        model_xml=meta["model_xml"],
        asset_files=meta["asset_files"],
        seed_sha256=meta.get("seed_sha256"),
        clock=meta.get("clock", "continuous"),
        **kw,
    )
    sim.add_step_callback(rec.on_step, every=1)
    sim.add_event_sink(rec.sink)
    return rec


def timed_run(make, steps, out=None, drive=None):
    """Run `steps` physics steps; with `out`, record. Returns (sim, rec, wall s, FULLPHYSICS state sequence hash)."""
    sim = make()
    rec = attach(sim, out) if out else None
    spec = mujoco.mjtState.mjSTATE_FULLPHYSICS
    st = np.empty(mujoco.mj_stateSize(sim.model, spec))
    h = __import__("hashlib").sha256()

    def digest(m, d):
        mujoco.mj_getState(m, d, st, spec)
        h.update(st.tobytes())

    sim.add_step_callback(digest)
    if drive:
        drive(sim)
    t = time.perf_counter()
    sim.step(steps)
    wall = time.perf_counter() - t
    if rec:
        rec.close()
    return sim, rec, wall, h.hexdigest()


def report(name, sim, rec, wall_bare, wall_rec, same, steps, out):
    man = rec.manifest
    st = man["stats"]
    v = reader.verify(out)
    rp = replay.replay(out)
    sim_s = steps * sim.model.opt.timestep
    return {
        "run": name,
        "nbody": sim.model.nbody,
        "ncam": sim.model.ncam,
        "nq": sim.model.nq,
        "steps": steps,
        "bare_us_per_step": round(wall_bare / steps * 1e6, 1),
        "recorded_us_per_step": round(wall_rec / steps * 1e6, 1),
        "hot_us_mean": round(st["hot_ns_mean"] / 1e3, 1),
        "hot_us_p50": round(st["hot_ns_p50"] / 1e3, 1),
        "hot_us_p99": round(st["hot_ns_p99"] / 1e3, 1),
        "hot_us_max": round(st["hot_ns_max"] / 1e3, 1),
        "writer_seconds": st["writer_seconds"],
        "writer_queue_max": st["writer_queue_max"],
        "disk_bytes_per_sim_s": round(st["steps_bytes"] / sim_s),
        "disk_GB_per_90min": round(st["steps_bytes"] / sim_s * 5400 / 1e9, 2),
        "state_sequence_identical_with_and_without_recorder": same,
        "verify_ok": v["ok"],
        "verify_problems": v["problems"],
        "replay_ok": rp["ok"],
        "replay_problems": rp["problems"][:3],
        "replay_steps": rp["steps_replayed"],
        "loadavg": man["machine"]["loadavg_start"],
        "ncpu": man["machine"]["ncpu"],
    }


def ab(name, make, steps, drive=None):
    out = OUT / name
    shutil.rmtree(out, ignore_errors=True)
    _, _, wall_bare, h0 = timed_run(make, steps, drive=drive)
    sim, rec, wall_rec, h1 = timed_run(make, steps, out, drive=drive)
    return report(name, sim, rec, wall_bare, wall_rec, h0 == h1, steps, out)


def cmd_sample(_):
    dst = HERE / "sample"
    shutil.rmtree(dst, ignore_errors=True)
    png = OUT / "sample_label.png"
    img = np.full((64, 96, 3), 255, np.uint8)
    img[:32, :48] = [255, 0, 0]  # printed top-left corner
    Image.fromarray(img).save(png)
    s = minisim.MiniSim(label_png=str(png))
    rec = attach(s, dst, seg_steps=500)
    s.event("mode", data={"clock": "continuous"})
    s.event("command", arm="left", plan_id="p1", phase_id=0, frame_id=12, data={"skill": "pick_top"})
    s.step(400)
    s.event("receipt", arm="left", plan_id="p1", phase_id=0, frame_id=12, data={"accepted": True})
    s.step(1200)
    rec.close()
    print(json.dumps({"sample": str(dst), "verify": reader.verify(dst), "replay": replay.replay(dst)}, indent=1))


def cmd_load(a):
    print(json.dumps(ab(f"load{a.boxes}", lambda: minisim.MiniSim(n_boxes=a.boxes), 5000), indent=1))


def cmd_cell(a):
    sys.path.insert(0, str(HERE.parent / "sim"))
    try:
        import runtime
    except ImportError as e:
        print(json.dumps({"cell": "unavailable", "error": repr(e)}))
        return 1
    cs = runtime.scene
    labels = OUT / "labels"  # label textures live outside the package; the package must carry its own copies
    labels.mkdir(exist_ok=True)
    for i, rgb in enumerate(([255, 0, 0], [0, 160, 255], [255, 200, 0])):
        img = np.full((64, 96, 3), 255, np.uint8)
        img[:32, :48] = rgb  # marks the printed top-left corner
        Image.fromarray(img).save(labels / f"cell_label{i}.png")
    lab = [cs.Label("+z", str(labels / f"cell_label{i}.png"), (0.12, 0.08)) for i in range(3)]
    parcels = [
        cs.Parcel("p0", (0.30, 0.22, 0.11), 1.5, (-1.70, 0.0, cs.BELT_Z + 0.056), labels=[lab[0]]),
        cs.Parcel("p1", (0.22, 0.16, 0.08), 1.0, (-1.30, 0.02, cs.BELT_Z + 0.041), yaw=0.3, labels=[lab[1]]),
        cs.Parcel("p2", (0.35, 0.25, 0.20), 2.5, (-0.80, -0.01, cs.BELT_Z + 0.101), labels=[lab[2]]),
    ]

    def drive(sim):  # both arms sweep so wrist cameras move while the belts accumulate
        for side, sgn in (("left", 1), ("right", -1)):
            q = np.array(cs.HOME[side])
            sim.set_traj(side, [2.0, 4.0, 6.0], [q + sgn * 0.3, q - sgn * 0.2, q])

    steps = round(a.seconds / cs.DT)
    r = ab("cell", lambda: runtime.Sim(parcels), steps, drive=drive)
    r["sim_runtime_sha256"] = recorder.sha256_file(HERE.parent / "sim" / "runtime.py")
    r["sim_scene_sha256"] = recorder.sha256_file(HERE.parent / "sim" / "scene.py")
    pkg = reader.Package(OUT / "cell")
    r["belt_travel_end"] = pkg.rows["belt_travel"][-1].round(4).tolist()
    r["contacts_total"] = int(pkg.rows["contact_n_pre"].sum())

    # independence: copy, render reference frames with the model built from sim/ sources, then check the copy
    # inside a sandbox that cannot read sim/assets, the label sources or the original package
    indep = OUT / "cell_indep"
    shutil.rmtree(indep, ignore_errors=True)
    shutil.copytree(OUT / "cell", indep)
    broken = OUT / "cell_indep_missing_mesh"
    shutil.rmtree(broken, ignore_errors=True)
    shutil.copytree(OUT / "cell", broken)
    (broken / "assets" / "base_1.obj").unlink()
    ref = OUT / "cell_reference_frames.npz"
    np.savez(ref, **render_from_checkpoint(runtime.Sim(parcels).model, pkg))
    deny = [HERE.parent / "sim" / "assets", labels, OUT / "cell"]
    profile = "(version 1)(allow default)" + "".join(f'(deny file-read* (subpath "{x}"))' for x in deny)
    # shortcut: read denial exists only via macOS sandbox-exec; elsewhere the run is reported as not sandboxed
    sandbox = ["sandbox-exec", "-p", profile] if sys.platform == "darwin" else []
    cmd = [
        *sandbox,
        sys.executable,
        str(HERE / "bench.py"),
        "indep",
        str(indep),
        str(broken),
        str(ref),
    ]
    out = subprocess.run(cmd, capture_output=True, text=True)
    r["independent_copy"] = json.loads(out.stdout) if out.returncode == 0 else {"error": out.stderr[-2000:]}
    r["independent_copy"]["sandbox_denied_reads"] = [str(x) for x in deny] if sandbox else []
    print(json.dumps(r, indent=1))
    return 0


REF_CAMS = ("overview", "left_wrist", "top")


def render_from_checkpoint(m, pkg, ckpt=1):
    d = mujoco.MjData(m)
    state = pkg.segments[0]["ckpt_state"][ckpt]
    mujoco.mj_setState(m, d, state, recorder.STATE_SPEC)  # policy: allow B2 audit -- offline copy for rendering
    mujoco.mj_forward(m, d)
    with mujoco.Renderer(m, 240, 320) as ren:
        frames = {}
        for cam in REF_CAMS:
            ren.update_scene(d, cam)
            frames[cam] = ren.render()
    return frames


def cmd_indep(a):
    """Runs inside the sandbox: everything must come from the copied package."""
    opened = []
    sys.addaudithook(lambda ev, args: ev == "open" and opened.append(str(args[0])))
    pkg_dir = pathlib.Path(a.package).resolve()
    v = reader.verify(pkg_dir)
    rp = replay.replay(pkg_dir)
    pkg = reader.Package(pkg_dir)
    m, problems = replay.load_model(pkg)
    ref = reader.load_npz(a.reference)
    got = render_from_checkpoint(m, pkg)
    bad = replay.replay(a.broken)
    system = ["/dev/", "/System/", "/usr/", os.environ.get("SYSTEMROOT", "/nonexistent")]
    allowed = tuple(
        os.path.normcase(x) for x in (str(pkg_dir), sys.prefix, sys.base_prefix, str(HERE), a.reference, *system)
    )
    outside = sorted({f for f in opened if os.path.isabs(f) and not os.path.normcase(f).startswith(allowed)})
    try:  # the sandbox must really be in force, or the result above proves nothing
        (HERE.parent / "sim" / "assets" / "menagerie_ur5e.sha256").read_bytes()
        blocked = False
    except PermissionError:
        blocked = True
    print(
        json.dumps(
            {
                "package": str(pkg_dir),
                "sandbox_blocks_sim_assets": blocked,
                "verify_ok": v["ok"],
                "verify_problems": v["problems"],
                "replay_ok": rp["ok"],
                "replay_problems": rp["problems"],
                "replay_steps": rp["steps_replayed"],
                "model_xml_recompiles_from_package_assets": not problems,
                "render_equal_to_source_model": {c: bool(np.array_equal(ref[c], got[c])) for c in REF_CAMS},
                "render_nonblank": {c: int(np.ptp(got[c])) for c in REF_CAMS},
                "python_file_opens_outside_package_and_runtime": outside,
                "negative_missing_mesh": {"package": a.broken, "replay_ok": bad["ok"], "problems": bad["problems"]},
            }
        )
    )
    return 0


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    sub = ap.add_subparsers(dest="cmd", required=True)
    sub.add_parser("sample")
    p = sub.add_parser("load")
    p.add_argument("--boxes", type=int, default=60)
    p = sub.add_parser("cell")
    p.add_argument("--seconds", type=float, default=10.0)
    p = sub.add_parser("indep", help="internal: run by `cell` inside sandbox-exec")
    p.add_argument("package")
    p.add_argument("broken")
    p.add_argument("reference")
    a = ap.parse_args()
    if a.cmd != "indep":
        OUT.mkdir(exist_ok=True)
    print(f"# loadavg {getattr(os, 'getloadavg', lambda: None)()}", file=sys.stderr)
    return {"sample": cmd_sample, "load": cmd_load, "cell": cmd_cell, "indep": cmd_indep}[a.cmd](a) or 0


if __name__ == "__main__":
    sys.exit(main())
