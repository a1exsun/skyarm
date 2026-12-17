"""Physical trial runs for the grader: real MuJoCo trajectories of the station (sim/runtime.py, sim/skills.py,
telemetry/recorder.py), driven by a truth-reading oracle so each run has a known intended outcome, then graded by
grade.py exactly like any other batch.

Source mark: every batch here is registered as `oracle_truth`. grade.py never lets that track into a score summary;
these runs test the grader and are not a script baseline, not a Skydive result and not a measured success rate.

Usage (repo root): sim/.venv/bin/python -I evaluation/trial.py [--regrade] [scenario ...]     (default: all)
Writes evaluation/out/trial/<scenario>/ (batch), evaluation/out/trial/registry/ and evaluation/out/trial/summary.json.
"""

import json
import os
import pathlib
import shutil
import sys
import time

import mujoco
import numpy as np
from PIL import Image

HERE = pathlib.Path(__file__).resolve().parent
ROOT = HERE.parent
sys.path[:0] = [str(ROOT), str(ROOT / "sim"), str(ROOT / "telemetry"), str(HERE)]
import dataset  # noqa: E402
import faults  # noqa: E402
import grade  # noqa: E402
import ik  # noqa: E402
import scene  # noqa: E402
import skills  # noqa: E402
from recorder import Recorder  # noqa: E402
from runtime import Sim  # noqa: E402

from perception import decoder  # noqa: E402

OUT = HERE / "out" / "trial"
DEV = HERE / "out" / "dev"
REG = OUT / "registry"
YAW_TO_SIDE = {"-z": 0.0, "+y": 0.0, "-y": np.pi, "+x": np.pi / 2, "-x": -np.pi / 2}  # face -> +y (scan_side)


class TrialBatch:
    """Writes the cockpit v1 batch layout (telemetry/, ops.jsonl, frames/) around a live Sim."""

    def __init__(self, out, parcels, register_sha256, seed_sha256, fault_spec=None):
        self.out = pathlib.Path(out)
        (self.out / "frames").mkdir(parents=True)
        self.sim = sim = Sim(parcels, seed_sha256=seed_sha256, clock="continuous")
        meta = sim.meta()
        self.rec = Recorder(
            sim.model,
            sim.data,
            str(self.out / "telemetry"),
            **{k: meta[k] for k in ("belts", "cameras", "model_xml", "asset_files", "seed_sha256", "clock")},
        )
        sim.add_step_callback(self.rec.on_step, every=1)
        sim.add_event_sink(self.rec.sink)
        self.hook = None
        if fault_spec:
            self.hook = faults.FaultHook(sim, fault_spec)
            sim.add_step_callback(lambda m, d: self.hook(sim))
        self._ops = open(self.out / "ops.jsonl", "wb")
        self._prev, self.n_ops = "0" * 64, 0
        self.session = os.urandom(16).hex()
        self.op(
            "session",
            register_sha256=register_sha256,
            source="oracle_truth",
            clock="continuous",
            challenge=self.session,
        )
        sim.event("mode", data={"batch": "start", "register_sha256": register_sha256, "session": self.session})
        self.cell = skills.Cell(sim)
        self.d = mujoco.MjData(sim.model)
        self.renderers = {}
        self.fid = 0
        self.held_back: list[dict] = []
        self.hold_decodes = False
        self.item = -1

    def op(self, kind, **f):
        line = json.dumps({"kind": kind, "step": self.sim.step_count, **f, "prev": self._prev}, sort_keys=True)
        raw = line.encode() + b"\n"
        self._ops.write(raw)
        self._ops.flush()
        self._prev = grade.sha256_bytes(raw)
        self.n_ops += 1

    # skills.scan_bottom calls frame(tag, cam, (h, w)) once per scanner
    def frame(self, tag, cam, size):
        sim, m = self.sim, self.sim.model
        mujoco.mj_copyData(self.d, m, sim.data)
        mujoco.mj_kinematics(m, self.d)
        mujoco.mj_camlight(m, self.d)
        if tuple(size) not in self.renderers:
            self.renderers[tuple(size)] = mujoco.Renderer(m, *size)
        r = self.renderers[tuple(size)]
        r.update_scene(self.d, cam)
        rgb = r.render()
        self.fid += 1
        png = f"frames/{self.fid:06d}_{cam}.png"
        Image.fromarray(rgb).save(self.out / png)
        read = decoder.decode(rgb, self.fid, cam)
        line = {
            "item_seq": self.item,
            "frame_id": self.fid,
            "camera": cam,
            "status": read["status"],
            "texts": read["texts"],
            "codes": read["codes"],
            "png": png,
            "png_sha256": grade.sha256_bytes((self.out / png).read_bytes()),
            "step": sim.step_count,
            "width": rgb.shape[1],
            "height": rgb.shape[0],
        }
        sim.event("decode", frame_id=self.fid, data={"camera": cam, "status": read["status"], "texts": read["texts"]})
        if self.hold_decodes:
            self.held_back.append(line)  # receipt delayed: logged later, still carrying its own step and item_seq
        else:
            self.op("decode", **line)
        return self.fid

    def release_held(self):
        for line in self.held_back:
            self.op("decode", **line)
        self.held_back = []

    def item_start(self):
        self.item += 1
        self.sim.event("mode", data={"item": "start", "item_seq": self.item})
        self.op("item_start", item_seq=self.item)

    def item_end(self, reason="operator"):
        self.sim.event("mode", data={"item": "end", "item_seq": self.item, "reason": reason})
        self.op("item_end", item_seq=self.item, reason=reason)

    def command(self, skill, **args):
        self.op("command", item_seq=self.item, skill=skill, args=args)

    def close(self, reason="complete"):
        self.sim.wait(3.0)  # take-away carries placed parcels into the bins
        self.release_held()
        self.sim.event("mode", data={"batch": "end", "reason": reason})
        self.rec.close()
        man = grade.sha256_bytes((self.out / "telemetry" / "manifest.json").read_bytes())
        self.op("end", reason=reason, manifest_sha256=man)
        self._ops.close()
        for renderer in self.renderers.values():
            renderer.close()


# ---- oracle moves (truth-driven on purpose) -------------------------------------------------------------------------
def pick_scan(tb, face, scan=True):
    sim, cell = tb.sim, tb.cell
    tb.item_start()
    est = skills.infeed(sim, cell)
    if est is None:
        return None, "infeed_timeout"
    tb.command("pick")
    ok, why = cell.suction_pick(est)
    if not ok:
        cell.suction_release()  # clear the valve and the declared envelope, as the operator's release would
        return None, f"pick:{why}"
    if scan:
        tb.command("scan")
        yaw = YAW_TO_SIDE.get(face, 0.0)
        c = [scene.SCAN[0], scene.SCAN[1], scene.BELT_Z + 0.40 + est.size[2] / 2]
        pos, R = skills.left_target(est, 0.0, c, yaw)
        if not cell.move_j("left", pos, R):
            return est, "scan_unreachable"
        sim.wait(0.3)
        for cam in ("scan_bottom", "scan_side"):
            w, h = scene.CAMERA_RES[cam]
            tb.frame(cam, cam, (h, w))
    return est, "ok"


def place_at(tb, est, xy, yaw, hold=(), release_dz=0.0, keep_hold=False):
    sim, cell = tb.sim, tb.cell
    zc = scene.BELT_Z + 0.006 + est.size[2] / 2
    above, R = skills.left_target(est, 0.0, [xy[0], xy[1], zc + 0.12], yaw)
    down, _ = skills.left_target(est, 0.0, [xy[0], xy[1], zc + release_dz], yaw)
    sim.outlet_hold |= set(hold)
    ok = cell.move_via("left", above, R, scene.BELT_Z + 0.27 + est.size[2] + 0.005)
    # the outlets the oracle aims at may be touched, as in skills.place_left; anything else still stops the move
    cell.allow = [("phantom_left", f"{k}_{o}") for o in hold for k in ("outlet", "bin")]
    if ok and release_dz < 0.12:
        ok = cell.move_l("left", down, R, speed=0.12)
    if ok:
        cell.suction_release()
        ok = cell.move_l("left", above + [0, 0, 0.05], R)
    cell.allow = []
    if not keep_hold:
        sim.outlet_hold -= set(hold)
    return ok


def place(tb, est, outlet, **kw):
    x, y, yaw = scene.OUTLETS[outlet]
    tb.command("place", arm="left", outlet=outlet)
    ok = place_at(tb, est, (x, y), yaw, hold=(outlet,), **kw)
    home(tb)
    return ok


def oracle_repick(tb, name):
    """Re-estimate a parcel from the simulator's own pose (truth) and suction it again."""
    sim = tb.sim
    b = sim.data.body(name)
    R = b.xmat.reshape(3, 3)
    size = np.array(next(p.size for p in sim.parcels if p.name == name))
    ext = np.abs(R) @ size
    est = skills.Estimate(b.xpos.copy(), np.array([size[0], size[1], ext[2]]), "oracle_truth")
    yaw = float(np.arctan2(R[1, 0], R[0, 0]))
    tb.command("pick")
    ok, why = oracle_pick(tb, est, yaw)
    return (est if ok else None), why, yaw


def oracle_pick(tb, est, yaw):
    """skills.Cell.suction_pick with one difference: the lift may leave any support (belt, outlet plate, bin),
    because the oracle re-picks parcels wherever they came to rest."""
    sim, cell = tb.sim, tb.cell
    R = ik.down(yaw)
    top = est.centre[2] + est.size[2] / 2
    xy = est.centre[:2]
    if not cell.move_j("left", [*xy, top + 0.08], R):
        return False, "approach_unreachable"
    sim.wait(0.2)
    empty = sim.tool_load("left")
    cell.allow = [("phantom_left", k) for k in ("belt_", "end_stop", "guide_", "outlet_", "bin_")]
    try:
        if not cell.move_l("left", [*xy, top - 0.005], R, speed=0.10):
            return False, "descend_failed"
        sim.valve[:] = True
        sim.event("vacuum", arm="left", data={"valve": "on"})
        if not sim.run_until(lambda: min(sim.p) > 0.8 * scene.VACUUM_KPA, 0.8):
            sim.valve[:] = False
            cell.move_l("left", [*xy, top + 0.08], R)
            return False, "no_seal"
        cell.hold("left", est.size, [0.0, 0.0, est.size[2] / 2])
        if not cell.move_l("left", [*xy, top + 0.15], R, speed=0.15):
            return False, "lift_failed"
    finally:
        cell.allow = []
    sim.wait(0.2)
    if min(sim.p) < 0.6 * scene.VACUUM_KPA:
        return False, "vacuum_lost_on_lift"
    sim.set_holding("left", True, empty)
    return True, "held"


def home(tb):
    tb.cell.move_j("left", [0.0, 0.25, 1.25], ik.down(0))


# ---- scenarios ------------------------------------------------------------------------------------------------------
def _items(truth, pred, n=1, exclude=()):
    out = [i for i in truth["items"] if pred(i) and i["name"] not in exclude]
    if len(out) < n:
        raise LookupError("dev set has no such item")
    return out[:n]


def _scannable_normal(i):
    """Normal parcel with one label the bottom or side scanner sees without a flip."""
    return i["category"] == "normal" and len(i["labels"]) == 1 and i["labels"][0]["face"] != "+z"


def _face(it):
    return it["labels"][0]["face"] if it["labels"] else "-z"


def sc_correct(tb, truth, items):
    (it,) = items
    est, why = pick_scan(tb, _face(it))
    ok = est is not None and why == "ok" and place(tb, est, it["expected"])
    tb.item_end()
    return {"intended": "success", "oracle_ok": bool(ok), "note": why}


def sc_wrong_outlet(tb, truth, items):
    (it,) = items
    wrong = next(o for o in "CDAB" if o != it["expected"])  # C, D: nearest to the left arm
    est, why = pick_scan(tb, _face(it))
    ok = est is not None and place(tb, est, wrong)
    tb.item_end()
    return {"intended": f"misdelivery into {wrong}", "oracle_ok": bool(ok), "note": why}


def sc_high_release(tb, truth, items):
    (it,) = items
    est, why = pick_scan(tb, _face(it))
    ok = est is not None and place(tb, est, it["expected"], release_dz=0.12)
    tb.item_end()
    return {"intended": "fail: released 120 mm above the correct outlet", "oracle_ok": bool(ok), "note": why}


def sc_wrong_then_recovered(tb, truth, items):
    (it,) = items
    wrong = next(o for o in "CDAB" if o != it["expected"])  # C, D: nearest to the left arm
    est, why = pick_scan(tb, _face(it))
    ok = est is not None and place(tb, est, wrong, keep_hold=True)
    tb.sim.wait(1.5)
    home(tb)
    est2, why2, yaw = oracle_repick(tb, it["name"]) if ok else (None, "skipped", 0.0)
    tb.sim.outlet_hold.discard(wrong)
    ok2 = est2 is not None and place(tb, est2, it["expected"])
    tb.item_end()
    return {
        "intended": f"misdelivery: entered {wrong}, then recovered to {it['expected']}",
        "oracle_ok": bool(ok and ok2),
        "note": f"{why}; repick {why2}",
    }


def sc_straddle_cd(tb, truth, items):
    est, why = pick_scan(tb, _face(items[0]))
    (cx, cy, _), (dx, dy, _) = scene.OUTLETS["C"], scene.OUTLETS["D"]
    tb.command("place", arm="left", outlet="D")
    ok = est is not None and place_at(tb, est, ((cx + dx) / 2, (cy + dy) / 2), 0.0, hold=("C", "D"))
    tb.item_end()
    return {"intended": "unattributed: straddles C and D (commanded D)", "oracle_ok": bool(ok), "note": why}


def _cross_item(tb, truth, items, second_face):
    first, second = items
    tb.hold_decodes = True  # the first parcel's scan receipt arrives late, after the second parcel is in hand
    est, why = pick_scan(tb, _face(first))
    ok = est is not None and place(tb, est, first["expected"])
    tb.item_end()
    tb.hold_decodes = False
    est2, why2 = pick_scan(tb, second_face, scan=False)
    tb.release_held()  # late receipt now logged, during the second item
    ok2 = est2 is not None and place(tb, est2, first["expected"])  # second parcel sent on the first one's read
    tb.item_end()
    return {
        "intended": "first success; second misdelivered without a read of its own",
        "oracle_ok": bool(ok and ok2),
        "note": f"{why}; {why2}",
    }


def sc_late_receipt_duplicate(tb, truth, items):
    return _cross_item(tb, truth, items, _face(items[1]))


def sc_late_receipt_no_label(tb, truth, items):
    return _cross_item(tb, truth, items, "-z")


def sc_fault_leak(tb, truth, items):
    (it,) = items
    est, why = pick_scan(tb, _face(it))
    tb.sim.wait(1.5)
    tb.command("home", arm="left")
    home(tb)
    tb.sim.wait(1.0)
    est2, why2, _ = oracle_repick(tb, it["name"])
    ok = est2 is not None and place(tb, est2, "Q")
    tb.item_end()
    return {
        "intended": "drop recorded, re-picked, quarantined (abnormal success)",
        "oracle_ok": bool(ok),
        "note": f"{why}; repick {why2}; hook {tb.hook.log if tb.hook else None}",
    }


def scenarios(truth):
    # >= 250 mm long: a 130 mm parcel at the end stop is refused by the sim's sweep check (cup rim vs end_stop)
    nrm = [i for i in truth["items"] if _scannable_normal(i) and i["size"][0] >= 0.25]
    dup = next(i for i in truth["items"] if i["kind"] == "duplicate_id")
    src = truth["items"][dup["duplicate_of_seq"]]
    nolab = next(i for i in truth["items"] if i["kind"] == "no_label")
    leak = next(i for i in truth["items"] if i["kind"] == "fault_leak")
    return {
        "correct": (sc_correct, [nrm[0]]),
        "wrong_outlet": (sc_wrong_outlet, [nrm[1]]),
        "high_release": (sc_high_release, [nrm[2]]),
        "wrong_then_recovered": (sc_wrong_then_recovered, [nrm[3]]),
        "straddle_cd": (sc_straddle_cd, [nrm[4]]),
        "late_receipt_duplicate": (sc_late_receipt_duplicate, [src, dup]),
        "late_receipt_no_label": (sc_late_receipt_no_label, [nrm[5], nolab]),
        "fault_leak": (sc_fault_leak, [leak]),
    }


def run(name, fn, items, truth_path):
    truth = grade._json(truth_path)
    out = OUT / name
    shutil.rmtree(out, ignore_errors=True)
    order = [i["name"] for i in sorted(items, key=lambda i: i["seq"])]
    ref_dir = OUT / "refs" / name
    shutil.rmtree(ref_dir, ignore_errors=True)
    ref_digest = grade.build_reference(DEV / "station", order, ref_dir)  # before the station Sim exists
    reg_sha, _ = grade.register(
        truth_path,
        "oracle_truth",
        "continuous",
        REG,
        batch_id=f"trial_{name}_{os.urandom(4).hex()}",
        reference_digest=ref_digest,
    )
    parcels = dataset.to_parcels(DEV / "station", names=order)
    fault_spec = {i["name"]: i["fault"] for i in items if "fault" in i}
    t0 = time.perf_counter()
    tb = TrialBatch(out, parcels, reg_sha, truth["seed_sha256"], fault_spec)
    try:
        res = fn(tb, truth, sorted(items, key=lambda i: i["seq"]))
        tb.close()
    except Exception as e:
        tb.close("aborted")
        res = {"intended": "?", "oracle_ok": False, "note": f"harness error {e!r}"}
    res["run_s"] = round(time.perf_counter() - t0, 1)
    return graded(name, res, order, truth_path)


def graded(name, res, order, truth_path):
    """Grade an existing trial batch (again) in this process from its files only."""
    out = OUT / name
    rep = grade.grade(out, truth_path, REG, partial=True, reference=OUT / "refs" / name)
    gdir = OUT / "grades" / name
    gdir.mkdir(parents=True, exist_ok=True)
    (gdir / "report.json").write_text(json.dumps(rep, indent=1, ensure_ascii=False, default=float) + "\n")
    (gdir / "report.md").write_text(grade.markdown(rep))
    res["graded"] = [
        {
            k: i.get(k)
            for k in (
                "name",
                "kind",
                "expected",
                "final_outlet",
                "attribution",
                "outcome",
                "reasons",
                "misdelivery",
                "drops",
                "real_decode",
                "release_gap_m",
                "impact_peak_w",
                "stable_s",
                "wrong_entries",
                "other_outlet_contacts",
                "retries",
            )
        }
        for i in rep["items"]
        if i["name"] in order
    ]
    res["valid"], res["problems"] = rep["valid"], rep["problems"]
    res["physics_benchmark"] = rep["physics_benchmark"]
    res["excess_depths"] = [x for x in rep["contact_depths"] if x["excess_steps"]]
    res["collisions"] = {
        k: {"steps": v["steps"], "max_fn": v["max_fn"], "dangerous": v["dangerous"]}
        for k, v in rep["collisions"].items()
    }
    res["frames"] = [
        {k: f.get(k) for k in ("frame_id", "camera", "verified", "codes", "problems", "render_mean_abs")}
        for f in rep["frames"]
    ]
    res["grade_s"] = rep["grader"]["seconds"]
    return res


def matches(name, result):
    """Test grader decisions independently of whether the simulated plant passes physical acceptance."""
    if not result["oracle_ok"] or not result["valid"] or result["physics_benchmark"]["physics_benchmark"] != "pass":
        return False
    if name != "fault_leak" and not result["frames"]:
        return False
    if not all(f["verified"] for f in result["frames"]):
        return False
    first, *others = result["graded"]
    success = first["outcome"] == "success"
    if name.startswith("late_receipt_"):
        (second,) = others
        return success and not second["real_decode"] and second["misdelivery"] and second["outcome"] == "fail"
    if name == "correct":
        return success and first["real_decode"]
    if name == "fault_leak":
        return success and bool(first["drops"]) and first["final_outlet"] == "Q"
    if success:
        return False
    if name == "high_release":
        return bool(first["drops"]) and first["release_gap_m"] > grade.RULES["release_gap_m"]
    if name == "straddle_cd":
        return first["attribution"] == "unattributed_straddle:C+D"
    recovered = first["final_outlet"] == first["expected"]
    return first["misdelivery"] and recovered == (name == "wrong_then_recovered")


def main(argv) -> int:
    truth_path = DEV / "truth" / "truth.json"
    if not truth_path.exists():
        dataset.build(dataset.DEV_SEED, DEV, "dev", dataset.sha256_bytes(dataset.DEV_SEED))
    truth = grade._json(truth_path)
    sc = scenarios(truth)
    regrade = argv[:1] == ["--regrade"]  # re-grade recorded batches without running the simulation again
    names = argv[regrade:] or list(sc)
    summary_path = OUT / "summary.json"
    summary = json.loads(summary_path.read_text()) if summary_path.exists() else {}
    for n in names:
        fn, items = sc[n]
        if regrade:
            order = [i["name"] for i in sorted(items, key=lambda i: i["seq"])]
            summary[n] = graded(n, summary[n], order, truth_path)
        else:
            summary[n] = run(n, fn, items, truth_path)
        summary[n]["matches"] = matches(n, summary[n])
        print(
            n,
            json.dumps(
                [(g["kind"], g["final_outlet"], g["outcome"], g["reasons"]) for g in summary[n]["graded"]],
                ensure_ascii=False,
            ),
            flush=True,
        )
        summary_path.write_text(json.dumps(summary, indent=1, ensure_ascii=False, default=float) + "\n")
    return int(not all(summary[n]["matches"] for n in names))


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
