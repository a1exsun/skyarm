"""Physical experiments for SkyArm G1. Each scenario runs the continuous-clock simulation through scripted skills
(sensor-only controller) and writes out/experiments/<name>/report.json, frames/*.png and traj.npz.

Usage: .venv/bin/python experiments.py [--record] [scenario ...]    (no argument = all; see SCENARIOS)
  --record  also writes a self-contained telemetry package per scenario to out/telemetry/<name>

The Monitor below reads ground truth for scoring and evidence only; it is never handed to Cell/skills.
Scripted runs use known parcel lengths from the infeed gauge and known routes: physical validation, not a blind test.
"""

import json
import os
import pathlib
import sys
import time

import mujoco
import numpy as np
import scene
import skills
from PIL import Image
from runtime import Sim
from skills import (
    CUPS,
    HELD,
    handover,
    infeed,
    phase,
    pitch_down,
    place_left,
    place_right,
    scan_bottom,
    side_regrasp_flip,
)

HERE = pathlib.Path(__file__).resolve().parent
OUT = HERE / "out" / "experiments"
LABELS = HERE / "out" / "labels"
sys.path[:0] = [str(HERE.parent / "perception"), str(HERE.parent / "telemetry")]  # same uv environment
RECORD = False
# Public routing table (script baseline). Parcel numbers are synthetic and carry no destination.
ROUTES = {"SA20481733": "C", "SA77310429": "D", "SA51902866": "A", "SA30657714": "B"}


class Scanner:
    """Triggered scan cameras: render at CAMERA_RES on a private MjData copy, decode pixels with perception/decoder,
    emit a `decode` event. Usable as the `mon` argument of skills.scan_bottom."""

    def __init__(self, sim: Sim, out: pathlib.Path):
        import decoder

        self.sim, self.out, self.decode = sim, out, decoder.decode
        self.d = mujoco.MjData(sim.model)
        self.renderers: dict[tuple[int, int], mujoco.Renderer] = {}
        self.reads: list[dict] = []

    def frame(self, tag: str, cam: str, size) -> str:
        m = self.sim.model
        mujoco.mj_copyData(self.d, m, self.sim.data)
        mujoco.mj_kinematics(m, self.d)
        mujoco.mj_camlight(m, self.d)
        r = self.renderers.setdefault(tuple(size), mujoco.Renderer(m, *size))
        t0 = time.perf_counter()
        r.update_scene(self.d, cam)
        rgb = r.render()
        ms_render = (time.perf_counter() - t0) * 1e3
        fid = f"{self.sim.step_count}_{cam}"
        read = self.decode(rgb, fid, cam)
        read["render_ms"] = round(ms_render, 1)
        read["size"] = list(rgb.shape[1::-1])
        self.reads.append(read)
        data = {k: read[k] for k in ("camera", "status", "texts", "ms", "render_ms", "size")}
        self.sim.event("decode", frame_id=fid, data=data)
        self.sim.wait((ms_render + read["ms"]) / 1e3)  # physics keeps running while the frame is rendered and decoded
        (self.out / "frames").mkdir(parents=True, exist_ok=True)
        Image.fromarray(rgb).resize((rgb.shape[1] // 4, rgb.shape[0] // 4)).save(self.out / "frames" / f"{fid}.png")
        return fid

    def route(self) -> tuple[str, str]:
        import router

        exit_, why = router.route(__import__("decoder").merge(self.reads), ROUTES)
        return ("Q" if exit_ == "quarantine" else exit_), why


def label_png(text: str | None, fmt: str = "code128") -> str:
    """Label PNG from perception/labels; the file name is a hash so the number never appears in asset names."""
    import hashlib

    import labels

    LABELS.mkdir(parents=True, exist_ok=True)
    path = LABELS / f"label_{hashlib.sha256(f'{text}|{fmt}'.encode()).hexdigest()[:16]}.png"
    if not path.exists():
        labels.make_label(path, text, fmt)
    return str(path)


class Monitor:
    """Evaluation-only observer: every contact pair involving a robot or a parcel (time span, steps, peak normal force,
    normal impulse, phases), unexpected contacts, held-object slip and a 50 Hz replay trace.

    A parcel contact with a tool counts as expected only while the current phase (announced by the controller as a
    `phase` event) lists that tool prefix in `allow`. Everything else touching a robot is unexpected."""

    def __init__(self, sim: Sim, out: pathlib.Path):
        self.sim, self.out = sim, out
        m = sim.model
        self.parcel_bodies = {m.body(p.name).id: p.name for p in sim.parcels}
        self.robot_body = np.array([m.body(b).name.startswith(("left", "right")) for b in range(m.nbody)])
        self.contacts: dict[tuple[str, str], dict] = {}
        self.phase, self.allow = "start", ()
        self.trace: dict[str, list] = {"t": [], "qpos": [], "belt_travel": [], "ctrl": [], "vacuum_kpa": []}
        self.vmin = {p: 0.0 for p in self.parcel_bodies.values()}
        self._f = np.zeros(6)
        sim.add_step_callback(self._cb)
        sim.add_event_sink(self._on_event)
        self.renderer = mujoco.Renderer(m, 480, 640)
        self.d_render = mujoco.MjData(m)  # private copy so rendering never touches the simulation's MjData
        self.frames: list[str] = []
        (out / "frames").mkdir(parents=True, exist_ok=True)

    def _on_event(self, step, t, kind, f) -> None:
        if kind == "mode" and "phase" in f["data"]:
            self.phase, self.allow = f["data"]["phase"], tuple(f["data"]["allow"])

    @property
    def collisions(self) -> list[dict]:
        return [dict(pair=list(k), **v) for k, v in self.contacts.items() if v["unexpected_steps"]]

    def _cb(self, m, d) -> None:
        t = d.time - m.opt.timestep  # contacts were computed at the start of the step that just finished
        for i in range(d.ncon):
            c = d.contact[i]
            b1, b2 = m.geom_bodyid[c.geom1], m.geom_bodyid[c.geom2]
            p1, p2 = b1 in self.parcel_bodies, b2 in self.parcel_bodies
            r1, r2 = self.robot_body[b1], self.robot_body[b2]
            if not (r1 or r2 or p1 or p2):
                continue
            if r1 and r2 and m.body(b1).rootid == m.body(b2).rootid:
                continue  # within one arm (finger pad vs pad, cup vs manifold)
            n1, n2 = m.geom(c.geom1).name, m.geom(c.geom2).name
            bad = False
            if r1 or r2:
                if p1 or p2:
                    tool = n2 if p1 else n1
                    bad = not tool.startswith(self.allow) if self.allow else True
                else:
                    bad = True  # robot vs environment, or left vs right
            elif self.phase.startswith(HELD):  # a carried parcel may only meet the outlet it is being placed on
                env = n2 if p1 else n1
                bad = not (self.phase.startswith("place") and env.startswith("outlet_"))
            mujoco.mj_contactForce(m, d, i, self._f)
            key = (m.body(b1).name + ":" + n1, m.body(b2).name + ":" + n2)
            rec = self.contacts.setdefault(
                key,
                {"first_t": round(t, 4), "last_t": 0.0, "steps": 0, "unexpected_steps": 0, "max_fn": 0.0,
                 "impulse_n": 0.0, "phases": []},
            )  # fmt: skip
            rec["last_t"] = round(t, 4)
            rec["steps"] += 1
            rec["unexpected_steps"] += int(bad)
            rec["max_fn"] = max(rec["max_fn"], float(self._f[0]))
            rec["impulse_n"] += float(self._f[0]) * m.opt.timestep
            if self.phase not in rec["phases"]:
                rec["phases"].append(self.phase)
            if bad and rec["unexpected_steps"] == 1:
                rec["at_first_unexpected"] = {
                    "t": round(t, 4),
                    "phase": self.phase,
                    "vacuum_kpa": self.sim.p.round(2).tolist(),
                    "seal": self.sim.seal.tolist(),
                    "finger_opening": self.sim.sensors()["finger_opening"],
                }
        for b, name in self.parcel_bodies.items():
            self.vmin[name] = min(self.vmin[name], float(d.cvel[b][5]))
        if self.sim.step_count % 10 == 0:
            self.trace["t"].append(d.time)
            self.trace["qpos"].append(d.qpos.copy())
            self.trace["belt_travel"].append(self.sim.belt_travel.copy())
            self.trace["ctrl"].append(d.ctrl.copy())
            self.trace["vacuum_kpa"].append(self.sim.p.copy())

    def pose(self, name: str) -> tuple[np.ndarray, np.ndarray]:
        b = self.sim.data.body(name)
        return b.xpos.copy(), b.xmat.reshape(3, 3).copy()

    def rel(self, parcel: str, site: str) -> np.ndarray:
        """Parcel pose in a tool-site frame: position (m) and rotation vector (rad)."""
        p, R = self.pose(parcel)
        s = self.sim.data.site(site)
        Rs = s.xmat.reshape(3, 3)
        dR = Rs.T @ R
        rv = np.zeros(3)
        q = np.zeros(4)
        mujoco.mju_mat2Quat(q, dR.ravel())
        mujoco.mju_quat2Vel(rv, q, 1.0)
        return np.concatenate([Rs.T @ (p - s.xpos), rv])

    def frame(self, tag: str, cam: str = "closeup", size=(480, 640)) -> str:
        m, d2 = self.sim.model, self.d_render
        r = self.renderer if size == (480, 640) else mujoco.Renderer(m, *size)
        mujoco.mj_copyData(d2, m, self.sim.data)
        mujoco.mj_kinematics(m, d2)  # poses after the last step, on the private copy
        mujoco.mj_camlight(m, d2)
        r.update_scene(d2, cam)
        path = self.out / "frames" / f"{len(self.frames):02d}_{tag}_{cam}.png"
        Image.fromarray(r.render()).save(path)
        self.frames.append(path.name)
        return path.name

    def outlet_of(self, parcel: str) -> str | None:
        """Outlet whose plate or bin contains the parcel centre (truth)."""
        p, _ = self.pose(parcel)
        m, d = self.sim.model, self.sim.data
        for k in scene.OUTLETS:
            b = d.body(f"outlet_{k}")
            local = b.xmat.reshape(3, 3).T @ (p - b.xpos)
            if -scene.OUTLET_HALF[0] <= local[0] <= scene.OUTLET_HALF[0] + 0.52 and abs(local[1]) <= 0.175:
                if p[2] < scene.BELT_Z + 0.3:
                    return k
        del m
        return None

    def save(self, report: dict) -> dict:
        tr = {k: np.array(v) for k, v in self.trace.items()}
        np.savez_compressed(self.out / "traj.npz", **tr, dt=self.sim.model.opt.timestep)
        report["collisions"] = self.collisions
        report["contacts"] = [dict(pair=list(k), **v) for k, v in self.contacts.items()]
        report["frames"] = self.frames
        report["events"] = self.sim.events
        (self.out / "report.json").write_text(json.dumps(report, indent=1, default=_json))
        self.renderer.close()
        return report


def _json(o):
    if isinstance(o, np.ndarray | np.generic):
        return o.tolist()
    raise TypeError(type(o))


# --- scenarios -----------------------------------------------------------------------------------------------
def _parcel(name, size, mass, labels=(), x=-1.75, y=0.0, **kw) -> scene.Parcel:
    return scene.Parcel(name, size, mass, (x, y, scene.BELT_Z + size[2] / 2 + 1e-4), labels=list(labels), **kw)


def _start(name: str, parcels, **simkw) -> tuple[Sim, skills.Cell, Monitor, Scanner]:
    sim = Sim(parcels, **simkw)
    out = OUT / name
    out.mkdir(parents=True, exist_ok=True)
    for f in out.glob("frames/*.png"):
        f.unlink()
    mon = Monitor(sim, out)
    if RECORD:
        import shutil

        from recorder import Recorder

        pkg = HERE / "out" / "telemetry" / name
        shutil.rmtree(pkg, ignore_errors=True)
        meta = sim.meta()
        meta_args = {k: meta[k] for k in ("belts", "cameras", "model_xml", "asset_files", "seed_sha256", "clock")}
        rec = Recorder(sim.model, sim.data, str(pkg), **meta_args)
        sim.add_step_callback(rec.on_step, every=1)
        sim.add_event_sink(rec.sink)
        mon.recorder = rec
    return sim, skills.Cell(sim), mon, Scanner(sim, out)


def _finish(name, sim, mon, report, parcel, expect_outlet, t_wall) -> dict:
    sim.wait(3.0)  # take-away carries the parcel into the bin
    if getattr(mon, "recorder", None) is not None:
        report["telemetry"] = {"path": str(mon.recorder.out), "close": mon.recorder.close()}
    got = mon.outlet_of(parcel)
    mon.frame("final", "closeup")
    report.update(
        scenario=name,
        outlet_truth=got,
        expected_outlet=expect_outlet,
        success=bool(report.get("ok")) and got == expect_outlet and not mon.collisions,
        t_sim=sim.t,
        t_wall=time.perf_counter() - t_wall,
        min_vz=mon.vmin,
        dt=sim.model.opt.timestep,
        pose_source="sensor estimate; length from infeed encoder; route scripted (physical validation, not blind)",
    )
    return mon.save(report)


def sc_handover_220(name="handover_220", dt=scene.DT, offset_x=-0.025, **kw) -> dict:
    """220x160x80 mm, 1.0 kg: infeed, suction with 25 mm offset, bottom scan, handover across 80 mm, right places."""
    pid = "SA20481733"
    lab = [scene.Label("-z", label_png(pid), (0.08, 0.08))]
    sim, cell, mon, scan = _start(name, [_parcel("p", (0.22, 0.16, 0.08), 1.0, lab)], dt=dt, **kw)
    t0 = time.perf_counter()
    rep: dict = {"steps": []}
    est = infeed(sim, cell)
    rep["estimate"] = None if est is None else {"centre": est.centre, "size": est.size}
    mon.frame("at_stop", "top")
    phase(sim, "pick", CUPS)
    ok, why = cell.suction_pick(est, offset_x=offset_x)
    rep["steps"].append(["suction_pick", ok, why, sim.t])
    phase(sim, "carry_left", CUPS)
    if ok:
        rep["held_left"] = mon.rel("p", "left_tcp")
        ok = scan_bottom(sim, cell, scan, est, offset_x)
        outlet, why = scan.route()
        rep["steps"].append(["scan_bottom", ok, outlet, why, sim.t])
        ok = ok and outlet in ("C", "Q")  # right-arm outlets
    if ok:
        ok, off = handover(sim, cell, est, offset_x)
        rep["steps"].append(["handover", ok, sim.t])
        mon.frame("after_handover")
    if ok:
        r0 = mon.rel("p", "right_tcp")
        sim.wait(2.0)
        rep["slip_2s_hold"] = mon.rel("p", "right_tcp") - r0
        ok = place_right(sim, cell, est, off, outlet)
        rep["steps"].append(["place_right", ok, sim.t])
    rep["ok"] = ok
    return _finish(name, sim, mon, rep, "p", ROUTES[pid], t0)


def sc_big_350(name="big_350", **kw) -> dict:
    """350x250x200 mm, 2.5 kg: top suction, bottom scan, place. No handover (all edges > 140 mm)."""
    pid = "SA77310429"
    lab = [scene.Label("-z", label_png(pid), (0.08, 0.08))]
    sim, cell, mon, scan = _start(name, [_parcel("p", (0.35, 0.25, 0.20), 2.5, lab)], **kw)
    t0 = time.perf_counter()
    rep: dict = {"steps": []}
    est = infeed(sim, cell)
    phase(sim, "pick", CUPS)
    ok, why = cell.suction_pick(est)
    rep["steps"].append(["suction_pick", ok, why, sim.t])
    phase(sim, "carry_left", CUPS)
    if ok:
        ok = scan_bottom(sim, cell, scan, est, 0.0)
        outlet, why = scan.route()
        rep["steps"].append(["scan_bottom", ok, outlet, why, sim.t])
        ok2, off = handover(sim, cell, est, 0.0)  # must be rejected: height 200 mm > stroke
        rep["handover_attempt"] = ["rejected" if not ok2 else "accepted", sim.events[-1]["data"]]
    if ok:
        ok = place_left(sim, cell, est, 0.0, outlet)
        rep["steps"].append(["place_left", ok, sim.t])
    rep["ok"] = ok
    return _finish(name, sim, mon, rep, "p", ROUTES[pid], t0)


def sc_flip_300(name="flip_300", **kw) -> dict:
    """300x220x110 mm, 1.5 kg: suction, handover across 110 mm, right pitches 90 deg down, left re-sucks the former
    bottom face from the side, right releases, left pitches another 90 deg (former bottom up) and places."""
    pid = "SA51902866"
    lab = [scene.Label("-z", label_png(pid), (0.08, 0.08))]
    sim, cell, mon, scan = _start(name, [_parcel("p", (0.30, 0.22, 0.11), 1.5, lab)], **kw)
    t0 = time.perf_counter()
    rep: dict = {"steps": []}
    est = infeed(sim, cell)
    phase(sim, "pick", CUPS)
    ok, why = cell.suction_pick(est, offset_x=-0.025)
    rep["steps"].append(["suction_pick", ok, why, sim.t])
    phase(sim, "carry_left", CUPS)
    if ok:
        ok = scan_bottom(sim, cell, scan, est, -0.025)
        outlet, why = scan.route()
        rep["steps"].append(["scan_bottom", ok, outlet, why, sim.t])
    if ok:
        ok, off = handover(sim, cell, est, -0.025)
        rep["steps"].append(["handover", ok, sim.t])
    if ok:
        r0 = mon.rel("p", "right_tcp")
        ok = pitch_down(sim, cell)
        sim.wait(0.5)
        rep["pitch_rel_change"] = mon.rel("p", "right_tcp") - r0  # parcel slip in the gripper during the pitch
        rep["steps"].append(["pitch_down", ok, sim.t])
        mon.frame("after_pitch")
    if ok:
        ok, info = side_regrasp_flip(sim, cell, est, off, frame=mon.frame)
        rep["steps"].append(["side_regrasp_flip", ok, info, sim.t])
        rep["held_left_after_regrasp"] = mon.rel("p", "left_tcp")
        rep["parcel_up_axis_z"] = float(mon.pose("p")[1][2, 2])  # -1: former bottom is up
        if ok:
            ok = place_left(sim, cell, est, -0.025, outlet)
            rep["steps"].append(["place_left", ok, sim.t])
    rep["ok"] = ok
    return _finish(name, sim, mon, rep, "p", ROUTES[pid], t0)


SCENARIOS = {"handover_220": sc_handover_220, "big_350": sc_big_350, "flip_300": sc_flip_300}


def main(names: list[str]) -> int:
    global RECORD
    os.chdir(HERE)
    if "--record" in names:
        RECORD = True
        names = [n for n in names if n != "--record"]
    results = {}
    for n in names or list(SCENARIOS):
        r = SCENARIOS[n]()
        results[n] = {k: r[k] for k in ("success", "outlet_truth", "t_sim", "t_wall")}
        results[n]["collisions"] = len(r["collisions"])
        print(n, json.dumps(results[n], default=_json))
    return 0 if all(r["success"] for r in results.values()) else 1


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
