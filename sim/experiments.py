"""Physical experiments for SkyArm G1. Each scenario runs the continuous-clock simulation through scripted skills
(sensor-only controller) and writes out/experiments/<name>/report.json, frames/*.png and traj.npz.

Usage: .venv/bin/python experiments.py [--record] [scenario ...]    (no argument = all; see SCENARIOS)
  --record  also writes a self-contained telemetry package per scenario to out/telemetry/<name>_<git short hash>

The Monitor below reads ground truth for scoring and evidence only; it is never handed to Cell/skills.
Scripted runs use known parcel lengths from the infeed gauge and known routes: physical validation, not a blind test.
"""

import json
import os
import pathlib
import sys
import time

import ik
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
RELEASE_GAP_MAX = 0.010  # m, parcel bottom above the outlet plate at release
SUPPORT_MIN = 0.5  # s, continuous support on the target plate after release
SCAN_LATENCY = 0.25  # s, budget for one triggered frame (measured ~50 ms render + ~105 ms decode on this machine)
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
        if tuple(size) not in self.renderers:
            self.renderers[tuple(size)] = mujoco.Renderer(m, *size)
        r = self.renderers[tuple(size)]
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
        # physics keeps running for a fixed trigger-to-result latency, so runs stay bitwise reproducible; the measured
        # render and decode times are logged in the decode event
        self.sim.wait(SCAN_LATENCY)
        (self.out / "frames").mkdir(parents=True, exist_ok=True)
        Image.fromarray(rgb).save(self.out / "frames" / f"{fid}.png")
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


class Depth:
    """Aggregate manifold points once per physical step. Force is per point."""

    def __init__(self):
        self.peak_mm = self.peak_n = self.over_s = self.duration_s = 0.0
        self.last = self.last_over = -1

    def observe(self, step, dt, mm, force, vz):
        if step != self.last:
            self.duration_s += dt
            self.last = step
        if mm > 1 and step != self.last_over:
            self.over_s += dt
            self.last_over = step
        if mm > self.peak_mm:
            self.peak_mm = mm
            self.peak_t = (step - 1) * dt
            self.vz_at_peak = vz
            self.n_at_peak = force
        self.peak_n = max(self.peak_n, force)

    def fails(self, geom):
        return self.peak_mm > (0 if geom.startswith("right_finger_") else 1)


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
        self.depth = {}
        self.contacts: dict[tuple[str, str], dict] = {}
        self.phase, self.allow = "start", ()
        self.place: dict | None = None  # release evidence for the last place command (truth, evaluation only)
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
        if kind == "command" and f["data"].get("skill") == "place":
            name = next(iter(self.parcel_bodies.values()))
            p, R = self.pose(name)
            half = self.sim.model.geom_size[self.sim.model.geom(name).id]
            bottom = p[2] - float(np.abs(R[2]) @ half)
            self.place = {"outlet": f["data"]["outlet"], "t": t, "parcel": name,
                          "release_gap_m": bottom - scene.BELT_Z, "support_s": 0.0, "run_s": 0.0,
                          "min_vz_after_s": 0.0}  # fmt: skip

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
            else:
                env = n2 if p1 else n1
                k = env.split("_")[1] if env.startswith(("outlet_", "bin_")) else None
                if self.place and k is not None and k != self.place["outlet"]:
                    bad = True  # a released parcel touching another outlet's plate or bin
                elif self.phase.startswith(HELD) and (p1 and p2) is False and self._is_held(b1 if p1 else b2):
                    # the carried parcel may only meet the outlet it is placed on
                    bad = not (self.phase.startswith("place") and env.startswith("outlet_"))
            mujoco.mj_contactForce(m, d, i, self._f)
            if p1 or p2:
                other = n2 if p1 else n1
                stage = self.phase
                if other.startswith("bin_"):
                    stage = "downstream"
                elif self.place:
                    stage = "released"
                key_depth = (self.parcel_bodies[b1 if p1 else b2], other, stage)
                stat = self.depth.setdefault(key_depth, Depth())
                stat.observe(
                    self.sim.step_count,
                    m.opt.timestep,
                    -1000 * c.dist,
                    float(self._f[0]),
                    float(d.cvel[b1 if p1 else b2][5]),
                )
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
        pl = self.place
        if pl is not None:
            dt = m.opt.timestep
            pid = m.body(pl["parcel"]).id
            on_plate = any(
                {m.geom_bodyid[d.contact[i].geom1], m.geom_bodyid[d.contact[i].geom2]} >= {pid}
                and f"outlet_{pl['outlet']}" in (m.geom(d.contact[i].geom1).name, m.geom(d.contact[i].geom2).name)
                for i in range(d.ncon)
            )
            pl["run_s"] = pl["run_s"] + dt if on_plate else 0.0
            pl["support_s"] = max(pl["support_s"], pl["run_s"])
            if d.time - pl["t"] < 0.5:
                pl["min_vz_after_s"] = min(pl["min_vz_after_s"], float(d.cvel[pid][5]))
        if self.sim.step_count % 10 == 0:
            self.trace["t"].append(d.time)
            self.trace["qpos"].append(d.qpos.copy())
            self.trace["belt_travel"].append(self.sim.belt_travel.copy())
            self.trace["ctrl"].append(d.ctrl.copy())
            self.trace["vacuum_kpa"].append(self.sim.p.copy())

    def _is_held(self, body: int) -> bool:
        """Truth check for scoring: the parcel touches an engaged tool (cup rim or gripper pad) in this step."""
        m, d = self.sim.model, self.sim.data
        for i in range(d.ncon):
            c = d.contact[i]
            b1, b2 = m.geom_bodyid[c.geom1], m.geom_bodyid[c.geom2]
            if body in (b1, b2) and self.robot_body[b2 if b1 == body else b1]:
                return True
        return False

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
            if -scene.OUTLET_HALF[0] <= local[0] <= scene.OUTLET_HALF[0] + 0.52 and abs(local[1]) <= scene.BIN_HALF_Y:
                if p[2] < scene.BELT_Z + 0.3:
                    return k
        del m
        return None

    def save(self, report: dict) -> dict:
        tr = {k: np.array(v) for k, v in self.trace.items()}
        np.savez_compressed(self.out / "traj.npz", **tr, dt=self.sim.model.opt.timestep)
        report["collisions"] = self.collisions
        report["depth"] = [
            dict(parcel=p, geom=g, stage=h, failed=v.fails(g), **vars(v)) for (p, g, h), v in self.depth.items()
        ]
        report["contacts"] = [dict(pair=list(k), **v) for k, v in self.contacts.items()]
        report["frames"] = self.frames
        report["events"] = self.sim.events
        (self.out / "report.json").write_text(json.dumps(report, indent=1, default=_json))
        self.renderer.close()
        return report


def _loadavg():
    return os.getloadavg() if hasattr(os, "getloadavg") else None


def _json(o):
    if isinstance(o, np.ndarray | np.generic):
        return o.tolist()
    raise TypeError(type(o))


# --- scenarios -----------------------------------------------------------------------------------------------
def _parcel(name, size, mass, labels=(), x=-1.75, y=0.0, **kw) -> scene.Parcel:
    return scene.Parcel(name, size, mass, (x, y, scene.BELT_Z + size[2] / 2 + 1e-4), labels=list(labels), **kw)


def perturbation(trial):
    if not 0 <= trial < 10:
        raise ValueError("trial outside fixed denominator")
    return (-0.005 if trial < 5 else 0.005), np.deg2rad((trial % 5 - 2) * 0.5)


def rotation_deg(first, current):
    return float(np.degrees(np.arccos(np.clip((np.trace(first.T @ current) - 1) / 2, -1.0, 1.0))))


class Special:
    """Audit only. All readings refer to the same pre-integration contact pose."""

    def __init__(self, trial, m):
        self.trial = trial
        self.first = None
        self.angle = 0.0
        self.gap = float("inf")
        self.frames = 0
        self.steps = 0
        self.pads = {m.geom("right_pad_" + key).id for key in "ab"}
        self.box = m.geom("p").id
        self.fingers = [i for i in range(m.ngeom) if m.geom(i).name.startswith(("right_pad_", "right_finger_"))]
        self.cups = [i for i in range(m.ngeom) if m.geom(i).name.startswith(("left_cup", "left_manifold"))]

    def observe(self, m, d):
        self.steps += 1
        # Bounding spheres only cull pairs that provably cannot lower the running minimum.
        for finger in self.fingers:
            delta = d.geom_xpos[self.cups] - d.geom_xpos[finger]
            bound = np.linalg.norm(delta, axis=1) - m.geom_rbound[self.cups] - m.geom_rbound[finger]
            for i in np.flatnonzero(bound < self.gap):
                cup = self.cups[i]
                distance = mujoco.mj_geomDistance(m, d, finger, cup, 5.0, None)
                if distance < self.gap:
                    self.gap = distance
                    self.nearest = (self.steps - 1, m.geom(finger).name, m.geom(cup).name)
        touching = set()
        for ct in d.contact:
            if self.box in (ct.geom1, ct.geom2):
                touching.update((ct.geom1, ct.geom2))
        if not self.pads <= touching:
            return
        relative = d.site("right_tcp").xmat.reshape(3, 3).T @ d.body("p").xmat.reshape(3, 3)
        if self.first is None:
            self.first = relative
        self.frames += 1
        angle = rotation_deg(self.first, relative)
        if self.frames == 1 or angle > self.angle:
            self.angle = angle
            self.peak_step = self.steps - 1

    def finish(self, report, reads):
        y, yaw = perturbation(self.trial)
        kind = report["scenario"].split("_")[0]
        bottom = any(
            r["camera"] == "scan_bottom" and r["status"] == "ok" and (kind != "B7" or r["texts"] == ["SA77310429"])
            for r in reads
        )
        report["special"] = dict(
            trial=self.trial,
            y_mm=y * 1000,
            yaw_deg=np.degrees(yaw),
            kind=kind,
            bilateral_steps=self.frames,
            rotation_deg=self.angle if self.frames else None,
            peak_step=getattr(self, "peak_step", None),
            gap_mm=self.gap * 1000,
            nearest=self.nearest,
            bottom_read=bottom,
        )
        passed = {
            "B7": bottom and self.frames == 0 and "handover_attempt" not in report,
            "B8": self.frames > 1 and self.angle <= 3 and report.get("parcel_up_axis_z", 1) < 0,
            "B9": self.frames > 1 and self.gap >= 0.010,
        }
        report["success"] = bool(report["success"] and passed[kind])


def _start(name: str, parcels, **simkw) -> tuple[Sim, skills.Cell, Monitor, Scanner]:
    # Fixed, public perturbations of the initial placement, never the controller estimate.
    trial = simkw.pop("trial", None)
    if trial is not None:
        y, yaw = perturbation(trial)
        import dataclasses

        (parcel,) = parcels
        parcels = [dataclasses.replace(parcel, pos=(parcel.pos[0], y, parcel.pos[2]), yaw=yaw)]
    sim = Sim(parcels, **simkw)
    out = OUT / name
    out.mkdir(parents=True, exist_ok=True)
    for f in out.glob("frames/*.png"):
        f.unlink()
    mon = Monitor(sim, out)
    if trial is not None:
        mon.special = Special(trial, sim.model)
        sim.add_step_callback(mon.special.observe)
    if RECORD:
        import subprocess

        from recorder import Recorder

        rev = subprocess.run(["git", "rev-parse", "--short", "HEAD"], capture_output=True, text=True, cwd=HERE)
        pkg = HERE / "out" / "telemetry" / f"{name}_{rev.stdout.strip() or 'nogit'}"  # never overwrites a package
        meta = sim.meta()
        meta_args = {k: meta[k] for k in ("belts", "cameras", "model_xml", "asset_files", "seed_sha256", "clock")}
        rec = Recorder(sim.model, sim.data, str(pkg), **meta_args)
        sim.add_step_callback(rec.on_step, every=1)
        sim.add_event_sink(rec.sink)
        mon.recorder = rec
    mon.scanner = Scanner(sim, out)
    return sim, skills.Cell(sim), mon, mon.scanner


def _finish(name, sim, mon, report, parcel, expect_outlet, t_wall) -> dict:
    report.setdefault("placed_pose", {"pos": mon.pose(parcel)[0].copy()})
    sim.wait(3.0)  # take-away carries the parcel into the bin
    if getattr(mon, "recorder", None) is not None:
        report["telemetry"] = {"path": str(mon.recorder.out), "close": mon.recorder.close()}
    got = mon.outlet_of(parcel)
    mon.frame("final", "closeup")
    report.update(
        scenario=name,
        outlet_truth=got,
        expected_outlet=expect_outlet,
        drops=[e for e in sim.events if e["kind"] == "drop"],
        release=mon.place,
    )
    rel = mon.place or {}
    report["success"] = (
        bool(report.get("ok"))
        and got == expect_outlet
        and not any(v.fails(g) for (_, g, _), v in mon.depth.items())
        and not mon.collisions
        and not report["drops"]
        and rel.get("release_gap_m", 1.0) <= RELEASE_GAP_MAX
        and rel.get("support_s", 0.0) >= SUPPORT_MIN
    )
    report.update(
        t_sim=sim.t,
        t_wall=time.perf_counter() - t_wall,
        min_vz=mon.vmin,
        dt=sim.model.opt.timestep,
        pose_source="sensor estimate (infeed gauge, stop and gap rangefinders); route from decoded label; scripted "
        "skills with known parcel classes: physical validation, not a blind test",
    )
    if hasattr(mon, "special"):
        mon.special.finish(report, mon.scanner.reads)
    for renderer in mon.scanner.renderers.values():
        renderer.close()
    return mon.save(report)


def coverage_angles(length):
    # At 399 mm working distance the bottom image is only 364 mm high.
    # Reserve 20 mm each side for uncertain centering, yaw and tilt.
    return (90, -90, 0, 180) if length > 0.324 else (0, 90, -90, 180)


def covered_scan(sim, cell, scan, est, offset):
    """Retry unread views from the other orthogonal poses, returning to the handover orientation."""
    moved = False
    for angle in coverage_angles(est.size[0]):
        if sim.estop or not sim.holding["left"]:
            return False
        if not scan_bottom(sim, cell, scan, est, offset, yaw=np.deg2rad(angle)):
            continue
        moved = True
        if any(r["status"] == "ok" for r in scan.reads[-2:]):
            return angle == 0 or scan_bottom(sim, cell, None, est, offset)
    return moved and sim.holding["left"] and not sim.estop and scan_bottom(sim, cell, None, est, offset)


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
    if est is None:
        return _finish(name, sim, mon, dict(ok=False, why="infeed_timeout"), "p", ROUTES[pid], t0)
    scan.frame("before_pick", "scan_top", scene.CAMERA_RES["scan_top"][::-1])
    phase(sim, "pick", CUPS)
    ok, why = cell.suction_pick(est, offset_x=offset_x)
    rep["steps"].append(["suction_pick", ok, why, sim.t])
    if ok:
        phase(sim, "carry_left", CUPS)
    if ok:
        rep["held_left"] = mon.rel("p", "left_tcp")
        ok = covered_scan(sim, cell, scan, est, offset_x)
        outlet, why = scan.route()
        rep["steps"].append(["scan_bottom", ok, outlet, why, sim.t])
        ok = ok and outlet in scene.RIGHT_OUTLETS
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
        p, R = mon.pose("p")
        rep["placed_pose"] = {"pos": p, "up_z": float(R[2, 2])}  # right after release, before take-away
    rep["ok"] = ok
    return _finish(name, sim, mon, rep, "p", ROUTES[pid], t0)


def sc_offset_scan_a(name="offset_scan_a") -> dict:
    """Reproduce fixed_a item 2's wound wrist at scan zero, then rotate and place without resetting."""
    parcel = _parcel("p", (0.325, 0.194, 0.133), 1.006, friction=0.577)
    sim, cell, mon, _ = _start(name, [parcel])
    t0 = time.perf_counter()
    est = infeed(sim, cell)
    off = 0.04223310258288633
    phase(sim, "pick", CUPS)
    ok, why = cell.suction_pick(est, off)
    phase(sim, "carry_left", CUPS)
    # Commanded joints from fixed_a telemetry row 26100. Reach them under load via the normal swept planner.
    q = np.array([1.51572916, -2.02715015, 1.4963108, -1.03997275, -1.57079241, -4.76745789])
    ok = ok and cell.move_j("left", *cell.ik["left"].fk(q), seed=q)
    sim.wait(0.3)
    start = sim.data.ctrl[sim.arm_act["left"]].copy()
    ok = ok and np.allclose(start, q, atol=1e-5)
    rotated = ok and scan_bottom(sim, cell, None, est, off, yaw=np.pi / 2)
    placed = rotated and place_left(sim, cell, est, off, "A")
    rep = dict(ok=placed, pick=why, scan_start=start, rotated=rotated)
    return _finish(name, sim, mon, rep, "p", "A", t0)


def sc_big_350(name="big_350", **kw) -> dict:
    """350x250x200 mm, 2.5 kg: top suction, bottom scan, place. No handover (all edges > 140 mm)."""
    pid = "SA77310429"
    lab = [scene.Label("-z", label_png(pid), (0.08, 0.08))]
    sim, cell, mon, scan = _start(name, [_parcel("p", (0.35, 0.25, 0.20), 2.5, lab)], **kw)
    t0 = time.perf_counter()
    rep: dict = {"steps": []}
    est = infeed(sim, cell)
    if est is None:
        return _finish(name, sim, mon, dict(ok=False, why="infeed_timeout"), "p", ROUTES[pid], t0)
    scan.frame("before_pick", "scan_top", scene.CAMERA_RES["scan_top"][::-1])
    phase(sim, "pick", CUPS)
    ok, why = cell.suction_pick(est)
    rep["steps"].append(["suction_pick", ok, why, sim.t])
    if ok:
        phase(sim, "carry_left", CUPS)
    if ok:
        ok = covered_scan(sim, cell, scan, est, 0.0)
        outlet, why = scan.route()
        rep["steps"].append(["scan_bottom", ok, outlet, why, sim.t])
        if "trial" not in kw:
            ok2, _ = handover(sim, cell, est, 0.0)  # standalone negative: height exceeds stroke
            rep["handover_attempt"] = ["rejected" if not ok2 else "accepted", sim.events[-1]["data"]]
    if ok:
        ok = place_left(sim, cell, est, 0.0, outlet)
        rep["steps"].append(["place_left", ok, sim.t])
    rep["ok"] = ok
    return _finish(name, sim, mon, rep, "p", ROUTES[pid], t0)


def sc_flip_210(name="flip_210"):
    """Cockpit short-box path with the exposed-face offset and no controller fallback."""
    pid = "SA77310429"
    lab = [scene.Label("+z", label_png(pid, "qr"), (0.08, 0.08))]
    parcel = _parcel("p", (0.21, 0.17, 0.09), 1.0, lab, x=-0.85)
    sim, cell, mon, scan = _start(name, [parcel])
    t0 = time.perf_counter()
    est = infeed(sim, cell)
    offset = -0.024
    rep = {"steps": []}
    ok = _carry_left(sim, cell, est, offset)
    if ok:
        ok, off = handover(sim, cell, est, offset)
    if ok:
        ok = pitch_down(sim, cell, rise=0.01)
        sim.wait(0.5)
    if ok:
        shift = max(0.0, 0.13 - est.size[0] / 2)
        ok, info = side_regrasp_flip(sim, cell, est, off + [0, 0, shift])
        rep["steps"].append([info, sim.t, sim.p.copy()])
    if ok:
        ok = scan_bottom(sim, cell, scan, est, -shift)
        outlet, why = scan.route()
        rep["steps"].append([outlet, why])
        ok = ok and outlet == ROUTES[pid] and place_left(sim, cell, est, -shift, outlet)
    rep["ok"] = ok
    return _finish(name, sim, mon, rep, "p", ROUTES[pid], t0)


def sc_offset_blank_q(name="offset_blank_q"):
    """A four-view no-read beyond the safe gripper stroke must stay supported by suction."""
    lab = [scene.Label("+x", label_png(None), (0.08, 0.08), (0.0414, 0.0042))]
    parcel = _parcel("p", (0.325, 0.194, 0.133), 1.006, lab, x=-1.1705, friction=0.577, yaw=-0.0021)
    sim, cell, mon, scan = _start(name, [parcel])
    t0 = time.perf_counter()
    est = infeed(sim, cell)
    offset = 0.04223310258288633
    ok = _carry_left(sim, cell, est, offset)
    for deg in (0, 90, 180, -90):
        ok = ok and scan_bottom(sim, cell, scan, est, offset, yaw=np.deg2rad(deg))
    outlet, why = scan.route()
    ok = ok and outlet == "Q" and place_left(sim, cell, est, offset, outlet)
    return _finish(name, sim, mon, dict(ok=ok, why=why), "p", "Q", t0)


def sc_flip_300(name="flip_300", extra_tail=0.0, **kw) -> dict:
    """300x220x110 mm, 1.5 kg: suction, handover across 110 mm, right pitches 90 deg down, left re-sucks the former
    bottom face from the side, right releases, left pitches another 90 deg (former bottom up) and places."""
    pid = "SA51902866"
    lab = [scene.Label("-z", label_png(pid), (0.08, 0.08))]
    sim, cell, mon, scan = _start(name, [_parcel("p", (0.30, 0.22, 0.11), 1.5, lab)], **kw)
    t0 = time.perf_counter()
    rep: dict = {"steps": []}
    est = infeed(sim, cell)
    if est is None:
        return _finish(name, sim, mon, dict(ok=False, why="infeed_timeout"), "p", ROUTES[pid], t0)
    scan.frame("before_pick", "scan_top", scene.CAMERA_RES["scan_top"][::-1])
    phase(sim, "pick", CUPS)
    ok, why = cell.suction_pick(est, offset_x=-0.025)
    rep["steps"].append(["suction_pick", ok, why, sim.t])
    if ok:
        phase(sim, "carry_left", CUPS)
    if ok:
        ok = covered_scan(sim, cell, scan, est, -0.025)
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
            ok = place_left(sim, cell, est, 0.0, outlet)
            rep["steps"].append(["place_left", ok, sim.t])
    rep["ok"] = ok
    if extra_tail:
        sim.wait(extra_tail)
    return _finish(name, sim, mon, rep, "p", ROUTES[pid], t0)


# --- negative examples: each must fail in the stated way, and the failure must be visible in sensors/events -----
def _neg(name, size=(0.22, 0.16, 0.08), mass=1.0, parcels=(), friction=0.6, x=-1.75, **simkw):
    pid = "SA20481733"
    lab = [scene.Label("-z", label_png(pid), (0.08, 0.08))]
    sim, cell, mon, scan = _start(name, [_parcel("p", size, mass, lab, friction=friction, x=x), *parcels], **simkw)
    est = infeed(sim, cell)
    return sim, cell, mon, scan, est, {"steps": [], "estimate": {"centre": est.centre, "size": est.size}}


def _neg_finish(name, sim, mon, rep, expect: str, observed: bool) -> dict:
    sim.wait(1.5)
    p, R = mon.pose("p")
    rep.update(
        scenario=name,
        negative=True,
        expect=expect,
        observed=bool(observed),
        success=bool(observed),  # a negative passes when the expected failure happened and was detected
        parcel_final={"pos": p, "up_z": float(R[2, 2])},
        drops=[e for e in sim.events if e["kind"] == "drop"],
        t_sim=sim.t,
        dt=sim.model.opt.timestep,
        min_vz=mon.vmin,
    )
    mon.frame("final", "closeup")
    return mon.save(rep)


def _carry_left(sim, cell, est, offset_x=-0.025) -> bool:
    phase(sim, "pick", CUPS)
    ok, why = cell.suction_pick(est, offset_x=offset_x)
    if ok:
        phase(sim, "carry_left", CUPS)
    return ok


def sc_neg_no_force(name="neg_no_force") -> dict:
    """Gripper force limit 3 N: the handover closes but cannot hold 1 kg; the drop watch must fire."""
    sim, cell, mon, scan, est, rep = _neg(name, grip_force=3.0)
    ok = _carry_left(sim, cell, est) and handover(sim, cell, est, -0.025)[0]
    sim.wait(1.0)
    drop = any(e["kind"] == "drop" and e["arm"] == "right" for e in sim.events)
    fell = mon.pose("p")[0][2] < scene.BELT_Z + 0.2
    rep["steps"].append(["handover_reported_ok", ok])
    return _neg_finish(
        name, sim, mon, rep, "parcel slips out of a 3 N grip; drop event from finger opening", drop and fell
    )


def sc_neg_frictionless(name="neg_frictionless") -> dict:
    """Parcel friction 0 (declared at build time; fricmix=min makes every contact frictionless). Part 1: the belt
    cannot convey it. Part 2: the parcel starts against the end stop (length and height from the manifest, not the
    gauge); suction holds it by normal force, but after the handover the gripper cannot, so it falls."""
    sim1 = Sim([_parcel("p", (0.22, 0.16, 0.08), 1.0, (), friction=0.0)])
    x0 = sim1.data.body("p").xpos[0]  # evaluation only
    sim1.wait(6.0)
    belt_moved = float(sim1.data.body("p").xpos[0] - x0)
    L, W, h = 0.22, 0.16, 0.08
    p = _parcel("p", (L, W, h), 1.0, [scene.Label("-z", label_png("SA20481733"), (0.08, 0.08))], friction=0.0,
                x=scene.STOP_X - L / 2 - 0.001)  # fmt: skip
    sim, cell, mon, scan = _start(name, [p])
    sim.wait(0.5)
    est = cell.estimate_at_stop(L, h)
    rep: dict = {"steps": [], "belt_moved_m_in_6s": belt_moved, "estimate": {"centre": est.centre, "size": est.size}}
    ok = _carry_left(sim, cell, est) and handover(sim, cell, est, -0.025)[0]
    sim.wait(1.0)
    fell = mon.pose("p")[0][2] < scene.BELT_Z + 0.2
    rep["steps"].append(["handover_reported_ok", ok])
    rep["contact_friction_seen"] = sorted({round(float(c.friction[0]), 3) for c in sim.data.contact[: sim.data.ncon]})
    drop = any(e["kind"] == "drop" for e in sim.events)
    rep["parcel_slid_m"] = float(np.linalg.norm(mon.pose("p")[0][:2] - est.centre[:2]))
    expect = "belt cannot convey it, and no grasp holds it (the cups push it away or the grip lets it fall)"
    return _neg_finish(name, sim, mon, rep, expect, abs(belt_moved) < 0.01 and (not ok or (fell and drop)))


def sc_neg_offset(name="neg_offset") -> dict:
    """Suction 90 mm off centre: two cups overhang the 220 mm edge, cannot seal, pick must be refused."""
    sim, cell, mon, scan, est, rep = _neg(name)
    phase(sim, "pick", CUPS)
    ok, why = cell.suction_pick(est, offset_x=-0.09)  # towards -x: +x would be refused next to the end stop
    rep["steps"].append(["suction_pick", ok, why])
    rep["seal_at_refusal"] = [e["data"] for e in sim.events if e["kind"] == "vacuum" and "seal" in e["data"]]
    on_belt = mon.pose("p")[0][2] < scene.BELT_Z + 0.06
    return _neg_finish(name, sim, mon, rep, "edge cups leak: no_seal, parcel left on the belt", (not ok) and on_belt)


def _carry_and(name, action, wait=3.0, **simkw):
    sim, cell, mon, scan, est, rep = _neg(name, **simkw)
    ok = _carry_left(sim, cell, est)
    pos, R = skills.left_target(est, -0.025, [scene.SCAN[0], scene.SCAN[1], scene.BELT_Z + 0.45], 0.0)
    cell.move_j("left", pos, R, wait=False)
    sim.wait(0.6)  # mid-motion
    t_act = sim.t
    info = action(sim)
    sim.wait(wait)
    drops = [e for e in sim.events if e["kind"] == "drop"]
    rep["steps"].append(["carry", ok, t_act, info])
    rep["drop_latency_s"] = (drops[0]["t_sim"] - t_act) if drops else None
    return sim, mon, rep, drops


def sc_neg_leak(name="neg_leak") -> dict:
    """All four cups start leaking (60/s) in mid-carry: the vacuum settles near 5 kPa, below the lip limit, so every
    cup loses its force (ADR 0001 5.4); the parcel falls and the wrist load drop raises a drop event."""

    def act(sim):
        sim.leak_extra = 60.0
        return {"leak_extra_per_s": 60.0}

    sim, mon, rep, drops = _carry_and(name, act)
    fell = mon.pose("p")[0][2] < scene.BELT_Z + 0.25
    return _neg_finish(name, sim, mon, rep, "leak: vacuum collapse, drop event, parcel falls", bool(drops) and fell)


def sc_neg_leak_partial(name="neg_leak_partial") -> dict:
    """Partial leak (2/s on all cups): vacuum settles near 42 kPa, below the 44 kPa switch but above the lip limit.
    Expect a low-vacuum alarm and no drop: an alarm is not a drop."""

    def act(sim):
        sim.leak_extra = 2.0
        return {"leak_extra_per_s": 2.0}

    sim, mon, rep, drops = _carry_and(name, act)
    alarms = [e for e in sim.events if e["kind"] == "vacuum" and e["data"].get("alarm")]
    rep["alarms"] = alarms
    held = mon.pose("p")[0][2] > scene.BELT_Z + 0.25
    return _neg_finish(
        name, sim, mon, rep, "low-vacuum alarm, parcel still held, no drop", bool(alarms) and held and not drops
    )


def sc_neg_valve_off(name="neg_valve_off") -> dict:
    """Valves commanded off (blow-off) in mid-carry: immediate release and fall (break-vacuum negative)."""

    def act(sim):
        sim.valve[:] = False
        return {"valve": "off"}

    sim, mon, rep, drops = _carry_and(name, act)
    fell = mon.pose("p")[0][2] < scene.BELT_Z + 0.25
    return _neg_finish(name, sim, mon, rep, "vacuum broken mid-air: drop event, parcel falls", bool(drops) and fell)


def sc_neg_estop(name="neg_estop") -> dict:
    """E-stop in mid-carry with air kept: arms hold, belts stop, parcel stays on the cups."""
    track = {}

    def act(sim):
        track["tcp0"] = sim.data.site("left_tcp").xpos.copy()  # evaluation only
        sim.trigger_estop(cut_air=False)
        return {"estop": True, "cut_air": False}

    sim, mon, rep, drops = _carry_and(name, act, wait=5.0)
    rep["tcp_drift_after_stop_m"] = float(np.linalg.norm(sim.data.site("left_tcp").xpos - track["tcp0"]))
    rep["belt_speed_after"] = sim.sensors()["belt_speed"]
    rep["vacuum_after"] = sim.p.round(2).tolist()
    rel = mon.rel("p", "left_tcp")
    held = abs(rel[2] - 0.04) < 0.01 and np.linalg.norm(rel[:2]) < 0.05  # still on the cups (h/2 below the TCP)
    rep["parcel_in_tcp_frame"] = rel
    return _neg_finish(name, sim, mon, rep, "arms hold, belts stopped, parcel retained", held and not drops)


def sc_neg_estop_air(name="neg_estop_air") -> dict:
    """E-stop with the air supply cut: sealed cups decay at the natural leak rate; report how long the parcel stays."""

    def act(sim):
        sim.trigger_estop(cut_air=True)
        sim.leak_extra = 2.0  # assumed hose/valve leak once the supply is gone
        return {"estop": True, "cut_air": True, "leak_extra_per_s": 2.0}

    sim, mon, rep, drops = _carry_and(name, act, wait=6.0)
    rep["vacuum_after"] = sim.p.round(2).tolist()
    return _neg_finish(name, sim, mon, rep, "air cut: vacuum decays, drop after a measurable hold time", bool(drops))


def sc_neg_sweep_hit(name="neg_sweep_hit") -> dict:
    """Non-pick contact: after placing parcel p on D, the left arm (valves off) is commanded 30 mm down into the second
    parcel q, which has meanwhile reached the end stop. The monitor must flag it with phase, vacuum and seal at first
    contact and record q's displacement and support contacts."""
    q = _parcel("q", (0.22, 0.16, 0.08), 1.0, (), x=-1.80)  # second in line, behind p
    sim, cell, mon, scan, est, rep = _neg(name, parcels=(q,), x=-1.40)
    ok = _carry_left(sim, cell, est) and place_left(sim, cell, est, -0.025, "D")
    est_q = infeed(sim, cell)  # q has moved up to the end stop; its estimate comes from the sensors as usual
    q0 = mon.pose("q")[0]
    phase(sim, "retreat")
    c = est_q.centre
    cell.move_j("left", [c[0], c[1], 1.05], ik.down(0))
    cell.move_l("left", [c[0], c[1], c[2] + 0.01], ik.down(0), speed=0.15)  # faulty command: 30 mm into q
    cell.move_l("left", [c[0], c[1], 1.05], ik.down(0))
    hits = [c for c in mon.collisions if any(k.startswith("q:") for k in c["pair"])]
    rep["steps"].append(["place_then_sweep", ok])
    rep["q_displacement_m"] = mon.pose("q")[0] - q0
    rep["q_support"] = [c for c in mon.contacts.values() if False]
    rep["q_contacts"] = [dict(pair=list(k), **v) for k, v in mon.contacts.items() if any(n.startswith("q:") for n in k)]
    return _neg_finish(name, sim, mon, rep, "unexpected cup/q contact flagged in phase retreat", bool(hits))


def sc_neg_centered_handover(name="neg_centered_handover") -> dict:
    """B15: suction centred on 220x160x80; the 55 mm finger insertion would hit the cups, handover must refuse."""
    sim, cell, mon, scan, est, rep = _neg(name)
    _carry_left(sim, cell, est, offset_x=0.0)
    ok, _ = handover(sim, cell, est, 0.0)
    rej = [e["data"] for e in sim.events if e["kind"] == "command" and "rejected" in e["data"]]
    rep["steps"].append(["handover", ok, rej])
    return _neg_finish(name, sim, mon, rep, "planner rejects: finger-cup clearance < 10 mm", (not ok) and bool(rej))


def sc_contact_matrix(name="contact_matrix"):
    """All three physical paths must pass at each supported timestep."""
    rows = {}
    for scenario in (sc_flip_300, sc_handover_220, sc_big_350):
        reference = None
        for ms in (0.5, 1, 2):
            key = f"{scenario.__name__[3:]}_{ms}ms"
            r = scenario(name=key, dt=ms / 1000)
            pos = np.asarray(r["placed_pose"]["pos"])
            if reference is None:
                reference = pos
            dev = float(np.linalg.norm(pos - reference) * 1000)
            rows[key] = dict(
                success=r["success"] and dev <= 5,
                dev_mm=dev,
                max_mm=max((v["peak_mm"] for v in r["depth"]), default=None),
                release=r["release"],
            )
            print(key, rows[key], flush=True)
    rep = dict(success=all(v["success"] for v in rows.values()), runs=rows)
    (OUT / name).mkdir(exist_ok=True)
    (OUT / name / "report.json").write_text(json.dumps(rep, indent=1, default=_json))
    return rep


def sc_step_sensitivity(name="step_sensitivity") -> dict:
    """handover_220 at dt = 0.5, 1, 2, 4 ms: outcome and placed pose must agree."""
    out = {}
    for dt in (0.0005, 0.001, 0.002, 0.004):
        r = sc_handover_220(name=f"handover_220_dt{dt * 1e3:g}ms", dt=dt)
        out[f"{dt * 1e3:g}ms"] = {k: r.get(k) for k in ("success", "outlet_truth", "t_sim", "t_wall", "placed_pose")}
        out[f"{dt * 1e3:g}ms"]["collisions"] = len(r["collisions"])
    ref = np.array(out["0.5ms"]["placed_pose"]["pos"])
    for v in out.values():
        v["placed_dev_from_0.5ms_mm"] = float(np.linalg.norm(np.array(v["placed_pose"]["pos"]) - ref) * 1e3)
    agree = all(v["success"] for v in out.values()) and max(v["placed_dev_from_0.5ms_mm"] for v in out.values()) <= 5
    rep = {"scenario": name, "runs": out, "success": agree, "criterion": "all succeed, placed pose within 5 mm"}
    (OUT / name).mkdir(parents=True, exist_ok=True)
    (OUT / name / "report.json").write_text(json.dumps(rep, indent=1, default=_json))
    return {**rep, "outlet_truth": None, "t_sim": None, "t_wall": None, "collisions": []}


def sc_perf(name="perf", seconds=60.0) -> dict:
    """Continuous clock load: 60 s with three parcels accumulating, top camera 1920x1440 at 15 Hz and both wrist
    cameras 640x480 at 10 Hz rendered on a private copy. Reports real-time factor and machine load."""
    ps = [_parcel(f"p{i}", (0.22, 0.16, 0.08), 1.0, (), x=-1.85 + 0.45 * i) for i in range(3)]
    sim = Sim(ps)
    d2 = mujoco.MjData(sim.model)
    r_top = mujoco.Renderer(sim.model, 1440, 1920)
    r_wr = mujoco.Renderer(sim.model, 480, 640)
    frames = 0

    def render(cam, r):
        mujoco.mj_copyData(d2, sim.model, sim.data)
        mujoco.mj_kinematics(sim.model, d2)
        mujoco.mj_camlight(sim.model, d2)
        r.update_scene(d2, cam)
        r.render()

    res = {}
    for label, with_render in (("physics_only", False), ("physics_render", True)):
        sim = Sim(ps)
        load0 = _loadavg()
        t0 = time.perf_counter()
        n = int(seconds / sim.model.opt.timestep)
        for k in range(n):
            sim.step()
            if with_render and k % 33 == 0:  # ~15 Hz at 2 ms
                render("top", r_top)
                frames += 1
            if with_render and k % 50 == 0:  # 10 Hz
                render("left_wrist", r_wr)
                render("right_wrist", r_wr)
                frames += 2
        wall = time.perf_counter() - t0
        res[label] = {"t_sim": sim.t, "t_wall": wall, "rtf": sim.t / wall, "loadavg_before": load0,
                      "loadavg_after": _loadavg()}  # fmt: skip
    rep = {"scenario": name, "cpu_count": os.cpu_count(), "results": res, "frames_rendered": frames,
           "note": "no wall-clock pacing; rtf > 1 means the cell can run continuously in real time on this load",
           "success": res["physics_render"]["rtf"] >= 1.0}  # fmt: skip
    (OUT / name).mkdir(parents=True, exist_ok=True)
    (OUT / name / "report.json").write_text(json.dumps(rep, indent=1, default=_json))
    return {**rep, "outlet_truth": None, "t_sim": None, "t_wall": None, "collisions": []}


def sc_continuous_head(name="continuous_head"):
    """CPU-only physical test. Load 30 equal boxes once and observe the first transfer and next stop."""
    sizes = [(0.185, 0.102, 0.064)] * 30
    xyz = scene.line_positions(sizes, [0.0] * 30)
    ps = [
        scene.Parcel(f"p{i}", size, 0.732, pos, friction=0.258)
        for i, (size, pos) in enumerate(zip(sizes, xyz, strict=True))
    ]
    sim = Sim(ps, line="continuous30_v1", support=True)
    cell = skills.Cell(sim)
    loads = []
    depths = []
    wrench = np.zeros(6)
    first = sim.model.geom("p0").id
    receiver = {sim.outlet_ids["Q"], *sim.lanes["Q"]}

    def observe(m, d):
        load = peak = 0.0
        for i, contact in enumerate(d.contact):
            if first not in (contact.geom1, contact.geom2):
                continue
            peak = max(peak, -contact.dist * 1000)
            if contact.geom1 in receiver or contact.geom2 in receiver:
                mujoco.mj_contactForce(m, d, i, wrench)
                load += abs(contact.frame[2]) * wrench[0]
        loads.append(load / (0.732 * 9.81))
        depths.append(peak)

    sim.add_step_callback(observe)
    est = infeed(sim, cell)
    ok = est is not None and cell.suction_pick(est) == (True, "held")
    ok = ok and place_left(sim, cell, est, 0.0, "Q")
    sim.wait(5.0)
    a = np.array(loads)
    hit = int(np.argmax(a > 0))
    obs = sim.sensors()
    stable = min(a[-250:]) >= 0.95 and max(a[-250:]) <= 1.05
    ok = (
        ok
        and not sim.estop
        and not obs["gauge_fault"]
        and len(sim.lengths) == 1
        and not any(e["kind"] == "drop" for e in sim.events)
        and all(obs["outlet_stopped"].values())
        and 0.56 <= obs["outlet_travel"]["Q"] <= 0.57
        and max(depths) <= 1
        and stable
        and (a[hit + 100 :] >= 0.5).all()
    )
    return dict(
        name=name,
        success=bool(ok),
        t_sim=sim.t,
        observed=dict(
            first_s=hit * scene.DT,
            peak_s=int(a.argmax()) * scene.DT,
            peak_mg=float(a.max()),
            peak_mm=max(depths),
            min_after_200ms_mg=float(min(a[hit + 100 :], default=0.0)),
            outlet_travel=obs["outlet_travel"],
        ),
    )


def sc_grip_boundary(name="grip_boundary"):
    """An intervening request between the solver and recorder must not rewrite the completed step."""
    sim = Sim([])
    recorded = []
    sim.add_step_callback(lambda m, d: sim.grip(0.0))
    sim.add_step_callback(lambda m, d: recorded.append(float(d.ctrl[m.actuator("right_grip").id])))
    sim.step(2)
    return dict(name=name, success=recorded == [scene.FINGER_STROKE, 0.0], recorded=recorded)


SCENARIOS = {
    "continuous_head": sc_continuous_head,
    "grip_boundary": sc_grip_boundary,
    "offset_scan_a": sc_offset_scan_a,
    "handover_220": sc_handover_220,
    "big_350": sc_big_350,
    "flip_300": sc_flip_300,
    "flip_210": sc_flip_210,
    "offset_blank_q": sc_offset_blank_q,
    "flip_300_rest": lambda: sc_flip_300("flip_300_rest", extra_tail=5.0),
    "neg_no_force": sc_neg_no_force,
    "neg_frictionless": sc_neg_frictionless,
    "neg_offset": sc_neg_offset,
    "neg_leak": sc_neg_leak,
    "neg_leak_partial": sc_neg_leak_partial,
    "neg_valve_off": sc_neg_valve_off,
    "neg_estop": sc_neg_estop,
    "neg_estop_air": sc_neg_estop_air,
    "neg_sweep_hit": sc_neg_sweep_hit,
    "neg_centered_handover": sc_neg_centered_handover,
    "contact_matrix": sc_contact_matrix,
    "step_sensitivity": sc_step_sensitivity,
    "perf": sc_perf,
}


def series(kind, tag):
    scenarios = {"B7": sc_big_350, "B8": sc_flip_300, "B9": sc_handover_220}
    if kind not in scenarios or not tag.isalnum():
        raise ValueError("expected B7, B8 or B9 and a new alphanumeric run tag")
    root = OUT / f"{kind}_{tag}"
    root.mkdir(parents=True, exist_ok=False)
    rows = []
    for trial in range(10):
        name = f"{kind}_{tag}_{trial:02d}"
        result = scenarios[kind](name=name, trial=trial)
        rows.append(dict(name=name, success=result["success"], **result["special"]))
        passed = sum(r["success"] for r in rows)
        summary = dict(
            denominator=10, completed=len(rows), passed=passed, success=len(rows) == 10 and passed >= 9, rows=rows
        )
        (root / "summary.json").write_text(json.dumps(summary, default=_json, indent=2))
        print(json.dumps(rows[-1], default=_json), flush=True)
    return int(not summary["success"])


def main(names: list[str]) -> int:
    global RECORD
    os.chdir(HERE)
    if "--record" in names:
        RECORD = True
        names = [n for n in names if n != "--record"]
    if names[:1] == ["--series"]:
        return series(*names[1:])
    results = {}
    for n in names or list(SCENARIOS):
        r = SCENARIOS[n]()
        results[n] = {k: r.get(k) for k in ("success", "outlet_truth", "observed", "expect", "t_sim", "t_wall")}
        results[n]["collisions"] = len(r.get("collisions", []))
        print(n, json.dumps(results[n], default=_json))
    return 0 if all(r["success"] for r in results.values()) else 1


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
