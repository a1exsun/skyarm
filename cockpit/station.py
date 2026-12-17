"""Station bridge: the only cockpit module that holds the Sim (plant role).

Threads
  physics  steps the Sim continuously, paced to the wall clock (t0 + step*dt).
  skills   executes one command at a time, waiting for physics steps during motion and sensor checks.
  render   10 Hz: copies the state at a step boundary (mj_copyData into a private MjData, then mj_kinematics and
           mj_camlight there, never on the live d), renders the top view (plus depth for point picking) and the
           selected view as JPEG; renders triggered scan frames at full scanner resolution.
  decode   pixels of scan frames -> perception.decoder.decode; results are tagged with the item they were shot for.

The gateway (server.py, policy role) only sees observe(), frame() and submit(). Truth never leaves this module: the
observation is checked against protocol.OBS before it is returned.
Known in-process bypass: server code could still reach this object through submit.__self__; the browser and the
out-of-process baseline cannot (they only see HTTP). See README.md.

Usage: sim/.venv/bin/python cockpit/station.py --station-input FILE --routes FILE [--port 8790] [--source unverified]
"""

import argparse
import collections
import concurrent.futures
import hashlib
import io
import json
import multiprocessing
import os
import pathlib
import queue
import subprocess
import sys
import threading
import time

import numpy as np

ROOT = pathlib.Path(__file__).resolve().parent.parent
for _p in (ROOT, ROOT / "sim", ROOT / "telemetry", ROOT / "cockpit"):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

import mujoco  # noqa: E402
import picking  # noqa: E402
import protocol  # noqa: E402
import scene  # noqa: E402
import skills  # noqa: E402
import support as fork_model  # noqa: E402
from PIL import Image  # noqa: E402
from recorder import Recorder  # noqa: E402
from runtime import P_SUPPLY, Sim, Traj  # noqa: E402

from perception import decoder  # noqa: E402

VIEW_HZ = 10.0
VIEW_SIZE = (480, 640)  # h, w of every browser frame
VIEWS = ("closeup", "overview", "left_wrist", "right_wrist", "scan_side", "scan_bottom")
ITEM_READY_S = 0.2  # parcel must rest at the stop this long before a new item opens
LAG_SUSTAINED = (0.25, 0.25)  # 0001 section 8: behind by > 0.25 s for 0.25 s, or
LAG_INSTANT = 0.5  # behind by > 0.5 s at once -> batch invalid
KEEP_FRAMES = 60
KEEP_INDEX = 20000
# unverified is the default and is never a registered batch for grading; the rest match evaluation's register
SOURCES = ("unverified", "script", "skydive", "human", "oracle_truth", "fixture")


class Abort(Exception):
    """Raised from the step callback to unwind a running skill on an emergency stop."""


def _json(o):
    if isinstance(o, np.ndarray | np.generic):
        return o.tolist()
    raise TypeError(type(o))


def sha256_file(p) -> str:
    return hashlib.sha256(pathlib.Path(p).read_bytes()).hexdigest()


def _decode_job(rgb, fid, cam, png):
    """Decode process: raw pixels in, decoder result, PNG hash and a browser thumbnail out."""
    res = decoder.decode(rgb, fid, cam)
    im = Image.fromarray(rgb)
    im.save(png)
    im.thumbnail((VIEW_SIZE[1], VIEW_SIZE[0]))
    buf = io.BytesIO()
    im.save(buf, "JPEG", quality=85)
    return res, sha256_file(png), buf.getvalue()


def _parcel_spec(p):
    """Physical spec of one parcel as handed to Sim (labels by image hash), for a grader-side clean rebuild."""
    return {
        "name": p.name,
        "size": list(p.size),
        "mass": p.mass,
        "pos": list(p.pos),
        "yaw": p.yaw,
        "friction": p.friction,
        "rgba": list(p.rgba),
        "labels": [
            {"face": lab.face, "size": list(lab.size), "offset": list(lab.offset), "png_sha256": sha256_file(lab.png)}
            for lab in p.labels
        ],
    }


def identity():
    """Version identity of the code this process runs. Any non-ignored change in the work tree, or no commit, makes
    the batch a development batch, never a frozen recording and never eligible for blind tests."""

    def git(*a):
        r = subprocess.run(["git", "-C", str(ROOT), *a], capture_output=True, text=True, check=False)
        return r.stdout.rstrip() if r.returncode == 0 else None

    # whole work tree, same rule as telemetry/recorder.py and evaluation/grade.py: any non-ignored change counts
    dirty = [ln[3:] for ln in (git("status", "--porcelain") or "").splitlines() if ln]
    used = sorted(
        pathlib.Path(m.__file__).resolve()
        for m in list(sys.modules.values())
        if getattr(m, "__file__", None) and pathlib.Path(m.__file__).resolve().is_relative_to(ROOT)
    )
    return {
        "git_commit": git("rev-parse", "HEAD"),
        "dirty_paths": dirty,
        "sources_sha256": {p.relative_to(ROOT).as_posix(): sha256_file(p) for p in used},
        "purpose": "dev" if dirty or git("rev-parse", "HEAD") is None else "frozen_candidate",
    }


class OpsLog:
    """Append-only operator log; every line carries the SHA-256 of the previous line."""

    def __init__(self, path):
        self.path = pathlib.Path(path)
        self.f = open(self.path, "xb")
        self.prev, self.seq, self.lock = "0" * 64, 0, threading.Lock()

    def write(self, kind, **kw):
        with self.lock:
            rec = {"v": protocol.VERSION, "seq": self.seq, "kind": kind, "t_wall_ns": time.monotonic_ns(), **kw}
            rec["prev"] = self.prev
            line = json.dumps(rec, ensure_ascii=False, sort_keys=True, default=_json).encode() + b"\n"
            self.f.write(line)
            self.f.flush()
            self.prev, self.seq = hashlib.sha256(line).hexdigest(), self.seq + 1
            return rec["seq"]

    def close(self):
        with self.lock:
            self.f.close()


class PublicReads:
    """Only frames first exposed during an open item enter this batch's history."""

    def __init__(self, prior_codes):
        if isinstance(prior_codes, (str, bytes)):
            raise ValueError("expected a collection of codes")
        self.first = {}
        for code in prior_codes:
            if not isinstance(code, str) or not code:
                raise ValueError("invalid prior code")
            self.first[code] = 0
        self.published = set()

    def before(self, item_seq):
        return sorted(code for code, first in self.first.items() if first == 0 or first < item_seq)

    def publish(self, item_seq, scans, ops):
        for scan in scans:
            key = (item_seq, scan["frame_id"])
            if scan["item_seq"] != item_seq or key in self.published:
                continue
            ops.write("scan_public", item_seq=item_seq, frame_id=scan["frame_id"])
            self.published.add(key)
            for code in scan["texts"]:
                if code:
                    self.first.setdefault(code, item_seq)


LINE = "continuous30_v1"


def _check_line(line, parcels, prior_codes, seen_cmd_ids, standby, record, realtime):
    if line is None:
        if len(parcels) == 30:
            raise ValueError("30 items require an explicit continuous line")
        return
    if type(line) is not str or line != LINE or len(parcels) != 30:
        raise ValueError("continuous30_v1 requires exactly 30 items")
    if prior_codes or seen_cmd_ids or standby or not record or realtime != 1.0:
        raise ValueError("continuous line requires a fresh recorded session at real time")


class Station:
    def __init__(
        self,
        parcels,
        routes,
        out,
        *,
        source="unverified",
        record=True,
        realtime=1.0,
        heartbeat_s=None,
        item_timeout=180.0,
        seed_sha256=None,
        register_sha256=None,
        plant_hook=None,
        seen_cmd_ids=(),
        prior_codes=(),
        standby=False,
        support=False,
        line=None,
    ):
        if type(support) is not bool:
            raise ValueError("support must be boolean")
        _check_line(line, parcels, prior_codes, seen_cmd_ids, standby, record, realtime)
        check_layout(parcels, line=line)
        self.line = line
        self._outlet_stop_step = None
        self._outlet_still_s = 0.0
        line_kwargs = {} if line is None else {"line": line}
        self.support = support
        self._bearing = None
        if source not in SOURCES:
            raise ValueError(f"source must be one of {SOURCES}, got {source!r}")
        self.reads = PublicReads(prior_codes)
        self.out = pathlib.Path(out)
        self.out.mkdir(parents=True, exist_ok=False)
        (self.out / "frames").mkdir()
        self.routes = {str(k): str(v) for k, v in routes.items()}
        self.source, self.realtime, self.heartbeat_s, self.item_timeout = source, realtime, heartbeat_s, item_timeout
        self.plant_hook = plant_hook
        self._count = len(parcels)
        self.challenge = os.urandom(16).hex()
        self.sim = sim = Sim(parcels, seed_sha256=seed_sha256, clock="continuous", support=support, **line_kwargs)
        self.cell = skills.Cell(sim)
        self.m, self.dt = sim.model, sim.model.opt.timestep
        self.ops = OpsLog(self.out / "ops.jsonl")
        self.rec = None
        self._record, self._seed_sha256 = record, seed_sha256
        # standby: the infeed waits until the operator presses start (belts are controller outputs, not model state)
        self.standby = standby
        if standby:
            sim.plc_auto = False
        # Skills run in their own thread and wait for the physics thread to advance instead of stepping
        # themselves, so planning time is simulated time too (arms hold their last target meanwhile).
        self._real_step = sim.step
        sim.step = self._step_proxy  # instance attribute: Sim.wait and Sim.run_until call self.step
        self._cv = threading.Condition()
        self._waiters = 0
        self._skill_abort = False
        self._reset_request = None
        self.identity = identity()
        self.ops.write(
            "session",
            challenge=self.challenge,
            source=source,
            clock="continuous",
            realtime=realtime,
            dt=self.dt,
            register_sha256=register_sha256,
            seed_sha256=seed_sha256,
            routes=self.routes,
            prior_codes=self.reads.before(0),
            identity=self.identity,
            # what a grader needs to rebuild the same Sim for a clean physics reference (telemetry physbench)
            sim_kwargs={
                "dt": self.dt,
                "grip_force": scene.GRIP_FORCE,
                "leak_extra": sim.leak_extra,
                "support": support,
                **line_kwargs,
            },
            **line_kwargs,
            **({"support": True} if support else {}),
            parcels=[_parcel_spec(p) for p in parcels],
        )
        self._tev = collections.deque()  # telemetry events from other threads, emitted by the physics thread
        self.tevent("mode", data={"batch": "start", "register_sha256": register_sha256, "session": self.challenge})

        # command plane
        self._lock = threading.Lock()
        self._q: collections.deque = collections.deque()
        self._seen: set[str] = set(seen_cmd_ids)  # cmd_ids used by earlier segments of the same run
        self.receipts: collections.deque = collections.deque(maxlen=36)
        self._abort = False
        self.busy = False
        # item lifecycle
        self.item_seq, self.item_open, self.item_t0, self.item_token = 0, False, 0.0, None
        self._ready = 0
        self._stop_armed = True
        self._placed = False
        self._terminal = None
        self._retry = None
        self._cup_sample = None
        self._gauge = None  # (length, height) from the infeed gauge for the open item
        self.held: dict = {"left": None, "right": None}  # sensor-side estimates of what each arm carries
        self.alarms: list[str] = []  # per item, from sensor-only drop events and vacuum
        self.offset = 0.0  # left grip point minus sensor-estimated parcel centre, along x
        # frames
        self.frame_id = 0
        self._frame_epoch = 0
        self._frames: dict[int, tuple[int, float]] = {}  # frame_id -> (item_seq, t_sim)
        self._jpeg: dict[int, dict[str, bytes]] = {}
        self._depth: dict[int, np.ndarray] = {}
        self.view = "closeup"
        self._snap = mujoco.MjData(self.m)
        self._copy_reqs: collections.deque = collections.deque()
        self._scan_q: queue.Queue = queue.Queue()
        self._decode_q: queue.Queue = queue.Queue()
        self.scans: list[dict] = []
        cid = self.m.camera("top").id
        mujoco.mj_forward(self.m, mujoco.MjData(self.m))
        d0 = mujoco.MjData(self.m)
        mujoco.mj_kinematics(self.m, d0)
        mujoco.mj_camlight(self.m, d0)
        self._top_pose = (d0.cam_xpos[cid].copy(), d0.cam_xmat[cid].reshape(3, 3).copy(), float(self.m.cam_fovy[cid]))
        # clock and status
        self.lag = {"max_s": 0.0, "invalid": False, "since": None, "reason": None}
        self.paused, self.paused_s, self.belt_state, self.belt_stopped_s = False, 0.0, "run", 0.0
        self.estops, self._last_beat = 0, None
        self.status: dict = {}
        self._stop = threading.Event()
        self._threads: list[threading.Thread] = []
        self.wall_start = None
        self._update_status()

    # ---- logging -------------------------------------------------------------------------------------------
    def tevent(self, kind, **fields):
        """Telemetry event; queued so only the physics thread ever writes to the recorder."""
        if self._record:
            self._tev.append((kind, fields))

    def _sink(self, step, t_sim, kind, fields):
        if kind == "safe_stop":
            self.estops += 1  # count actual plant stops, including skills that stop before returning
        if kind == "recheck" and self._bearing is not None:
            data = fields.get("data") or {}
            if data.get("support") in ("loaded", "transfer"):
                self._bearing.bearing(
                    data["support"], data.get("loads"), data.get("weight_n"), self.sim.forks.position()
                )
                if self._bearing.stage == "failed":
                    self._fault_stop("support_unconfirmed")
        if kind == "vacuum" and fields.get("arm") == "left":
            data = fields.get("data") or {}
            if self._bearing is not None:
                self._bearing.vacuum(data.get("valve"), data.get("kpa"))
            if "kpa" in data:
                self._cup_sample = tuple(data["kpa"])  # before venting, not the post-retreat receipt
        if kind == "drop" and fields.get("arm"):
            self._fault_stop(f"drop_{fields['arm']}")
        if self.rec is None:
            return
        if threading.current_thread().name == "physics":
            self.rec.sink(step, t_sim, kind, fields)
        else:
            self._tev.append((kind, {**fields, "step": step, "t_sim": t_sim}))

    def _drain_tev(self):
        while self._tev:
            kind, f = self._tev.popleft()
            self.rec.event(kind, **f)

    # ---- lifecycle -----------------------------------------------------------------------------------------
    def start(self):
        sys.setswitchinterval(0.0005)  # the physics thread needs the GIL every 2 ms
        # decoding and PNG encoding of 3840x2880 scan frames run in another process, off this GIL
        self._pool = concurrent.futures.ProcessPoolExecutor(1, mp_context=multiprocessing.get_context("spawn"))
        # Recorder stamps row zero at construction. Finish hashing, binding and pool setup first.
        sim = self.sim
        if self._record:
            meta = sim.meta()
            self.rec = Recorder(
                sim.model,
                sim.data,
                self.out / "telemetry",
                belts=meta["belts"],
                cameras=meta["cameras"],
                model_xml=meta["model_xml"],
                asset_files=meta["asset_files"],
                seed_sha256=self._seed_sha256,
                clock="continuous",
            )
            sim.add_step_callback(self.rec.on_step)  # first, so an Abort raised below never skips a recorded row
        sim.add_event_sink(self._sink)
        sim.add_step_callback(self._on_step)
        if not self.standby:
            self.beat()
        for fn in (self._physics, self._skills, self._render, self._decode):
            t = threading.Thread(target=fn, name=fn.__name__.strip("_"), daemon=True)
            t.start()
            self._threads.append(t)
        return self

    def stop(self, reason="complete"):
        """End the batch: close the open item, mark the end in telemetry, close the recorder, then the ops log."""
        if reason == "complete" and not self._outlets_ready():
            self._terminal = self._terminal or "outlets_unsettled"
            reason = self._terminal
        if self.item_open:
            self._close_item("batch_end")
        if self.lag["invalid"] and reason == "complete":
            reason = "invalid"
        self.tevent("mode", data={"batch": "end", "reason": reason})
        self._stop.set()
        for t in self._threads:
            t.join(timeout=30)
        self._pool.shutdown()
        manifest_sha = None
        if self.rec is not None:
            self._drain_tev()
            self.rec.close()
            manifest_sha = sha256_file(self.out / "telemetry" / "manifest.json")
        self.ops.write("end", reason=reason, step=self.sim.step_count, t_sim=self.sim.t, manifest_sha256=manifest_sha)
        lines = self.ops.seq
        self.ops.close()
        summary = {
            "v": protocol.VERSION,
            "source": self.source,
            "clock": "continuous" if self.paused_s == 0 else "paused",
            "realtime": self.realtime,
            "valid": not self._terminal and not self.lag["invalid"] and self.realtime == 1.0 and self.paused_s == 0,
            "invalid_reason": self._terminal or self.lag["reason"],
            "end_reason": reason,
            "lag_max_s": self.lag["max_s"],
            "paused_s": self.paused_s,
            "belt_stopped_s": self.belt_stopped_s,
            **({"outlet_still_s": self._outlet_still_s} if self.line else {}),
            "estops": self.estops,
            "items": self.item_seq,
            "support": self.support,
            "line": self.line,
            "steps": self.sim.step_count,
            "t_sim": self.sim.t,
            "wall_s": time.monotonic() - (self.wall_start or time.monotonic()),
            "ops_lines": lines,
            "ops_sha256": sha256_file(self.out / "ops.jsonl"),
            "telemetry_manifest_sha256": manifest_sha,
            "identity": {k: self.identity[k] for k in ("git_commit", "dirty_paths", "purpose")},
        }
        (self.out / "batch.json").write_text(json.dumps(summary, indent=1))
        return summary

    def pause(self, on: bool):
        """Debug pause, never offered to the browser. Any pause makes the batch non-continuous (no takt)."""
        with self._lock:
            self.paused = bool(on)
        self.ops.write("mode", paused=self.paused, step=self.sim.step_count)

    def beat(self):
        self._last_beat = time.monotonic()

    # ---- physics thread ------------------------------------------------------------------------------------
    def _physics(self):
        self.wall_start = time.monotonic()
        self._pace0 = (self.wall_start, self.sim.step_count)
        while not self._stop.is_set():
            if self.paused:
                t = time.monotonic()
                time.sleep(0.01)
                self.paused_s += time.monotonic() - t
                self._pace0 = (time.monotonic(), self.sim.step_count)
                continue
            if self._reset_request is not None:
                self._consume_reset()
            self._real_step(1)
        with self._cv:
            self._cv.notify_all()

    def _skills(self):
        while not self._stop.is_set():
            with self._lock:
                cmd = self._q.popleft() if self._q else None
            if cmd is None:
                time.sleep(0.005)
            else:
                self._execute(cmd)

    def _step_proxy(self, n=1):
        """Sim.step as seen by skills: wait until the physics thread has advanced n steps."""
        if threading.current_thread().name == "physics":
            return self._real_step(n)
        target = self.sim.step_count + n
        with self._cv:
            self._waiters += 1
            try:
                while self.sim.step_count < target:
                    if self._skill_abort or self._stop.is_set():
                        raise Abort()
                    self._cv.wait(0.05)
            finally:
                self._waiters -= 1
        if self._skill_abort:
            raise Abort()

    def copy_state(self, dst):
        """mj_copyData into dst at a step boundary (from any thread). Returns the step number, or None."""
        if threading.current_thread().name == "physics":
            mujoco.mj_copyData(dst, self.m, self.sim.data)
            return self.sim.step_count
        done = threading.Event()
        req = [dst, done, None]
        self._copy_reqs.append(req)
        return req[2] if done.wait(1.0) else None

    def _on_step(self, m, d):
        sim = self.sim
        # wall pacing: never drop simulated time; falling behind is measured and can invalidate the batch.
        # realtime <= 0 runs unpaced (tests only); batch.json records the factor.
        if self.realtime > 0:
            w0, s0 = self._pace0
            now = time.monotonic()
            lag = now - (w0 + (sim.step_count - s0) * self.dt / self.realtime)
            if lag < -0.002:
                time.sleep(-lag)
            self._lag(lag, now)
        if self.rec is not None and self._tev:
            self._drain_tev()
        while self._copy_reqs:
            req = self._copy_reqs.popleft()
            mujoco.mj_copyData(req[0], m, d)
            req[2] = sim.step_count
            req[1].set()
        if sim.step_count % 50 == 0:
            self._update_status()
            self._items()
            self._watchdog()
        if self.plant_hook is not None:
            self.plant_hook(sim)  # runs before the next controller write
        if self._abort:
            self._abort = False
            if not sim.estop:
                sim.trigger_estop()
            with self._lock:
                while self._q:
                    self._receipt(self._q.popleft(), "dropped", "estop")
            self._skill_abort = self.busy
        if self.line and self.item_seq == self._count and not self.item_open:
            self._sample_outlets()
        if self._waiters:
            with self._cv:
                self._cv.notify_all()

    def _sample_outlets(self):
        # Physics thread, every recorded step after the last closure. A single
        # moving sample between HTTP polls invalidates the whole quiet interval.
        stopped = self.sim.sensors().get("outlet_stopped")
        if (
            self.sim.estop
            or self._terminal
            or self.busy
            or self._q
            or not isinstance(stopped, dict)
            or stopped.keys() != set(protocol.OUTLETS)
            or not all(value is True for value in stopped.values())
        ):
            self._outlet_stop_step = None
            self._outlet_still_s = 0.0
            return
        if self._outlet_stop_step is None:
            self._outlet_stop_step = self.sim.step_count
        self._outlet_still_s = (self.sim.step_count - self._outlet_stop_step) * self.dt

    def _outlets_ready(self):
        return self.line is None or (
            self._outlet_still_s >= 0.5 and not self.sim.estop and not self._abort and not self._terminal
        )

    def _lag(self, lag, now):
        L = self.lag
        L["max_s"] = max(L["max_s"], lag)
        if lag > LAG_SUSTAINED[0]:
            L["since"] = L["since"] or now
            sustained = now - L["since"] >= LAG_SUSTAINED[1]
        else:
            L["since"], sustained = None, False
        if not L["invalid"] and (lag > LAG_INSTANT or sustained):
            L["invalid"], L["reason"] = True, f"lag {lag:.3f} s at step {self.sim.step_count}"
            self.ops.write("lag", step=self.sim.step_count, lag_s=lag, invalid=True)

    def _fault_stop(self, reason):
        if not self._terminal:
            self._terminal = reason
            self.alarms.append(reason)
            self.ops.write("estop", reason=reason, step=self.sim.step_count)
            self._abort = True

    def _items(self):
        sim = self.sim
        s = sim.sensors()
        if self._terminal:
            return
        if s.get("gauge_fault"):
            self._fault_stop("gauge_fault")
            return
        at_stop = 0 <= s["eye_stop"] < scene.EYE_STOP_IN + 0.004
        if not at_stop:
            self._stop_armed = True
        if self.item_open:
            if self.item_timeout and sim.t - self.item_t0 > self.item_timeout:
                self._fault_stop("item_timeout")
                self._close_item("timeout")
            return
        if (
            not self.busy
            and not sim.estop
            and self.item_seq < self._count
            and self._stop_armed
            and at_stop
            and sim.belt_cmd[2] == 0
            and s["belt_speed"][2] == 0
        ):
            self._ready += 1
        else:
            self._ready = 0
        if self._ready * 50 * self.dt >= ITEM_READY_S:
            self._ready = 0
            if not sim.lengths:
                self._fault_stop("no_gauge_length")
                return
            with self._lock:
                self._stop_armed = False
                self._placed = False
                self._retry = self._bearing = None
                self.item_seq += 1
                self.item_open, self.item_t0, self.item_token = True, sim.t, os.urandom(16).hex()
                self._gauge = sim.lengths.pop(0) if sim.lengths else None
                self.scans = []
                self.alarms = []
                self.ops.write(
                    "item_start", item_seq=self.item_seq, item_token=self.item_token, step=sim.step_count, t_sim=sim.t
                )
            self.rec and self.rec.event("mode", data={"item": "start", "item_seq": self.item_seq})

    def _close_item(self, reason):
        with self._lock:
            if not self.item_open:
                return
            self.item_open = False
            dropped = [c for c in self._q if c["item_seq"] == self.item_seq]
            self._q = collections.deque(c for c in self._q if c["item_seq"] != self.item_seq)
        for c in dropped:
            self._receipt(c, "dropped", "item_closed")
        sim = self.sim
        self.ops.write("item_end", item_seq=self.item_seq, reason=reason, step=sim.step_count, t_sim=sim.t)
        ev = {"item": "end", "item_seq": self.item_seq, "reason": reason}
        if threading.current_thread().name == "physics" and self.rec is not None:
            self.rec.event("mode", data=ev)
            if reason == "timeout":
                self.rec.event("timeout", data={"item_seq": self.item_seq})
        else:
            self.tevent("mode", data=ev)

    def _watchdog(self):
        if self.item_seq == self._count and not self.item_open and not self.busy and not self._q:
            return  # final receipt grace period
        hb = self.heartbeat_s
        if hb and self._last_beat is not None and not self.sim.estop and time.monotonic() - self._last_beat > hb:
            self.ops.write("estop", reason="link_lost", step=self.sim.step_count)
            self._abort = True

    def _support_status(self):
        if not self.support:
            return {"enabled": False, "stage": "off", "position_mm": [], "loads_n": []}
        forks = self.sim.forks
        return {
            "enabled": True,
            "stage": self._bearing.stage if self._bearing else "idle",
            "position_mm": [round(x * 1000, 2) for x in forks.position()],
            "loads_n": [round(x, 2) for x in forks.loads()],
        }

    def _update_status(self):
        sim, s = self.sim, self.sim.sensors()
        v3 = s["belt_speed"][2]
        belt = "stopped" if v3 == 0 else "run" if sim.belt_cmd[2] > 0 else "stopping"
        if belt != self.belt_state:
            self.belt_state = belt
            sim.event("belt", data={"state": belt})
        if belt == "stopped":
            self.belt_stopped_s += 50 * self.dt
        eye = lambda k: bool(0 <= s[k] < 2 * scene.GUIDE_Y)  # noqa: E731
        self.status = {
            "step": sim.step_count,
            "t_sim": sim.t,
            "belt": {"state": belt, "speed": [float(x) for x in s["belt_speed"]]},
            "proximity": {
                "eye_z1": eye("eye_z1"),
                "eye_z2": eye("eye_z2"),
                "eye_stop": bool(0 <= s["eye_stop"] < scene.EYE_STOP_IN + 0.004),
            },
            "vacuum_kpa": [round(float(x), 1) for x in s["vacuum_kpa"]],
            "finger_opening_mm": round(s["finger_opening"] * 1000, 1),
            "support": self._support_status(),
            "grip_force_n": round(abs(s["grip_force"]), 1),
            "arms": {a: "estop" if sim.estop else "moving" if sim.moving(a) else "idle" for a in ("left", "right")},
        }

    # ---- commands ------------------------------------------------------------------------------------------
    def submit(self, obj):
        """Validate and enqueue one command (any thread). Returns the receipt dict."""
        sim = self.sim
        with self._lock:
            cmd, why = protocol.parse_command(
                obj,
                session=self.challenge,
                item_seq=self.item_seq,
                frames=self._frames,
                now_sim=sim.t,
                seen=self._seen,
            )
            ok_session = isinstance(obj, dict) and obj.get("session") == self.challenge
            if ok_session and isinstance(obj.get("cmd_id"), str):
                self._seen.add(obj["cmd_id"])
            if cmd is not None:
                skill = cmd["skill"]
                if skill == "estop":
                    self._abort = True
                elif self._terminal or ((sim.estop or self._abort) and skill != "reset"):
                    cmd, why = None, "estop_active"
                elif skill == "start":
                    if not self.standby:
                        cmd, why = None, "already_started"
                    else:
                        self.beat()
                        self.standby, sim.plc_auto = False, True
                        self.ops.write("start", step=sim.step_count, t_sim=sim.t)
                elif not self.item_open and self.item_seq == self._count:
                    cmd, why = None, "no_open_item"
                elif skill != "reset" and not self.item_open and skill not in ("home", "jog", "release", "grip"):
                    cmd, why = None, "no_open_item"
                elif len(self._q) >= 8:
                    cmd, why = None, "queue_full"
                elif skill == "reset":
                    self._q.appendleft(cmd)
                else:
                    self._q.append(cmd)
            shown = obj if isinstance(obj, dict) and ok_session else {"unauthenticated": True}
            self.ops.write(
                "command",
                source=self.source,
                step=sim.step_count,
                t_sim=sim.t,
                item_seq=self.item_seq,
                cmd={k: v for k, v in shown.items() if k != "session"},
            )
            self.tevent(
                "command",
                arm=(cmd or {}).get("args", {}).get("arm"),
                plan_id=shown.get("cmd_id") if isinstance(shown.get("cmd_id"), str) else None,
                frame_id=shown.get("frame_id") if type(shown.get("frame_id")) is int else None,
                data={"skill": shown.get("skill"), "source": self.source, "item_seq": self.item_seq},
            )
            stub = {
                "cmd_id": str(shown.get("cmd_id", ""))[:64],
                "item_seq": shown.get("item_seq", self.item_seq),
                "skill": str(shown.get("skill")),
            }
            if cmd is None:
                return self._receipt(stub, "rejected", why)
            if cmd["skill"] == "estop":
                self.ops.write("estop", reason="operator", step=sim.step_count)
                return self._receipt(cmd, "done", "estop_requested")
            if cmd["skill"] == "start":
                return self._receipt(cmd, "done", "infeed_started")
            return self._receipt(cmd, "queued", "")

    def _receipt(self, cmd, status, reason):
        r = {
            "cmd_id": str(cmd.get("cmd_id", "")),
            "item_seq": int(cmd.get("item_seq", self.item_seq)) if type(cmd.get("item_seq")) is int else self.item_seq,
            "skill": str(cmd.get("skill")),
            "status": status,
            "reason": str(reason),
            "step": self.sim.step_count,
            "t_sim": self.sim.t,
        }
        r["seq"] = self.ops.write("receipt", **r)
        self.receipts.appendleft(r)
        self.tevent("receipt", plan_id=r["cmd_id"] or None, data={k: r[k] for k in ("skill", "status", "reason")})
        return r

    def _execute(self, cmd):
        if cmd["skill"] != "reset" and (cmd["item_seq"] != self.item_seq or (not self.item_open and cmd["item_seq"])):
            return self._receipt(cmd, "dropped", "item_closed")
        if cmd["skill"] != "reset" and (self.sim.estop or self._abort):
            return self._receipt(cmd, "dropped", "estop")
        self.busy = True
        self._receipt(cmd, "running", "")
        try:
            ok, why = getattr(self, "_sk_" + cmd["skill"])(cmd, **cmd["args"])
            if ok and cmd["skill"] == "place" and cmd["item_seq"] == self.item_seq:
                self._placed = True
        except Abort:
            ok, why = False, "estop"
            sim = self.sim
            for s in ("left", "right"):  # a trajectory the skill set after the stop but before unwinding is voided
                q = sim.arm_q(s)
                sim.traj[s] = Traj(sim.t, np.array([0.0, 1e-9]), np.vstack([q, q]))
        finally:
            self.busy = self._skill_abort = False
            self.sim.outlet_hold.clear()
        self._receipt(cmd, "done" if ok else "failed", why)

    # ---- skills (skill thread) ---------------------------------------------------------------------------
    def _sk_pick_aligned(self, cmd, cam, u, v):
        return self._sk_pick(cmd, cam, u, v, 0, align=True)

    def _pick_stationary(self):
        s = self.sim.sensors()
        return (
            not self._terminal
            and not self._abort
            and not self.sim.estop
            and not self.alarms
            and not s.get("gauge_fault")
            and not self._stop_armed
            and self.item_open
            and 0 <= s["eye_stop"] < scene.EYE_STOP_IN + 0.004
            and all(0 <= s[k] < 2 * scene.BEAM_Y for k in ("gap_l", "gap_r"))
            and s["belt_speed"][2] == 0
            and self.sim.belt_cmd[2] == 0
            and not any(self.sim.holding.values())
            and not self.sim.moving("left")
        )

    def _sk_pick(self, cmd, cam, u, v, yaw_deg, align=False):
        if not self._pick_stationary() or not self._gauge or self._placed:
            self._fault_stop("pick_interlock")
            return False, "pick_interlock"
        retry = self._retry
        if retry is not None and (not align or self._frames.get(cmd["frame_id"], (0, 0))[1] <= retry[0]):
            return False, "retry_requires_new_aligned_frame"
        depth = self._depth.get(cmd["frame_id"])
        if depth is None:
            return False, "frame_evicted"
        # One reproducible range sample per pixel/frame. Assumed 0.5 mm RMS,
        # applied on demand so idle frames do not consume simulation time.
        rng = np.random.default_rng(cmd["frame_id"])
        depth = depth + rng.standard_normal(depth.shape, dtype=np.float32) * 0.0005
        H, W = depth.shape
        px, py = u * (W - 1), v * (H - 1)
        r0, c0 = int(round(py)), int(round(px))
        win = depth[max(0, r0 - 2) : r0 + 3, max(0, c0 - 2) : c0 + 3]
        z = float(np.median(win))
        pos, R, fovy = self._top_pose
        f = (H / 2) / np.tan(np.deg2rad(fovy) / 2)
        pc = np.array([(px + 0.5 - W / 2) / f * z, -(py + 0.5 - H / 2) / f * z, -z])
        p = pos + R @ pc
        h = float(p[2] - scene.BELT_Z)
        # Zero length gives the measured leading edge, independent of the infeed pulse.
        front = self.cell.estimate_at_stop(0.0, h)
        try:
            extent = picking.top_extent(depth, self._top_pose, scene.BELT_Z, *front.centre[:2], front.size[1])
            picking.confirm_extent(self._gauge, extent)
        except ValueError as exc:
            self._fault_stop(str(exc))
            return False, str(exc)
        length, height = extent
        thin = self.support and height < 0.026
        if thin:
            # The narrow vertical column uses the gauge centre. Its validity
            # still depends on the independent depth check above.
            if abs(height - self._gauge[1]) > 0.0015:
                self._fault_stop("thin_height_mismatch")
                return False, "thin_height_mismatch"
            length = self._gauge[0]
        sens = self.cell.estimate_at_stop(length, height)
        width = sens.size[1]
        off = float(p[0] - sens.centre[0])
        if not (abs(off) <= length / 2 and abs(p[1] - sens.centre[1]) <= width / 2 and abs(h - height) <= 0.004):
            return False, "point_outside_gauge"
        yaw = np.deg2rad(yaw_deg)
        if thin:
            if not align or yaw_deg != 0 or retry is not None:
                return False, "thin_requires_aligned_center 薄件请用量规纠偏吸取，中心偏置 0 mm，偏航 0°"
            est, off, yaw = sens, 0.0, 0.0
            if fork_model.spacing(est.size, off, yaw) is None:
                self._fault_stop("support_clearance")
                return False, "support_clearance 薄件两侧无法容纳外展叉，禁止下降"
        elif self.support and yaw_deg != 0:
            return False, "support_requires_zero_yaw 承托取件请用偏航 0°"
        elif align:
            if length < 0.12 or width < 0.10:
                return False, "cup_footprint_too_large"
            est = sens
            off = min(-0.025, length / 2 - 0.13) if length >= 0.20 else 0.0
            if retry is not None:
                _, first, sample = retry
                off = picking.retry_offset(length, first, sample, P_SUPPLY)
                if off is None:
                    self._fault_stop("retry_clearance")
                    return False, "retry_clearance"
        elif yaw_deg == 0:
            est = skills.Estimate(np.array([sens.centre[0], p[1], sens.centre[2]]), sens.size, "operator_point")
        else:
            off = 0.0
            est = skills.Estimate(
                np.array([p[0], p[1], sens.centre[2]]), np.array([0.0, 0.0, height]), "operator_point"
            )
        if not self._pick_stationary():
            self._fault_stop("pick_interlock")
            return False, "pick_interlock"
        self._retry = self._cup_sample = None
        if self.support:
            if not self._forks_clear():
                self._fault_stop("support_not_parked")
                return False, "support_not_parked"
            self._bearing = picking.SupportCheck(fork_model.SPREAD if thin else 0.0)
        ok, why = self.cell.suction_pick(est, offset_x=off, yaw=yaw)
        if self.support and ok:
            forks = self.sim.forks
            if (
                self.sim.estop
                or self._abort
                or self.alarms
                or not self._bearing.finish(why, self.sim.holding["left"], self.sim.p, forks.position(), forks.loads())
            ):
                ok, why = False, "support_unconfirmed"
            else:
                why += f" support={self._bearing.stage}"
        self.held["left"] = est if ok else None
        self.offset = off
        if ok:
            return True, why + f" offset_x={off * 1000:.0f} mm"
        if (
            align
            and not thin
            and retry is None
            and why.startswith("no_seal kPa=")
            and self._pick_stationary()
            and (not self.support or (self._bearing.stage == "waiting" and self._forks_clear()))
        ):
            sample = self._cup_sample
            tcp, _ = self.cell.tcp("left")
            retracted = tcp[2] >= scene.BELT_Z + height + 0.070
            if (
                retracted
                and max(self.sim.p) < 1.0
                and picking.retry_offset(length, off, sample, P_SUPPLY) is not None
                and self._sk_home(cmd, "left")[0]
                and self._pick_stationary()
            ):
                self._retry = (self.sim.t, off, sample)
                return False, f"no_seal_retry_ready pre_vent_kPa={sample}"
        if self.support:
            self._bearing.stage = "failed"
        self._fault_stop("support_unconfirmed" if why == "support_unconfirmed" else "pick_interlock")
        return False, why

    def _sk_release(self, cmd):
        self.cell.suction_release()
        self.held["left"] = None
        return True, "valve_off"

    def _forks_clear(self):
        forks = self.sim.forks
        return picking.forks_clear(forks.position(), forks.loads())

    def _sk_scan(self, cmd, yaw_deg):
        if self.support and not self._forks_clear():
            self._fault_stop("support_not_parked")
            return False, "support_not_parked"
        est = self.held["left"]
        if est is None or not self.sim.holding["left"] or min(self.sim.p) < 0.6 * P_SUPPLY:
            return False, "left_not_holding"
        # skills.scan_bottom with a tool yaw: the bottom camera always sees the bottom face, the side camera sees
        # the face turned towards it, so four yaws cover all four side faces
        c = [scene.SCAN[0], scene.SCAN[1], scene.BELT_Z + 0.40 + est.size[2] / 2]
        pos, R = skills.left_target(est, self.offset, c, np.deg2rad(yaw_deg))
        ok = self.cell.move_j("left", pos, R) or self.cell.move_via("left", pos, R, max(pos[2], 1.15))
        self.sim.event("command", arm="left", data={"skill": "scan", "yaw_deg": yaw_deg, "ok": ok})
        if not ok:
            # A rejected via move may have stopped at an intermediate pose. Recover at the
            # neutral scan pose only if the sensors still report a secure grip. No frame on failure.
            if self.sim.estop or not self.sim.holding["left"] or min(self.sim.p) < 0.6 * P_SUPPLY:
                return False, "left_not_holding"
            neutral, down = skills.left_target(est, self.offset, c, 0.0)
            recovered = self.cell.move_j("left", neutral, down)
            return False, "scan_pose_unreachable_returned_zero" if recovered else "scan_pose_unreachable"
        self.sim.wait(0.3)
        if not self.sim.holding["left"] or min(self.sim.p) < 0.6 * P_SUPPLY:
            return False, "left_not_holding"
        snap = mujoco.MjData(self.m)
        step = self.copy_state(snap)
        if step is None:
            return False, "snapshot_timeout"
        self._scan_q.put((cmd["item_seq"], step, step * self.dt, snap))
        return True, "triggered"

    def _sk_place(self, cmd, arm, outlet):
        sim = self.sim
        if arm == "left":
            est = self.held["left"]
            if est is None or not sim.holding["left"] or min(sim.p) < 0.6 * P_SUPPLY:
                return False, "left_not_holding"
            ok = skills.place_left(sim, self.cell, est, self.offset, outlet)
            self.held["left"] = None if ok else est
            return ok, "placed" if ok else "place_failed"
        held = self.held["right"]
        if held is None or not sim.holding["right"]:
            return False, "right_not_holding"
        if outlet not in scene.RIGHT_OUTLETS:
            return False, "right_arm_cannot_reach_outlet"
        ok = skills.place_right(sim, self.cell, held[0], held[1], outlet)
        self.held["right"] = None if ok else held
        return ok, "placed" if ok else "place_failed"

    def _sk_handover(self, cmd):
        est = self.held["left"]
        if est is None or not self.sim.holding["left"] or min(self.sim.p) < 0.6 * P_SUPPLY:
            return False, "left_not_holding"
        if est.size[0] <= 0:
            return False, "no_gauge_length"
        length, _, height = est.size
        clearance = length / 2 - 0.055 - (self.offset + 0.04 + scene.CUP_R)
        # Reject before moving either arm. Stay at the last checked pose with suction on.
        if height > 0.13:
            return False, f"handover_height_mm={height * 1000:.1f} limit=130 left_held"
        if length < 0.20:
            return False, f"handover_length_mm={length * 1000:.1f} min=200 left_held"
        if clearance < 0.010:
            return False, f"handover_clearance_mm={clearance * 1000:.1f} min=10 left_held"
        ok, off = skills.handover(self.sim, self.cell, est, self.offset)
        if ok:
            self.held = {"left": None, "right": (est, off)}
        return ok, "handed_over" if ok else "handover_failed"

    def _sk_grip(self, cmd, opening_mm):
        if opening_mm <= 0:
            ok, o = self.cell.grip_close()
            return ok, f"opening {o * 1000:.1f} mm"
        self.sim.grip(opening_mm / 1000)
        self.sim.wait(0.6)
        if opening_mm > 1:
            self.sim.holding["right"] = False
            self.cell.hold("right", None)
            self.held["right"] = None
        return True, "moved"

    def _sk_rotate(self, cmd, deg):
        p, R = self.cell.tcp_cmd("left")
        a = np.deg2rad(deg)
        Rz = np.array([[np.cos(a), -np.sin(a), 0], [np.sin(a), np.cos(a), 0], [0, 0, 1.0]])
        ok = self.cell.move_l("left", p, R @ Rz, speed=0.15)
        return ok, "rotated" if ok else "unreachable"

    def _sk_flip(self, cmd):
        """Full face change after a handover: right pitches the parcel down, left re-sucks the former bottom from
        the side, right lets go, left turns it former-bottom-up. Afterwards the left holds it like a top pick."""
        if self.held["right"] is None or not self.sim.holding["right"]:
            return False, "right_not_holding"
        est, off = self.held["right"]
        if not skills.pitch_down(self.sim, self.cell, rise=0.01 if est.size[0] < 0.26 else 0.05):
            return False, "pitch_unreachable"
        # Right tool +z points down after pitching. Target the free part of the hanging
        # face, leaving 10 mm between the top pair of cups and the 55 mm finger tips.
        self.sim.wait(0.5)
        shift = max(0.0, 0.13 - est.size[0] / 2)
        target = off + np.array([0.0, 0.0, shift])
        ok, info = skills.side_regrasp_flip(self.sim, self.cell, est, target)
        if self.sim.holding["left"]:
            self.held, self.offset = {"left": est, "right": None}, -shift
            self.cell.hold("left", est.size, [shift, 0.0, est.size[2] / 2])
            if info.get("rotate_up") is False and not self.sim.estop and min(self.sim.p) >= 0.6 * P_SUPPLY:
                # The straight pitch at the fingers can run out of reach. Withdraw toward
                # the left base as we pitch, keeping the swept parcel and wrist checks.
                ok = self.cell.move_l("left", [0.10, 0.15, 1.05], skills.ik.down(), speed=0.2)
                if not ok and self.sim.holding["left"] and not self.sim.estop:
                    ok = self.cell.move_j("left", [0.10, 0.15, 1.05], skills.ik.down())
        if not self.sim.holding["left"] and ok:
            return False, "left_not_holding"
        if not ok:
            failed = [k for k, v in info.items() if not (v.get("ok") if isinstance(v, dict) else v)]
            return False, "regrasp_failed " + ",".join(failed) + f" kPa={self.sim.p.round(1).tolist()}"
        return True, "flipped"

    def _sk_jog(self, cmd, arm, dx_mm, dy_mm, dz_mm):
        p, R = self.cell.tcp_cmd(arm)
        ok = self.cell.move_l(arm, p + np.array([dx_mm, dy_mm, dz_mm]) / 1000, R, speed=0.05)
        return ok, "moved" if ok else "unreachable"

    def _sk_home(self, cmd, arm):
        p, R = self.cell.tcp_cmd(arm)
        if p[2] < 1.05:
            if not self.cell.move_l(arm, [p[0], p[1], 1.05], R):
                return False, "vertical_retreat_failed"
        ph, Rh = self.cell.ik[arm].fk(np.array(scene.HOME[arm]))
        ok = self.cell.move_j(arm, ph, Rh)  # swept-clearance checked, unlike a raw joint trajectory
        return ok, "home" if ok else "rejected_or_interrupted"

    def _sk_item_done(self, cmd):
        # The next box may already be at the eye. Require this item's clearance edge,
        # not a currently empty belt. A place receipt alone is not evidence of clearance.
        if self.alarms or self._abort or self.sim.estop or self._terminal:
            return False, "item_interlocked"
        if any(self.sim.holding.values()) or any(self.held[a] is not None for a in self.held):
            return False, "still_holding"
        if not self._placed:
            return False, "placement_required"
        if not self._stop_armed:
            return False, "stop_not_cleared"
        self._close_item("operator")
        return True, "closed"

    def _sk_reset(self, cmd):
        request = concurrent.futures.Future()
        with self._lock:
            self._reset_request = request  # one serialized skill thread
        try:
            return request.result(timeout=1.0)
        except concurrent.futures.TimeoutError:
            if request.cancel():
                return False, "reset_timeout"
            return request.result()  # already being consumed at a step boundary

    def _consume_reset(self):
        # Only the physics thread may change live actuator inputs. In particular
        # a reset arriving during mj_step must leave the recorder's row intact.
        with self._lock:
            request, self._reset_request = self._reset_request, None
            if not request.set_running_or_notify_cancel():
                return
            if self._terminal or self._abort or self._skill_abort or self._stop.is_set():
                request.set_result((False, "estop"))
                return
            try:
                request.set_result(self._reset_at_boundary())
            except Exception as exc:
                request.set_exception(exc)
                raise

    def _reset_at_boundary(self):
        sim = self.sim
        if not sim.estop:
            return True, "not_stopped"
        sim.estop, sim.plc_auto, sim.supply = False, not self.standby, True
        for s in ("left", "right"):  # hold where the arms are; the operator re-plans from fresh frames
            q = sim.arm_q(s)
            sim.traj[s] = None
            sim.data.ctrl[sim.arm_act[s]] = q
        self._frame_epoch += 1
        self._frames.clear()  # every frame seen before the stop is void: re-check on new frames
        sim.event("recheck", data={"vacuum_kpa": sim.p.round(1).tolist(), "holding": dict(sim.holding)})
        self.ops.write("reset", step=sim.step_count)
        return True, "recheck_required"

    def _sk_estop(self, cmd):  # never queued; kept so every protocol skill has a handler
        return True, "estop"

    # ---- render thread -------------------------------------------------------------------------------------
    def _snapshot(self):
        step = self.copy_state(self._snap)
        if step is not None:
            mujoco.mj_kinematics(self.m, self._snap)
            mujoco.mj_camlight(self.m, self._snap)
        return step

    def _render(self):
        m = self.m
        h, w = VIEW_SIZE
        rv = mujoco.Renderer(m, h, w)
        rd = mujoco.Renderer(m, h, w)
        rd.enable_depth_rendering()
        scan_r: dict[str, mujoco.Renderer] = {}
        period = 1.0 / VIEW_HZ
        nxt = time.monotonic()
        while not self._stop.is_set():
            while not self._scan_q.empty():
                self._render_scan(scan_r, *self._scan_q.get())
            nxt += period
            origin = (self.item_seq, self._frame_epoch)
            step = self._snapshot()
            if step is None:
                continue
            d2, view = self._snap, self.view
            jpeg = {}
            for cam in ("top", view):
                rv.update_scene(d2, cam)
                buf = io.BytesIO()
                Image.fromarray(rv.render()).save(buf, "JPEG", quality=80)
                jpeg[cam] = buf.getvalue()
            rd.update_scene(d2, "top")
            depth = rd.render().astype(np.float32)
            with self._lock:
                if origin != (self.item_seq, self._frame_epoch):
                    continue
                self.frame_id += 1
                fid = self.frame_id
                self._frames[fid] = (self.item_seq, step * self.dt)
                self._jpeg[fid], self._depth[fid] = jpeg, depth
                for old in [k for k in self._jpeg if k <= fid - KEEP_FRAMES]:
                    self._jpeg.pop(old, None)
                    self._depth.pop(old, None)
                # the small frame index lives longer than the pixels, so a frame from a closed item is refused as
                # such rather than as unknown
                for old in [k for k in self._frames if k <= fid - KEEP_INDEX]:
                    self._frames.pop(old, None)
            time.sleep(max(0.0, nxt - time.monotonic()))
            nxt = max(nxt, time.monotonic() - period)
        while not self._scan_q.empty():
            self._render_scan(scan_r, *self._scan_q.get())
        self._decode_q.put(None)

    def _render_scan(self, rs, item_seq, step, t_sim, d2):
        mujoco.mj_kinematics(self.m, d2)
        mujoco.mj_camlight(self.m, d2)
        for cam in ("scan_bottom", "scan_side"):
            w, h = scene.CAMERA_RES[cam]
            if cam not in rs:
                rs[cam] = mujoco.Renderer(self.m, h, w)
            rs[cam].update_scene(d2, cam)
            with self._lock:
                self.frame_id += 1
                fid = self.frame_id
            self._decode_q.put((fid, item_seq, step, t_sim, cam, rs[cam].render().copy()))

    def _decode(self):
        while True:
            job = self._decode_q.get()
            if job is None:
                return
            fid, item_seq, step, t_sim, cam, rgb = job
            png = self.out / "frames" / f"{fid:06d}_{cam}.png"
            h, w = rgb.shape[:2]
            res, png_sha, thumb = self._pool.submit(_decode_job, rgb, fid, cam, str(png)).result()
            row = {
                "item_seq": item_seq,
                "frame_id": fid,
                "camera": cam,
                "step": step,
                "t_sim": t_sim,
                "width": w,
                "height": h,
                "status": res["status"],
                "texts": res["texts"],
                "codes": res["codes"],
                "errors": res["errors"],
                "ms": res["ms"],
                "png": png.relative_to(self.out).as_posix(),
                "png_sha256": png_sha,
            }
            self.ops.write("decode", **row)
            self.tevent("decode", frame_id=fid, data={k: row[k] for k in ("item_seq", "camera", "status", "texts")})
            scan = {k: row[k] for k in ("frame_id", "item_seq", "camera", "status", "texts", "t_sim")}
            with self._lock:
                self._jpeg.setdefault(fid, {})[cam] = thumb
                if self.item_open and item_seq == self.item_seq:  # a late result never lands in a newer item's view
                    self.scans.append(scan)

    # ---- gateway-facing reads ------------------------------------------------------------------------------
    def observe(self):
        with self._lock:
            fid = next(reversed(self._frames), 0)
            if fid and self._frames[fid][0] != self.item_seq:
                fid = 0
            obs = {
                "v": protocol.VERSION,
                "session": self.challenge,
                "source": self.source,
                "clock": "continuous",
                "running": not self._stop.is_set(),
                "paused": self.paused,
                "estop": bool(self.sim.estop),
                "standby": self.standby,
                "lag_ms": round(max(0.0, self.lag["max_s"]) * 1000, 1),
                "frame_id": fid,
                "frame_t_sim": self._frames[fid][1] if fid else 0.0,
                "item_seq": self.item_seq,
                "item_open": self.item_open,
                "item_t": round(self.sim.t - self.item_t0, 2) if self.item_open else 0.0,
                "busy": self.busy or bool(self._q),
                "alarms": list(dict.fromkeys(self.alarms + (["vacuum_low"] if self._vacuum_low() else []))),
                "queue": [c["cmd_id"] for c in self._q],
                # only this item's receipts: an old "done" must never look like the answer to a new click
                "receipts": [r for r in self.receipts if r["item_seq"] == self.item_seq],
                "scans": [
                    s
                    for s in self.scans
                    if s["item_seq"] == self.item_seq
                    and (self.item_open or (self.item_seq, s["frame_id"]) in self.reads.published)
                ],
                "prior_codes": self.reads.before(self.item_seq),
                "routes": {"table": dict(self.routes), "outlets": list(protocol.OUTLETS)},
                **self.status,
            }
            protocol.check_obs(obs)
            if self.item_open:
                self.reads.publish(self.item_seq, obs["scans"], self.ops)
        return obs

    def _vacuum_low(self):
        return bool(self.sim.holding["left"] and min(self.sim.p) < 0.6 * P_SUPPLY)

    def frame(self, frame_id, cam):
        with self._lock:
            return self._jpeg.get(frame_id, {}).get(cam)

    def set_view(self, cam):
        if cam in VIEWS:
            self.view = cam


def public_history(path):
    """Project only operator-visible events from the closed log, never the plant or session metadata."""
    fields = {
        "receipt": ("seq", "item_seq", "t_sim", "cmd_id", "skill", "status", "reason"),
        "decode": ("item_seq", "t_sim", "camera", "frame_id", "status", "texts"),
        "item_end": ("item_seq", "t_sim", "reason"),
        "estop": ("reason",),
    }
    history = []
    with path.open() as lines:
        for line in lines:
            row = json.loads(line)
            kind = row["kind"]
            if kind == "command":
                cmd = row["cmd"]
                if not isinstance(cmd.get("skill"), str) or cmd["skill"] not in protocol.SKILLS:
                    continue
                args = cmd.get("args")
                names = protocol.SKILLS[cmd["skill"]]
                selected = {k: args[k] for k in names if isinstance(args, dict) and k in args}
                history.append(
                    dict(
                        kind=kind,
                        seq=row["seq"],
                        t_sim=row["t_sim"],
                        skill=cmd["skill"],
                        args=selected,
                        cmd_id=cmd.get("cmd_id"),
                        item_seq=row["item_seq"],
                    )
                )
            elif kind in fields:
                history.append({"kind": kind, **{k: row[k] for k in fields[kind]}})
    return history


def run_batch(
    parcels,
    routes,
    out,
    *,
    port=0,
    source="unverified",
    realtime=1.0,
    record=True,
    heartbeat_s=None,
    item_timeout=180.0,
    batch_timeout=5400.0,
    idle_end_s=60.0,
    seed_sha256=None,
    register_sha256=None,
    plant_hook=None,
    on_ready=None,
    seen_cmd_ids=(),
    prior_codes=(),
    standby=False,
    result_hold_s=0.0,
    ax_reply=False,
    support=False,
    line=None,
):
    """Run one batch behind the HTTP gateway until every parcel had an item and it closed, the batch times out, or
    no new item opens for idle_end_s after the last one closed. Operators (browser, Skydive, baseline.py) all use
    the same HTTP endpoints. on_ready(url) is called once the gateway listens. Returns batch.json as a dict."""
    if type(support) is not bool:
        raise ValueError("support must be boolean")
    _check_line(line, parcels, prior_codes, seen_cmd_ids, standby, record, realtime)
    if line is not None and (ax_reply or result_hold_s):
        raise ValueError("continuous line cannot use single-window result options")
    import server

    if ax_reply and (not record or source != "unverified" or result_hold_s != 45 or len(parcels) != 1 or not standby):
        raise ValueError("local reply requires a single unverified standby demo with 45 s hold")

    st = Station(
        parcels,
        routes,
        out,
        source=source,
        record=record,
        realtime=realtime,
        heartbeat_s=heartbeat_s,
        item_timeout=item_timeout,
        seed_sha256=seed_sha256,
        register_sha256=register_sha256,
        plant_hook=plant_hook,
        seen_cmd_ids=seen_cmd_ids,
        prior_codes=prior_codes,
        standby=standby,
        support=support,
        line=line,
    )
    httpd = server.serve(st.observe, st.frame, st.submit, st.beat, st.set_view, port=port)
    url = f"http://127.0.0.1:{httpd.server_address[1]}/"
    st.ops.write("gateway", url=url)
    st.start()
    t0, reason, last_close = time.monotonic(), "complete", time.monotonic()
    try:
        if on_ready:
            on_ready(url)
        while True:
            time.sleep(0.1)
            if st.sim.estop and not st.busy and source == "script" and not st._terminal:
                st._terminal = "script_estop"
            if st._terminal and st.sim.estop:
                reason = st._terminal
                time.sleep(0.5)  # allow polling clients to collect the terminal failure
                break
            if st.item_open:
                last_close = time.monotonic()
            elif st.item_seq >= len(parcels):
                # Keep the final receipt available to polling clients while the takeaway belt clears.
                if time.monotonic() - last_close >= 3.0 and st._outlets_ready():
                    break
            elif time.monotonic() - last_close > idle_end_s:
                reason = "idle"
                break
            if time.monotonic() - t0 > batch_timeout:
                reason = "batch_timeout"
                break
    except KeyboardInterrupt:
        reason = "aborted"
    except Exception:
        reason = "aborted"
        raise
    finally:
        handler = httpd.RequestHandlerClass
        handler.read_only = True
        try:
            result = st.stop(reason)
            if result_hold_s and st.item_seq and reason == "complete":
                completed = {"source": st.source, "history": public_history(st.ops.path)}
                if ax_reply:
                    completed["ax_reply"] = True
                handler.completed = completed
                time.sleep(result_hold_s)
        finally:
            httpd.shutdown()
            httpd.server_close()
    return result


def check_layout(parcels, line=None):
    """Check the supplied layout without moving or reordering the load."""
    if line is not None:
        if line != LINE or len(parcels) != 30:
            raise ValueError("invalid continuous layout")
        scene.check_line_layout(parcels, line)
        return
    span = sorted((p.pos[0] - p.size[0] / 2, p.pos[0] + p.size[0] / 2, p.name) for p in parcels)
    lo, hi = scene.ZONES[0][1], scene.STOP_X
    for a, b in zip(span, span[1:], strict=False):
        if b[0] < a[1] + 0.01:
            raise ValueError(f"parcels {a[2]} and {b[2]} overlap on the belt")
    for x0, x1, name in span:
        if x0 < lo or x1 > hi:
            raise ValueError(f"parcel {name} is off the belt ({x0:.2f}..{x1:.2f} not in {lo:.2f}..{hi:.2f})")


def load_input(path):
    """station_input.json -> list[scene.Parcel]. Only geometry, mass, friction and label images: no routes."""
    spec = json.loads(pathlib.Path(path).read_text())
    base = pathlib.Path(path).resolve().parent
    out = []
    for p in spec["parcels"]:
        labels = [
            scene.Label(lab["face"], str((base / lab["png"]).resolve()), tuple(lab["size"]), tuple(lab["offset"]))
            for lab in p.get("labels", [])
        ]
        kw = {k: p[k] for k in ("yaw", "friction") if k in p}
        if "pos" not in p:
            raise ValueError(f"parcel {p['name']} has no pos: supply the registered runner layout first")
        out.append(scene.Parcel(p["name"], tuple(p["size"]), p["mass"], tuple(p["pos"]), labels=labels, **kw))
    return out


def demo_input(out_dir):
    """A three-parcel development set (not a sample): two routed QR labels and one unlabeled parcel."""
    import zxingcpp

    out_dir = pathlib.Path(out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    parcels, codes = [], ["SA" + "".join(str(b % 10) for b in os.urandom(8)) for _ in range(2)]
    for i, (size, mass, code) in enumerate(
        [((0.21, 0.17, 0.09), 1.0, codes[0]), ((0.22, 0.16, 0.08), 1.0, codes[1]), ((0.25, 0.18, 0.10), 0.8, None)]
    ):
        labels = []
        if code:
            png = out_dir / f"label_{os.urandom(8).hex()}.png"
            img = zxingcpp.create_barcode(code, zxingcpp.BarcodeFormat.QRCode).to_image(scale=8)
            Image.fromarray(np.asarray(img)).convert("RGB").save(png)
            labels = [scene.Label("-z", str(png), (0.08, 0.08))]
        x = -0.84 - 0.44 * i
        parcels.append(
            scene.Parcel(
                f"d{i}_{os.urandom(3).hex()}", size, mass, (x, 0.0, scene.BELT_Z + size[2] / 2 + 1e-4), labels=labels
            )
        )
    routes = {codes[0]: "A", codes[1]: "C", "SA00000000": "B"}
    return parcels, routes


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--station-input", help="station_input.json from evaluation/ (default: 3-parcel dev set)")
    ap.add_argument("--window", action="store_true", help="macOS isolated app window for one standby demo")
    ap.add_argument("--ax-reply", action="store_true", help="local reply after sealing a window demo")
    ap.add_argument("--result-hold", type=float, default=0.0, help="seconds to show read-only single demo history")
    ap.add_argument("--line", choices=[LINE], help="single continuous registered input of 30 items")
    ap.add_argument("--support", action="store_true", help="fit instrumented forks for the entire run")
    ap.add_argument("--single", action="store_true", help="one labelled demo parcel")
    ap.add_argument("--standby", action="store_true", help="wait for start before feeding")
    ap.add_argument("--routes", help="public routes.json")
    ap.add_argument("--out", default=None)
    ap.add_argument("--port", type=int, default=8790)
    ap.add_argument("--source", default="unverified", choices=SOURCES)
    ap.add_argument("--no-record", action="store_true")
    ap.add_argument("--heartbeat", type=float, default=None, help="safe stop after this many s without a poll")
    ap.add_argument("--item-timeout", type=float, default=180.0)
    ap.add_argument("--idle-end", type=float, default=600.0)
    ap.add_argument("--register-sha256")
    ap.add_argument("--seed-sha256")
    a = ap.parse_args(argv)
    out = pathlib.Path(a.out or ROOT / "cockpit" / "out" / "batches" / time.strftime("%Y%m%d-%H%M%S"))
    if a.line and (
        not a.station_input
        or not a.routes
        or a.single
        or a.standby
        or a.window
        or a.no_record
        or a.result_hold
        or a.ax_reply
    ):
        ap.error("--line requires --station-input and --routes without demo or standby options")
    if a.ax_reply and (not a.window or a.source != "unverified" or a.result_hold != 45 or a.no_record):
        ap.error("--ax-reply needs a recorded --window --source unverified --result-hold 45")
    if a.window:
        if sys.platform != "darwin" or not pathlib.Path("/Applications/Google Chrome.app").is_dir():
            ap.error("--window requires Google Chrome on macOS")
        if not (0 < a.idle_end <= 3600 and 0 < a.item_timeout <= 3600):
            ap.error("--window needs positive finite timeouts up to one hour")
        a.single = a.standby = True
        if a.heartbeat is None:
            a.heartbeat = 2.0
    if not 0 <= a.result_hold <= 600 or (a.result_hold and not a.single):
        ap.error("--result-hold needs --single or --window and 0 to 600 seconds")
    if a.single and a.station_input:
        ap.error("--single is for the built-in demo only")
    if a.station_input:
        parcels = load_input(a.station_input)
        routes = json.loads(pathlib.Path(a.routes).read_text())
    else:
        parcels, routes = demo_input(ROOT / "cockpit" / "out" / "labels")
        if a.single:
            parcels = parcels[:1]
    window = None

    def ready(url):
        nonlocal window
        print(f"cockpit: {url}  batch: {out}", flush=True)
        if a.window:
            from urllib.parse import urlsplit

            window = subprocess.Popen(
                ["/usr/bin/swift", str(ROOT / "cockpit/window.swift"), str(urlsplit(url).port)],
                stdin=subprocess.PIPE,
            )

    try:
        summary = run_batch(
            parcels,
            routes,
            out,
            port=a.port,
            standby=a.standby,
            support=a.support,
            line=a.line,
            result_hold_s=a.result_hold,
            ax_reply=a.ax_reply,
            source=a.source,
            record=not a.no_record,
            heartbeat_s=a.heartbeat,
            item_timeout=a.item_timeout,
            idle_end_s=a.idle_end,
            seed_sha256=a.seed_sha256,
            register_sha256=a.register_sha256,
            on_ready=ready,
        )
    finally:
        if window:
            window.stdin.close()
            try:
                window.wait(timeout=10)
            except subprocess.TimeoutExpired:
                print("Chrome helper still awaiting isolated profile cleanup", file=sys.stderr)
    print(json.dumps(summary, indent=1))
    return 0


if __name__ == "__main__":
    sys.exit(main())
