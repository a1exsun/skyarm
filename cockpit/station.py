"""Station bridge: the only cockpit module that holds the Sim (plant role).

Threads
  physics  steps the Sim continuously, paced to the wall clock (t0 + step*dt), and runs one skill at a time from the
           command queue. Skills step the Sim themselves, so thinking time, skill time and belt stops all advance the
           same clock. A slow frame never blocks it: rendering works on a private MjData copied at a step boundary.
  render   10 Hz: copies the state at a step boundary (mj_copyData into a private MjData, then mj_kinematics and
           mj_camlight there, never on the live d), renders the top view (plus depth for point picking) and the
           selected view as JPEG; renders triggered scan frames at full scanner resolution.
  decode   pixels of scan frames -> perception.decoder.decode; results are tagged with the item they were shot for.

The gateway (server.py, policy role) only sees observe(), frame() and submit(). Truth never leaves this module: the
observation is checked against protocol.OBS before it is returned.
Known in-process bypass: server code could still reach this object through submit.__self__; the browser and the
out-of-process baseline cannot (they only see HTTP). See README.md.

Usage: sim/.venv/bin/python cockpit/station.py --station-input FILE --routes FILE [--port 8765] [--source unverified]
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
import sys
import threading
import time

import numpy as np

ROOT = pathlib.Path(__file__).resolve().parent.parent
for _p in (ROOT, ROOT / "sim", ROOT / "telemetry", ROOT / "cockpit"):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

import mujoco  # noqa: E402
import protocol  # noqa: E402
import scene  # noqa: E402
import skills  # noqa: E402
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

    def close(self):
        with self.lock:
            self.f.close()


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
    ):
        if source not in SOURCES:
            raise ValueError(f"source must be one of {SOURCES}, got {source!r}")
        self.out = pathlib.Path(out)
        self.out.mkdir(parents=True, exist_ok=False)
        (self.out / "frames").mkdir()
        self.routes = {str(k): str(v) for k, v in routes.items()}
        self.source, self.realtime, self.heartbeat_s, self.item_timeout = source, realtime, heartbeat_s, item_timeout
        self.plant_hook = plant_hook
        self.challenge = os.urandom(16).hex()
        self.sim = sim = Sim(parcels, seed_sha256=seed_sha256, clock="continuous")
        self.cell = skills.Cell(sim)
        self.m, self.dt = sim.model, sim.model.opt.timestep
        self.ops = OpsLog(self.out / "ops.jsonl")
        self.rec = None
        if record:
            meta = sim.meta()
            self.rec = Recorder(
                sim.model,
                sim.data,
                self.out / "telemetry",
                belts=meta["belts"],
                cameras=meta["cameras"],
                model_xml=meta["model_xml"],
                asset_files=meta["asset_files"],
                seed_sha256=seed_sha256,
                clock="continuous",
            )
            sim.add_step_callback(self.rec.on_step)  # first, so an Abort raised below never skips a recorded row
            sim.add_event_sink(self._sink)
        sim.add_step_callback(self._on_step)
        # Skills run in their own thread and wait for the physics thread to advance instead of stepping
        # themselves, so planning time is simulated time too (arms hold their last target meanwhile).
        self._real_step = sim.step
        sim.step = self._step_proxy  # instance attribute: Sim.wait and Sim.run_until call self.step
        self._cv = threading.Condition()
        self._waiters = 0
        self._skill_abort = False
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
        )
        self._tev = collections.deque()  # telemetry events from other threads, emitted by the physics thread
        self.tevent("mode", data={"batch": "start", "register_sha256": register_sha256, "session": self.challenge})

        # command plane
        self._lock = threading.Lock()
        self._q: collections.deque = collections.deque()
        self._seen: set[str] = set()
        self.receipts: collections.deque = collections.deque(maxlen=12)
        self._abort = False
        self.busy = False
        # item lifecycle
        self.item_seq, self.item_open, self.item_t0, self.item_token = 0, False, 0.0, None
        self._ready = 0
        self._gauge = None  # (length, height) from the infeed gauge for the open item
        self.held: dict = {"left": None, "right": None}  # sensor-side estimates of what each arm carries
        # frames
        self.frame_id = 0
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
        if self.rec is not None:
            self._tev.append((kind, fields))

    def _sink(self, step, t_sim, kind, fields):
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
        for fn in (self._physics, self._skills, self._render, self._decode):
            t = threading.Thread(target=fn, name=fn.__name__.strip("_"), daemon=True)
            t.start()
            self._threads.append(t)
        return self

    def stop(self, reason="complete"):
        """End the batch: close the open item, mark the end in telemetry, close the recorder, then the ops log."""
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
            "valid": not self.lag["invalid"] and self.realtime == 1.0 and self.paused_s == 0,
            "invalid_reason": self.lag["reason"],
            "end_reason": reason,
            "lag_max_s": self.lag["max_s"],
            "paused_s": self.paused_s,
            "belt_stopped_s": self.belt_stopped_s,
            "estops": self.estops,
            "items": self.item_seq,
            "steps": self.sim.step_count,
            "t_sim": self.sim.t,
            "wall_s": time.monotonic() - (self.wall_start or time.monotonic()),
            "ops_lines": lines,
            "ops_sha256": sha256_file(self.out / "ops.jsonl"),
            "telemetry_manifest_sha256": manifest_sha,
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
            elif lag > 0:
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
            self.estops += 1
            self._skill_abort = self.busy
        if self._waiters:
            with self._cv:
                self._cv.notify_all()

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

    def _items(self):
        sim = self.sim
        s = sim.sensors()
        if self.item_open:
            if self.item_timeout and sim.t - self.item_t0 > self.item_timeout:
                self._close_item("timeout")
            return
        at_stop = 0 <= s["eye_stop"] < scene.EYE_STOP_IN + 0.004
        if at_stop and sim.belt_cmd[2] == 0 and s["belt_speed"][2] == 0:
            self._ready += 1
        else:
            self._ready = 0
        if self._ready * 50 * self.dt >= ITEM_READY_S:
            self._ready = 0
            with self._lock:
                self.item_seq += 1
                self.item_open, self.item_t0, self.item_token = True, sim.t, os.urandom(16).hex()
                self._gauge = sim.lengths.pop(0) if sim.lengths else None
                self.scans = []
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
        hb = self.heartbeat_s
        if hb and self._last_beat is not None and not self.sim.estop and time.monotonic() - self._last_beat > hb:
            self.ops.write("estop", reason="link_lost", step=self.sim.step_count)
            self._abort = True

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
                elif sim.estop and skill != "reset":
                    cmd, why = None, "estop_active"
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
            "item_seq": self.item_seq,
            "skill": str(shown.get("skill")),
        }
        if cmd is None:
            return self._receipt(stub, "rejected", why)
        if cmd["skill"] == "estop":
            self.ops.write("estop", reason="operator", step=sim.step_count)
            return self._receipt(cmd, "done", "estop_requested")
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
        self.receipts.appendleft(r)
        self.ops.write("receipt", **r)
        self.tevent("receipt", plan_id=r["cmd_id"] or None, data={k: r[k] for k in ("skill", "status", "reason")})
        return r

    def _execute(self, cmd):
        if cmd["skill"] != "reset" and (cmd["item_seq"] != self.item_seq or (not self.item_open and cmd["item_seq"])):
            return self._receipt(cmd, "dropped", "item_closed")
        self.busy = True
        self._receipt(cmd, "running", "")
        try:
            ok, why = getattr(self, "_sk_" + cmd["skill"])(cmd, **cmd["args"])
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

    # ---- skills (physics thread) ---------------------------------------------------------------------------
    def _est(self, side):
        e = self.held[side]
        return e if e is not None else None

    def _sk_pick(self, cmd, cam, u, v, yaw_deg):
        depth = self._depth.get(cmd["frame_id"])
        if depth is None:
            return False, "frame_evicted"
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
        if h < 0.01:
            return False, f"surface {h * 1000:.0f} mm above belt"
        length = self._gauge[0] if self._gauge else 0.0
        est = skills.Estimate(np.array([p[0], p[1], p[2] - h / 2]), np.array([length, 0.0, h]), "operator_point")
        yaw = np.deg2rad(yaw_deg)
        ok, why = self.cell.suction_pick(est, 0.0, yaw)
        self.held["left"] = est if ok else None
        return ok, why

    def _sk_release(self, cmd):
        self.cell.suction_release()
        self.held["left"] = None
        return True, "valve_off"

    def _sk_scan(self, cmd):
        est = self.held["left"]
        if est is None or min(self.sim.p) < 0.6 * P_SUPPLY:
            return False, "left_not_holding"
        if not skills.scan_bottom(self.sim, self.cell, None, est, 0.0):
            return False, "scan_pose_unreachable"
        snap = mujoco.MjData(self.m)
        step = self.copy_state(snap)
        if step is None:
            return False, "snapshot_timeout"
        self._scan_q.put((self.item_seq, step, step * self.dt, snap))
        return True, "triggered"

    def _sk_place(self, cmd, arm, outlet):
        sim = self.sim
        if arm == "left":
            est = self.held["left"]
            if est is None:
                return False, "left_not_holding"
            ok = skills.place_left(sim, self.cell, est, 0.0, outlet)
            self.held["left"] = None if ok else est
            return ok, "placed" if ok else "place_failed"
        held = self.held["right"]
        if held is None:
            return False, "right_not_holding"
        if abs(scene.OUTLETS[outlet][2]) > 1e-9:
            return False, "right_arm_cannot_reach_outlet"
        ok = skills.place_right(sim, self.cell, held[0], held[1], outlet)
        self.held["right"] = None if ok else held
        return ok, "placed" if ok else "place_failed"

    def _sk_handover(self, cmd):
        est = self.held["left"]
        if est is None:
            return False, "left_not_holding"
        if est.size[0] <= 0:
            return False, "no_gauge_length"
        ok, off = skills.handover(self.sim, self.cell, est, 0.0)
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
            self.held["right"] = None
        return True, "moved"

    def _sk_rotate(self, cmd, deg):
        p, R = self.cell.tcp_cmd("left")
        a = np.deg2rad(deg)
        Rz = np.array([[np.cos(a), -np.sin(a), 0], [np.sin(a), np.cos(a), 0], [0, 0, 1.0]])
        ok = self.cell.move_l("left", p, R @ Rz, speed=0.15)
        return ok, "rotated" if ok else "unreachable"

    def _sk_flip(self, cmd):
        if self.held["right"] is None:
            return False, "right_not_holding"
        ok = skills.pitch_down(self.sim, self.cell)
        return ok, "pitched" if ok else "unreachable"

    def _sk_jog(self, cmd, arm, dx_mm, dy_mm, dz_mm):
        p, R = self.cell.tcp_cmd(arm)
        ok = self.cell.move_l(arm, p + np.array([dx_mm, dy_mm, dz_mm]) / 1000, R, speed=0.05)
        return ok, "moved" if ok else "unreachable"

    def _sk_home(self, cmd, arm):
        p, R = self.cell.tcp_cmd(arm)
        if p[2] < 1.05:
            self.cell.move_l(arm, [p[0], p[1], 1.05], R)
        q0 = self.sim.data.ctrl[self.sim.arm_act[arm]].copy()
        q1 = np.array(scene.HOME[arm])
        self.sim.set_traj(arm, [max(0.6, 1.875 * float(np.max(np.abs(q1 - q0))) / skills.V_JOINT)], [q1])
        ok = self.cell.wait_arms()
        return ok, "home" if ok else "interrupted"

    def _sk_item_done(self, cmd):
        self._close_item("operator")
        return True, "closed"

    def _sk_reset(self, cmd):
        sim = self.sim
        if not sim.estop:
            return True, "not_stopped"
        sim.estop, sim.plc_auto, sim.supply = False, True, True
        for s in ("left", "right"):  # hold where the arms are; the operator re-plans from fresh frames
            q = sim.arm_q(s)
            sim.traj[s] = None
            sim.data.ctrl[sim.arm_act[s]] = q
        with self._lock:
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
                self.frame_id += 1
                fid = self.frame_id
                self._frames[fid] = (self.item_seq, step * self.dt)
                self._jpeg[fid], self._depth[fid] = jpeg, depth
                for old in [k for k in self._jpeg if k <= fid - KEEP_FRAMES]:
                    self._jpeg.pop(old, None)
                    self._depth.pop(old, None)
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
                if item_seq == self.item_seq:  # a late result never lands in a newer item's view
                    self.scans.append(scan)

    # ---- gateway-facing reads ------------------------------------------------------------------------------
    def observe(self):
        with self._lock:
            fid = max((k for k, v in self._frames.items() if v[0] == self.item_seq), default=0)
            obs = {
                "v": protocol.VERSION,
                "session": self.challenge,
                "source": self.source,
                "clock": "continuous",
                "running": not self._stop.is_set(),
                "paused": self.paused,
                "estop": bool(self.sim.estop),
                "lag_ms": round(max(0.0, self.lag["max_s"]) * 1000, 1),
                "frame_id": fid,
                "frame_t_sim": self._frames[fid][1] if fid else 0.0,
                "item_seq": self.item_seq,
                "item_open": self.item_open,
                "item_t": round(self.sim.t - self.item_t0, 2) if self.item_open else 0.0,
                "busy": self.busy or bool(self._q),
                "queue": [c["cmd_id"] for c in self._q],
                "receipts": list(self.receipts),
                "scans": [s for s in self.scans if s["item_seq"] == self.item_seq],
                "routes": {"table": dict(self.routes), "outlets": list(protocol.OUTLETS)},
                **self.status,
            }
        protocol.check_obs(obs)
        return obs

    def frame(self, frame_id, cam):
        with self._lock:
            return self._jpeg.get(frame_id, {}).get(cam)

    def set_view(self, cam):
        if cam in VIEWS:
            self.view = cam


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
):
    """Run one batch behind the HTTP gateway until every parcel had an item and it closed, the batch times out, or
    no new item opens for idle_end_s after the last one closed. Operators (browser, Skydive, baseline.py) all use
    the same HTTP endpoints. on_ready(url) is called once the gateway listens. Returns batch.json as a dict."""
    import server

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
    )
    httpd = server.serve(st.observe, st.frame, st.submit, st.beat, st.set_view, port=port)
    url = f"http://127.0.0.1:{httpd.server_address[1]}/"
    st.ops.write("gateway", url=url)
    st.start()
    if on_ready:
        on_ready(url)
    t0, reason, last_close = time.monotonic(), "complete", time.monotonic()
    try:
        while True:
            time.sleep(0.1)
            if st.item_open:
                last_close = time.monotonic()
            elif st.item_seq >= len(parcels):
                break
            elif time.monotonic() - last_close > idle_end_s:
                reason = "idle"
                break
            if time.monotonic() - t0 > batch_timeout:
                reason = "batch_timeout"
                break
    except KeyboardInterrupt:
        reason = "aborted"
    finally:
        httpd.shutdown()
    return st.stop(reason)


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
        out.append(scene.Parcel(p["name"], tuple(p["size"]), p["mass"], tuple(p["pos"]), labels=labels, **kw))
    return out


def demo_input(out_dir):
    """A three-parcel development set (not a sample): two routed QR labels and one unlabeled parcel."""
    import zxingcpp

    out_dir = pathlib.Path(out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    parcels, codes = [], ["SA" + "".join(str(b % 10) for b in os.urandom(8)) for _ in range(2)]
    for i, (size, mass, code) in enumerate(
        [((0.30, 0.22, 0.11), 1.5, codes[0]), ((0.22, 0.16, 0.08), 1.0, codes[1]), ((0.25, 0.18, 0.10), 0.8, None)]
    ):
        labels = []
        if code:
            png = out_dir / f"label_{os.urandom(8).hex()}.png"
            img = zxingcpp.create_barcode(code, zxingcpp.BarcodeFormat.QRCode).to_image(scale=8)
            Image.fromarray(np.asarray(img)).convert("RGB").save(png)
            labels = [scene.Label("-z", str(png), (0.08, 0.08))]
        x = -1.75 + 0.45 * i if i < 2 else -1.0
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
    if a.station_input:
        parcels = load_input(a.station_input)
        routes = json.loads(pathlib.Path(a.routes).read_text())
    else:
        parcels, routes = demo_input(ROOT / "cockpit" / "out" / "labels")
    summary = run_batch(
        parcels,
        routes,
        out,
        port=a.port,
        source=a.source,
        record=not a.no_record,
        heartbeat_s=a.heartbeat,
        item_timeout=a.item_timeout,
        idle_end_s=a.idle_end,
        seed_sha256=a.seed_sha256,
        register_sha256=a.register_sha256,
        on_ready=lambda url: print(f"cockpit: {url}  batch: {out}", flush=True),
    )
    print(json.dumps(summary, indent=1))
    return 0


if __name__ == "__main__":
    sys.exit(main())
