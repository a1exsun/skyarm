"""Local NERO development cell base: one a02 arrival, no automatic retry. Page sessions drive it (nero_interactive)."""

import hashlib
import io
import json
import queue
import threading
import time
from pathlib import Path

import numpy as np

from cockpit import nero_live, nero_panel
from perception import belt_pose, belt_select
from sim import feed_sense, feed_trial, nero, nero_pick

HERE = Path(__file__).resolve().parent
PIN = "32289339462acb2070eae4227c99016918e6e8381837a7f8bca6a171ada60e6a"


def digest(raw):
    return hashlib.sha256(raw).hexdigest()


def save(path, raw):
    if sum(p.stat().st_size for p in path.parent.iterdir() if p.is_file()) + len(raw) > 298 * 2**20:
        raise ValueError("capture budget")
    with path.open("xb") as f:
        f.write(raw)


def record(path, obj):
    save(path, json.dumps(obj, allow_nan=False, indent=1).encode())


def changed(snapshot):
    return sorted(str(p) for p, body in snapshot.items() if not p.is_file() or p.read_bytes() != body)


class Pace:
    """One monotonic epoch for all phases, including review and camera work."""

    def __init__(self, clock=time.monotonic_ns, sleep=time.sleep):
        self.clock, self.sleep = clock, sleep
        self.start = None
        self.over = None
        self.count = 0
        self.peak = 0
        self.peak_at = None
        self.tripped = False

    def wait(self, k, phase=None):
        if k != self.count:
            raise ValueError("nonconsecutive step")
        if self.start is None:
            self.start = self.clock()
        target = self.start + k * 2_000_000
        now = self.clock()
        while now < target:
            self.sleep((target - now) / 1e9)
            now = self.clock()
        lag = now - target
        if self.peak_at is None or lag > self.peak:
            self.peak = lag
            self.peak_at = dict(step=k, phase=phase, ns=now)
        if lag <= 250_000_000:
            self.over = None
        elif self.over is None:
            self.over = target
        if lag > 500_000_000 or self.over is not None and target - self.over >= 250_000_000:
            self.tripped = True
            raise TimeoutError("clock_lag")
        self.count += 1
        return now


class ObservedPanel(nero_live.LivePanel):
    def __init__(self, **kwargs):
        super().__init__(**kwargs)
        self.heartbeats = []

    def state(self):
        with self.lock:
            result = super().state()
            self.heartbeats.append(time.monotonic_ns())
            return result


class Mailbox:
    def __init__(self):
        self.pending = queue.Queue(maxsize=1)
        self.stop = threading.Event()
        self.emergency = None

    def submit(self, cmd):
        if cmd["action"] == "estop":
            self.emergency = cmd
            self.stop.set()
            return True
        if self.stop.is_set() or cmd["action"] not in ("refresh", "pick_place"):
            return False
        try:
            self.pending.put_nowait((time.monotonic(), cmd))
            return True
        except queue.Full:
            return False


def publish_args(frame, receipt, captured):
    packet = nero_panel.exposure(frame)
    sha = digest(packet)
    header = dict(sha256=sha, shot=frame["shot"], t=frame["t"], geometry_t=frame["t"] - 0.002, receipt=receipt)
    prediction = dict(sha256=sha, pose=belt_pose.estimate(frame["rgb"], frame["depth"], frame["focal"]))
    return dict(
        packet=packet,
        prediction=prediction,
        trigger=frame["shot"],
        t_sim=frame["t"],
        captured=captured,
        header=header,
        select_ramp=belt_select.select_ramp,
        review=nero_pick.review,
    )


class Cell:
    source = "script"
    snapshot = {}

    def make_panel(self):
        return ObservedPanel(source="script", submit=self.box.submit)

    def __init__(self, folder, scene, drive):
        self.folder = folder
        compile_start = time.monotonic_ns()
        self.station = nero.Station(scene)
        compile_end = time.monotonic_ns()
        self.gate = feed_sense.RampGate(**drive)
        self.box = Mailbox()
        self.panel = self.make_panel()
        self.pace = Pace()
        channels = (
            "wall_ns end_ns t speed phase ctrl qpos qvel xpos xquat actuator_force warnings niter sample_step distances"
        )
        self.log = {k: [] for k in channels.split()}
        self.hit = {k: [] for k in "step index geom flex elem vert dist pos frame force friction solref solimp".split()}
        self.report = dict(
            source=self.source, score=False, identity="unverified", events=[], first_control=None, drive=drive
        )
        self.baseline = None
        self.stable = True
        self.curtain = []
        self.spans = [dict(name="compile", step=0, start_ns=compile_start, end_ns=compile_end)]

    def timed(self, name, fn, *args, **kwargs):
        start = time.monotonic_ns()
        try:
            return fn(*args, **kwargs)
        finally:
            self.spans.append(dict(name=name, step=self.gate.step, start_ns=start, end_ns=time.monotonic_ns()))

    def step(self, phase, control=None):
        gate = self.gate
        k = gate.step
        data = self.station.data
        self.pace.wait(k, phase)
        if self.box.stop.is_set():
            raise InterruptedError("interrupted")
        if control is not None:
            key, side, q, opening = control
            if not self.panel.allowed(key):
                raise InterruptedError("signal_lost" if self.panel.stopped else "stale")
            self.station.command(side, q, opening)
        wall = time.monotonic_ns()
        if control is not None:
            if self.report["first_control"] is None:
                self.report.update(first_control=k, first_control_ns=wall)
            self.report.update(last_control=k, last_control_ns=wall)
        for key, value in dict(
            wall_ns=wall,
            t=data.time,
            speed=gate.speed,
            phase=phase,
            ctrl=data.ctrl.copy(),
            qpos=data.qpos.copy(),
            qvel=data.qvel.copy(),
        ).items():
            self.log[key].append(value)
        receipt = feed_trial.advance(self.station, gate)
        self.report["last_step_end_ns"] = time.monotonic_ns()
        self.log["end_ns"].append(self.report["last_step_end_ns"])
        feed_trial.capture(self.station.model, data, k, self.log, self.hit)
        if k % gate.every == 0:
            self.curtain.append(receipt)
            self.log["sample_step"].append(k)
            self.log["distances"].append(gate.distances.copy())
            if self.baseline is not None:
                self.stable = (
                    self.stable
                    and gate.status == "stopped"
                    and bool(np.max(abs(gate.distances - self.baseline)) <= 0.001)
                )
        if data.warning.number.any():
            raise RuntimeError("solver warning")

    def expose(self):
        gate = self.gate
        if (gate.step - 1) % gate.every:
            raise ValueError("curtain not sampled on this step")
        captured = time.monotonic()
        frame = self.timed("render", self.station.trigger, "feed_top", 1280, 800)
        args = self.timed(
            "perception_packet", publish_args, frame, gate.receipt() | dict(distances=gate.distances.tolist()), captured
        )
        stem = self.folder / f"shot{frame['shot']}"
        self.timed("packet_write", save, stem.with_suffix(".npz"), args["packet"])
        record(stem.with_suffix(".json"), args["header"])
        self.report["events"].append(
            dict(
                shot=frame["shot"],
                sha256=args["header"]["sha256"],
                geometry_step=gate.step - 1,
                trigger_step=gate.step,
                delivery_step=gate.step,
                captured=captured,
                status=gate.status,
            )
        )
        return args

    def archive_display(self):
        for name, body in self.panel.images.items():
            save(self.folder / f"shot{self.panel.frame}-{name}.png", body)

    def arrive(self):
        for k in range(3746):
            self.step("feed")
            if self.gate.zero is not None and k - self.gate.zero >= 375:
                break
        self.report.update(stop_sample=self.gate.zero, brake_sample=self.gate.brake)
        self.timed("publish", self.panel.publish, **self.expose())
        self.timed("preview", self.archive_display)
        self.baseline = self.gate.distances.copy()

    def move(self, key, solution, review):
        pose = review["pose"]
        gate = self.gate
        session = self.panel.session
        watch = feed_sense.ReturnWatch(
            session, gate.step - 1, self.panel.frame, pose["width"], gate.receipt(), gate.distances
        )
        if watch.reason:
            self.report["watch_reason"] = watch.reason
            return "review_rejected"
        side, park, stroke = solution
        self.report["side"] = side
        data = self.station.data
        for phase, q, opening, loaded in nero_pick.commands(park, stroke):
            self.step(phase, (key, side, q, opening))
            fingers = [data.joint(f"{side}_gripper_joint{i}").qpos[0] for i in (1, 2)]
            force = data.actuator(f"{side}_gripper").force[0]
            fault = nero_pick.alarm(self.station.encoders(side), fingers, force, q, pose["width"], loaded)
            k = gate.step - 1
            if k % gate.every == 0:
                watch.observe(
                    session,
                    k,
                    phase,
                    gate.receipt(),
                    gate.distances,
                    float(fingers[0] - fingers[1]),
                    float(force),
                    fault is None,
                )
                if phase == "rest" and watch.status == "watching":
                    if not self.panel.request_return(key, k):
                        return "review_rejected"
                    self.report["request_step"] = k
                    watch.request()
                if watch.reason:
                    self.report["watch_reason"] = watch.reason
            if fault:
                return fault
        self.report["trajectory_end"] = self.gate.step
        sample = self.expose()
        h = sample["header"]
        _, rgb, depth, focal, _ = nero_panel.unpack(sample["packet"], sample["prediction"])
        final = self.timed("return_review", nero_pick.review, rgb, depth, focal, h["receipt"], click=review["click"])
        state = watch.review(session, k, h["shot"], h["t"], h["geometry_t"], nero_pick.return_centers(review, final))
        proof = dict(
            session=session,
            step=k,
            shot=h["shot"],
            samples=len(watch.samples),
            status=state,
            reason=watch.reason,
            lost_at=watch.lost_at,
            returned_at=watch.returned_at,
            opened=watch.opened,
        )
        self.report.update(watch=proof, return_review=final)
        passed = self.timed("postcheck", self.panel.postcheck, key, watch=proof, **sample)
        if self.panel.frame == sample["trigger"]:
            self.timed("preview", self.archive_display)
        return "reviewed" if passed and state == "review" else "review_rejected"

    def execute(self, cmd):
        key = cmd["id"]
        for _ in range(self.gate.every):
            if self.box.stop.is_set():
                return "interrupted"
            self.step("recheck")
        sample = self.expose()
        good = self.timed("recheck", self.panel.recheck, key, **sample, continuous=self.stable)
        if self.panel.frame == sample["trigger"]:
            self.timed("preview", self.archive_display)
        if not good:
            return "review_rejected"
        if cmd["action"] == "refresh":
            return "completed"
        review = self.panel.reviewed(key)
        if not review or review["click"] != cmd["point"]:
            return "interlock"
        checks, solution = self.timed("plan", nero_pick.plan, review)
        self.report.update(reach=checks, review=review)
        if solution is None:
            return "unreachable"
        return self.move(key, solution, review)

    def serve(self):
        raise RuntimeError("a page session must drive this cell")

    def archive_trace(self):
        data = self.station.data
        record(self.folder / "receipts.json", self.curtain)
        arrays = {k: np.asarray(v) for k, v in self.log.items()} | {
            "contact_" + k: np.asarray(v) for k, v in self.hit.items()
        }
        arrays.update(final_qpos=data.qpos, final_qvel=data.qvel, final_t=data.time, final_ctrl=data.ctrl)
        with io.BytesIO() as buf:
            np.savez_compressed(buf, **arrays)
            save(self.folder / "trace.npz", buf.getvalue())
        drift = changed(self.snapshot)
        self.report.update(
            clock=dict(
                epoch_ns=self.pace.start,
                peak_lag_ns=self.pace.peak,
                peak_at=self.pace.peak_at,
                spans=self.spans,
                paused=False,
                lag_tripped=self.pace.tripped,
            ),
            heartbeat_ns=self.panel.heartbeats,
            source_changes=drift,
            source_consistent=not drift,
            certified=False,
            steps=self.gate.step,
            receipts=self.panel.events,
            files={p.name: feed_trial.digest(p) for p in self.folder.iterdir() if p.is_file()},
        )
        record(self.folder / "report.json", self.report)
