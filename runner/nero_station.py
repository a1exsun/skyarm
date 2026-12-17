"""Local NERO development cell. One a02 arrival, one script intent, no automatic retry."""

import argparse
import hashlib
import io
import json
import os
import queue
import subprocess
import sys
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
    def __init__(self, folder, scene, drive):
        self.folder = folder
        self.station = nero.Station(scene)
        self.gate = feed_sense.RampGate(**drive)
        self.box = Mailbox()
        self.panel = nero_live.LivePanel(source="script", submit=self.box.submit)
        channels = "t speed phase ctrl qpos qvel xpos xquat actuator_force warnings niter sample_step distances"
        self.log = {k: [] for k in channels.split()}
        self.hit = {k: [] for k in "step index geom flex elem vert dist pos frame force friction solref solimp".split()}
        self.report = dict(
            source="script", score=False, identity="unverified", events=[], first_control=None, drive=drive
        )
        self.baseline = None
        self.stable = True
        self.curtain = []

    def step(self, phase):
        gate = self.gate
        k = gate.step
        data = self.station.data
        for key, value in dict(
            t=data.time,
            speed=gate.speed,
            phase=phase,
            ctrl=data.ctrl.copy(),
            qpos=data.qpos.copy(),
            qvel=data.qvel.copy(),
        ).items():
            self.log[key].append(value)
        receipt = feed_trial.advance(self.station, gate)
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
        frame = self.station.trigger("feed_top", 1280, 800)
        args = publish_args(frame, gate.receipt() | dict(distances=gate.distances.tolist()), captured)
        stem = self.folder / f"shot{frame['shot']}"
        save(stem.with_suffix(".npz"), args["packet"])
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
        self.panel.publish(**self.expose())
        self.archive_display()
        self.baseline = self.gate.distances.copy()

    def move(self, key, solution, pose):
        side, park, stroke = solution
        self.report["side"] = side
        data = self.station.data
        for phase, q, opening, loaded in nero_pick.commands(park, stroke):
            if self.box.stop.is_set() or not self.panel.allowed(key):
                return "interrupted"
            if self.report["first_control"] is None:
                self.report["first_control"] = self.gate.step
            self.station.command(side, q, opening)
            self.step(phase)
            fingers = [data.joint(f"{side}_gripper_joint{i}").qpos[0] for i in (1, 2)]
            force = data.actuator(f"{side}_gripper").force[0]
            fault = nero_pick.alarm(self.station.encoders(side), fingers, force, q, pose["width"], loaded)
            if fault:
                return fault
        self.report["trajectory_end"] = self.gate.step
        sample = self.expose()
        passed = self.panel.postcheck(key, **sample)
        if self.panel.frame == sample["trigger"]:
            self.archive_display()
        return "completed" if passed else "review_rejected"

    def execute(self, cmd):
        key = cmd["id"]
        for _ in range(self.gate.every):
            if self.box.stop.is_set():
                return "interrupted"
            self.step("recheck")
        sample = self.expose()
        good = self.panel.recheck(key, **sample, continuous=self.stable)
        if self.panel.frame == sample["trigger"]:
            self.archive_display()
        if not good:
            return "review_rejected"
        if cmd["action"] == "refresh":
            return "completed"
        review = self.panel.reviewed(key)
        if not review or review["click"] != cmd["point"]:
            return "interlock"
        checks, solution = nero_pick.plan(review)
        self.report.update(reach=checks, review=review)
        if solution is None:
            return "unreachable"
        return self.move(key, solution, review["pose"])

    def supervise(self, client):
        deadline = time.monotonic() + 10
        while time.monotonic() < deadline:
            if self.box.stop.is_set():
                return "interrupted"
            if client.poll() is not None:
                return "script_exit"
            try:
                issued, cmd = self.box.pending.get_nowait()
            except queue.Empty:
                for _ in range(self.gate.every):
                    self.step("review")
                time.sleep(0.01)
                continue
            self.report.update(request=cmd, received=issued, dequeue_step=self.gate.step)
            reason = "execution"
            try:
                reason = "stale" if time.monotonic() - issued > 2 else self.execute(cmd)
            finally:
                status = "done" if reason == "completed" else "failed"
                self.report["delivered"] = self.panel.finish(cmd["id"], status, reason)
            return reason
        return "timeout"

    def serve(self):
        with nero_panel.gateway(self.panel) as httpd, (self.folder / "client.jsonl").open("xb") as log:
            thread = threading.Thread(target=httpd.serve_forever, args=(0.05,), daemon=True)
            thread.start()
            try:
                port = httpd.server_port
                print(f"script http://127.0.0.1:{port}/", flush=True)
                with subprocess.Popen(
                    [sys.executable, "-IB", HERE / "nero_client.py", str(port)],
                    stdin=subprocess.DEVNULL,
                    stdout=log,
                    stderr=subprocess.STDOUT,
                    cwd=self.folder,
                ) as client:
                    try:
                        result = self.supervise(client)
                        if self.box.emergency:
                            self.panel.finish(self.box.emergency["id"], "done", "completed")
                        self.report["client_exit"] = client.wait(timeout=3)
                        return result
                    finally:
                        if client.poll() is None:
                            client.kill()
            finally:
                httpd.shutdown()
                thread.join()

    def archive_trace(self):
        data = self.station.data
        record(self.folder / "receipts.json", self.curtain)
        arrays = {k: np.asarray(v) for k, v in self.log.items()} | {
            "contact_" + k: np.asarray(v) for k, v in self.hit.items()
        }
        arrays.update(final_qpos=data.qpos, final_qvel=data.qvel, final_t=data.time)
        with io.BytesIO() as buf:
            np.savez_compressed(buf, **arrays)
            save(self.folder / "trace.npz", buf.getvalue())
        self.report.update(
            steps=self.gate.step,
            receipts=self.panel.events,
            files={p.name: feed_trial.digest(p) for p in self.folder.iterdir() if p.is_file()},
        )
        record(self.folder / "report.json", self.report)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--case", choices=("cube", "offset", "edge", "pair", "large"), required=True)
    case = parser.parse_args().case
    os.umask(0o077)
    root = feed_trial.OUT / "a02"
    raw = (root / "plan.json").read_bytes()
    plan = json.loads(raw)
    scene = (root / case / "scene.xml").read_bytes()
    if digest(raw) != PIN or digest(scene) != plan["scenes"][case] or plan["stock"] != nero.MANIFEST:
        raise ValueError("a02 registration changed")
    folder = HERE / "out" / f"nero-{time.time_ns()}"
    folder.mkdir(parents=True)
    print(folder, flush=True)
    save(folder / "scene.xml", scene)
    record(
        folder / "intent.json",
        dict(
            source="script",
            case=case,
            drive=plan["drives"][case],
            plan=PIN,
            stock=nero.MANIFEST,
            xml=digest(scene),
            code={
                str(p): feed_trial.digest(p)
                for p in [
                    Path(__file__),
                    HERE / "nero_client.py",
                    *[
                        Path(x.__file__)
                        for x in (
                            nero,
                            nero_pick,
                            feed_sense,
                            feed_trial,
                            belt_pose,
                            belt_select,
                            nero_live,
                            nero_panel,
                        )
                    ],
                ]
            },
        ),
    )
    cell = Cell(folder, scene.decode(), plan["drives"][case])
    cell.report["status"] = "interrupted"
    try:
        cell.arrive()
        cell.report["status"] = cell.serve()
    finally:
        cell.archive_trace()
    print(cell.report["status"], flush=True)
    return int(cell.report["status"] != "completed" or cell.report["client_exit"] != 0 or not cell.report["delivered"])


if __name__ == "__main__":
    sys.exit(main())
