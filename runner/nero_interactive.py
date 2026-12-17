"""One unverified NERO page session. No launcher, controller or automatic action."""

import argparse
import io
import json
import os
import queue
import sys
import threading
import time
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
FILES = {
    ROOT / group / name
    for group, names in {
        "runner": "nero_interactive.py nero_station.py",
        "cockpit": "nero_live.py nero_panel.py nero.html nero.js nero.css",
        "perception": "belt_pose.py belt_select.py",
        "sim": (
            "feed_trial.py feed_cell.py feed_sense.py mixed_feed.py nero.py nero_pick.py nero_press.py nero_trial.py"
        ),
    }.items()
    for name in names.split()
}
BEFORE = {p: p.read_bytes() for p in FILES} if __name__ == "__main__" else {}

from cockpit import nero_panel  # noqa: E402
from runner import nero_station as base  # noqa: E402


def command_fields(obj):
    """Keep only protocol fields. Never copy arbitrary JSON into a report."""
    if type(obj) is not dict:
        return {}
    fields = {}
    for name in ("id", "session"):
        token = obj.get(name)
        if type(token) is str and len(token) == 32 and all(c in "0123456789abcdef" for c in token):
            fields[name] = token
    for name in ("frame", "ack"):
        if type(obj.get(name)) is int:
            fields[name] = obj[name]
    if obj.get("action") in nero_panel.CLICK_ACTIONS.values():
        fields["action"] = obj["action"]
    if "point" in obj:
        point = obj["point"]
        if point is None or type(point) is list and len(point) == 2 and all(type(n) is int for n in point):
            fields["point"] = None if point is None else point.copy()
    return fields


class Page(base.ObservedPanel):
    """Only a single served root can start this session. Never infer who is operating it."""

    def __init__(self, box, clock=time.monotonic):
        super().__init__(source="unverified", submit=box.submit, clock=clock)
        self.box = box
        self.images = {}
        self.root = False
        self.online = threading.Event()
        self.failure = None
        self.terminal = None
        self.timeline = []
        self.transport = []
        self.announced = 0
        self.served = set()
        self.deadline = None
        self.step = 0
        self.attempt = 0
        self.last_click_ms = -1
        self.request_ids = set()
        self.queued = {}

    def note(self, kind, **details):
        if kind in ("connection", "poll", "write_error"):
            if len(self.transport) < 4096:
                self.transport.append(dict(ns=time.monotonic_ns(), kind=kind, **details))
            else:
                self.halt("event_limit")
            return
        if self.frame != self.announced and kind != "published":
            self.note("published")
        if kind == "published":
            self.announced = self.frame
        if len(self.timeline) >= 4096:
            self.halt("event_limit")
            return
        self.timeline.append(dict(ns=time.monotonic_ns(), kind=kind, frame=self.frame, step=self.step, **details))

    def halt(self, reason):
        self.box.stop.set()
        with self.lock:
            if self.failure is None:
                self.failure = reason
                if len(self.timeline) < 4096:
                    self.note("stop", reason=reason, last_heartbeat_ns=self.heartbeats[-1] if self.heartbeats else None)
            self.stopped = True

    def check(self):
        with self.lock:
            if self.online.is_set() and not self.connected():
                self.halt("signal_lost")
            if self.box.stop.is_set():
                raise InterruptedError(self.failure or "interrupted")

    def publish(self, **sample):
        with self.lock:
            beat = self.beat
            super().publish(**sample)
            # Publishing invalidates selection but must never manufacture a heartbeat.
            self.beat = beat
            self.note("published")

    def _capture(self, *args, **kwargs):
        passed = super()._capture(*args, **kwargs)
        with self.lock:
            if self.announced != self.frame:
                self.note("published")
        return passed

    def state(self):
        with self.lock:
            if self.online.is_set() and not self.connected():
                self.halt("signal_lost")
            if not self.frame:
                self.beat = self.clock()
                self.heartbeats.append(time.monotonic_ns())
                return dict(
                    session=self.session,
                    source="unverified",
                    step=self.step,
                    frame=0,
                    waiting=True,
                    terminal=self.terminal,
                    live=dict(enabled=[], stopped=self.stopped),
                )
            state = super().state()
            state.update(waiting=False, terminal=self.terminal, step=self.step)
            # Do not supply a suggested target before an explicit selection.
            state["pose"] = dict(reasons=[])
            return state

    def _enabled(self):
        if self.terminal is not None or self.failure:
            return []
        if not self.frame or (self.frame, "rgb") not in self.served or (self.frame, "depth") not in self.served:
            return ["estop"]
        return [a for a in super()._enabled() if a != "refresh"]

    def command(self, obj):
        return self._receive(obj, None, False)

    def mapped_command(self, obj, click):
        return self._receive(obj, click, True)

    def _receive(self, obj, click, mapped):
        received = time.monotonic_ns()
        uptime = time.clock_gettime_ns(time.CLOCK_UPTIME_RAW)
        sampled = time.monotonic_ns()
        with self.lock:
            self.attempt += 1
            ack = self.ack
            fields = command_fields(obj)
            key = fields.get("id")
            duplicate = key in self.request_ids
            if key and len(self.request_ids) < 4096:
                self.request_ids.add(key)
            if not nero_panel.valid_click(click):
                click = None
                mapping = "invalid" if mapped else "missing"
            else:
                click = json.loads(json.dumps(click, allow_nan=False))
                if len(fields) != 6 or fields != obj or fields["session"] != self.session:
                    mapping = "invalid"
                elif duplicate or click["seq"] != self.attempt or click["at_ms"] <= self.last_click_ms:
                    mapping = "sequence"
                elif fields["frame"] != self.frame or fields["ack"] != ack:
                    mapping = "stale"
                elif sampled - received > 1_000_000:
                    mapping = "clock"
                elif not nero_panel.click_matches(fields, click):
                    mapping = "geometry"
                else:
                    mapping = "matched"
                self.last_click_ms = max(self.last_click_ms, click["at_ms"])
            reply = dict(result="failed", reason="execution")
            try:
                reply = self._decide(obj)
                if reply["result"] == "queued":
                    self.queued[key] = self.attempt
                return reply
            finally:
                self.note(
                    "command",
                    attempt=self.attempt,
                    received_ns=received,
                    uptime_ns=uptime,
                    sampled_ns=sampled,
                    observed_ack=ack,
                    command=fields,
                    click=click,
                    mapping=mapping,
                    reply=json.loads(json.dumps(reply)),
                )

    def _decide(self, obj):
        with self.lock:
            if self.online.is_set() and not self.connected():
                self.halt("signal_lost")
            if (
                self.terminal is not None
                or self.failure
                or self.box.stop.is_set()
                or not self.frame
                or not self.online.is_set()
            ):
                return dict(result="rejected", reason="interlock")
            if self.deadline is not None and self.clock() >= self.deadline and not self.pending:
                self.halt("timeout")
                return dict(result="rejected", reason="timeout")
            if len(self.seen) >= 256:
                self.halt("event_limit")
                return dict(result="rejected", reason="interlock")
            return super().command(obj)

    def _end(self, result, reason):
        row = super()._end(result, reason)
        attempt = self.queued.pop(row["id"], None)
        if attempt is not None:
            self.note("outcome", attempt=attempt, id=row["id"], receipt_seq=row["seq"], result=result, reason=reason)
        return row

    def freeze(self, status):
        with self.lock:
            if self.pending:
                if self.pending["action"] == "estop":
                    self.finish(self.pending["id"], "done", "completed")
                else:
                    self.finish(self.pending["id"], "failed", "interrupted")
            self.terminal = self.failure or status
            self.stopped = True
            self.ack += 1
            self.note("terminal", status=self.terminal)


def gateway(page):
    server = nero_panel.gateway(page)

    class SingleRoot(server.RequestHandlerClass):
        def setup(self):
            self.accepted = time.monotonic_ns()
            self.started = None
            self.poll = None
            super().setup()
            with page.lock:
                page.note("connection", accepted_ns=self.accepted)

        def do_POST(self):
            self.started = time.monotonic_ns()
            super().do_POST()

        def do_GET(self):
            self.started = time.monotonic_ns()
            if self.path == "/state" and self.allowed():
                self.poll = nero_panel.poll_sample(self.headers.get("X-Nero-Poll"))
                with page.lock:
                    page.note("poll", accepted_ns=self.accepted, started_ns=self.started, poll=self.poll)
            if closed.is_set():
                return self.respond(410)
            with page.lock:
                if self.allowed() and self.path == "/" and page.root:
                    page.halt("takeover")
                    return self.respond(409)
                if self.path != "/" and not page.root:
                    return self.respond(403)
            super().do_GET()

        def respond(self, status, body=None, mime="application/json"):
            if status != 200:
                with page.lock:
                    page.note(
                        "http_rejected",
                        accepted_ns=self.accepted,
                        started_ns=self.started,
                        method=self.command,
                        status=status,
                    )
            try:
                super().respond(status, body, mime)
            except OSError:
                with page.lock:
                    page.note("write_error", accepted_ns=self.accepted, status=status)
                raise
            if status != 200 or self.command != "GET":
                return
            with page.lock:
                if self.path == "/":
                    page.root = True
                    page.note("root")
                elif self.path == "/state":
                    page.note(
                        "state",
                        served_frame=body["frame"],
                        ack=body.get("ack"),
                        accepted_ns=self.accepted,
                        started_ns=self.started,
                        served_step=body["step"],
                    )
                    page.online.set()
                elif mime == "application/octet-stream":
                    _, frame, channel = self.path.split("/")
                    frame = int(frame)
                    if (frame, channel) not in page.served:
                        page.served.add((frame, channel))
                        if (
                            not page.terminal
                            and frame == page.frame
                            and (frame, "rgb") in page.served
                            and (frame, "depth") in page.served
                        ):
                            page.ack += 1
                    page.note("preview", served_frame=int(frame), channel=channel, sha256=base.digest(body))

    closed = server.closing = threading.Event()
    server.RequestHandlerClass = SingleRoot
    return server


class ContactColumn:
    """Pack many small contact arrays during a long review without discarding samples."""

    def __init__(self):
        self.blocks = []
        self.tail = []

    def append(self, value):
        self.tail.append(value)
        if len(self.tail) == 512:
            self.blocks.append(np.asarray(self.tail))
            self.tail.clear()

    def pack(self):
        if self.tail:
            self.blocks.append(np.asarray(self.tail))
            self.tail.clear()
        return np.concatenate(self.blocks) if self.blocks else np.array([])


class Interactive(base.Cell):
    source = "unverified"
    snapshot = BEFORE

    def __init__(self, folder, scene, drive):
        super().__init__(folder, scene, drive)
        self.hit = {name: ContactColumn() for name in self.hit}

    def archive_trace(self):
        for name in self.hit:
            self.hit[name] = self.hit[name].pack()
        super().archive_trace()

    def make_panel(self):
        return Page(self.box)

    def step(self, phase, control=None):
        self.panel.check()
        super().step(phase, control)
        self.panel.step = self.gate.step
        if control is not None and self.report["first_control"] == self.gate.step - 1:
            self.report["execution"] = dict(
                id=control[0],
                attempt=self.report["request_attempt"],
                point=self.report["review"]["click"].copy(),
                frame=self.panel.frame,
                step=self.report["first_control"],
                ns=self.report["first_control_ns"],
            )

    def serve(self):
        raise RuntimeError("interactive station requires a page session")

    def attempt(self, think):
        self.panel.check()
        if base.changed(self.snapshot):
            return "source_changed"
        self.arrive()
        page = self.panel
        page.deadline = page.clock() + think
        while page.clock() < page.deadline:
            page.check()
            try:
                issued, cmd = self.box.pending.get_nowait()
            except queue.Empty:
                for _ in range(self.gate.every):
                    self.step("review")
                continue
            self.report.update(
                request=cmd, received=issued, dequeue_step=self.gate.step, dequeue_ns=time.monotonic_ns()
            )
            with page.lock:
                self.report["request_attempt"] = page.queued.get(cmd["id"])
            reason = "execution"
            try:
                if cmd["action"] != "pick_place" or page.clock() - issued >= 2:
                    reason = "stale"
                elif base.changed(self.snapshot):
                    reason = "interlock"
                else:
                    reason = self.execute(cmd)
                page.check()
            except InterruptedError as error:
                reason = "signal_lost" if str(error) == "signal_lost" else "interrupted"
                raise
            except TimeoutError:
                reason = "timeout"
                raise
            finally:
                self.report["delivered"] = page.finish(cmd["id"], "done" if reason == "reviewed" else "failed", reason)
            return reason if self.report["delivered"] else "undelivered"
        return "timeout" if page.selection else "no_selection"


def control(page):
    try:
        data = os.read(0, 32)
    except OSError:
        data = b""
    page.halt("takeover" if data else "eof")


def run(cell, args, port_fd):
    page = cell.panel
    status = "execution"
    with gateway(page) as server:

        def listen():
            while not server.closing.is_set():
                server.handle_request()

        server.timeout = 0.05
        thread = threading.Thread(target=listen, daemon=True)
        thread.start()
        try:
            threading.Thread(target=control, args=(page,), daemon=True).start()
            os.write(port_fd, f"{server.server_port}\n".encode())
            os.close(port_fd)
            until = time.monotonic() + args.ready_timeout
            while not page.online.wait(0.05):
                page.check()
                if time.monotonic() >= until:
                    raise TimeoutError("ready_timeout")
            if time.monotonic() >= until:
                raise TimeoutError("ready_timeout")
            status = cell.attempt(args.think)
        except (InterruptedError, TimeoutError) as error:
            status = str(error)
        except KeyboardInterrupt:
            status = "interrupted"
        finally:
            page.freeze(status)
            try:
                if page.online.is_set():
                    end = time.monotonic() + args.result_hold
                    while time.monotonic() < end and not cell.box.stop.wait(0.05):
                        if not page.connected():
                            page.halt("signal_lost")
            finally:
                server.closing.set()
                thread.join(timeout=2.5)
                if thread.is_alive():
                    page.halt("http_timeout")
                cell.report.update(
                    session=page.session,
                    clock_domains=dict(
                        ns="time.monotonic_ns",
                        uptime_ns="CLOCK_UPTIME_RAW",
                        at_ms="event.timeStamp",
                        poll="performance.now",
                    ),
                    attempts=page.attempt,
                    terminal=page.terminal,
                    status=page.failure or page.terminal,
                    timeline=page.timeline,
                    transport=page.transport,
                    closed_ns=time.monotonic_ns(),
                    close_reason=page.failure,
                )
    return cell.report["status"]


def seconds(cap):
    def parse(text):
        value = int(text)
        if not 1 <= value <= cap:
            raise argparse.ArgumentTypeError(f"expected 1..{cap}")
        return value

    return parse


def main():
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument("--ready-timeout", type=seconds(60), default=30)
    parser.add_argument("--think", type=seconds(180), default=180)
    parser.add_argument("--result-hold", type=seconds(60), default=20)
    args = parser.parse_args()
    os.umask(0o077)
    port_fd = os.dup(1)
    os.dup2(2, 1)
    root = base.feed_trial.OUT / "a02"
    raw = (root / "plan.json").read_bytes()
    plan = json.loads(raw)
    scene = (root / "cube/scene.xml").read_bytes()
    if (
        base.digest(raw) != base.PIN
        or base.digest(scene) != plan["scenes"]["cube"]
        or plan["stock"] != base.nero.MANIFEST
    ):
        raise ValueError("a02 registration changed")
    if base.changed(BEFORE):
        raise ValueError("source changed during import")
    folder = base.HERE / "out" / f"interactive-{time.time_ns()}"
    folder.mkdir(parents=True)
    with io.BytesIO() as buf:
        np.savez_compressed(
            buf, **{str(p.relative_to(ROOT)): np.frombuffer(v, dtype=np.uint8) for p, v in BEFORE.items()}
        )
        base.save(folder / "sources.npz", buf.getvalue())
    base.save(folder / "scene.xml", scene)
    base.record(
        folder / "intent.json",
        dict(
            source="unverified",
            case="cube",
            plan=base.PIN,
            stock=base.nero.MANIFEST,
            xml=base.digest(scene),
            drive=plan["drives"]["cube"],
            code={str(p): base.digest(v) for p, v in BEFORE.items()},
            python=sys.version,
            numpy=np.__version__,
            mujoco=sys.modules["mujoco"].__version__,
            clock="monotonic_1x",
            dt=0.002,
            review_only=True,
            limits=vars(args),
        ),
    )
    cell = Interactive(folder, scene.decode(), plan["drives"]["cube"])
    cell.report["status"] = "execution"
    try:
        status = run(cell, args, port_fd)
    finally:
        cell.archive_trace()
    return int(status != "reviewed" or not cell.report["source_consistent"])


if __name__ == "__main__":
    sys.exit(main())
