"""Private single-fixture worker. Only the bound J02 Host supplies page requests."""

import json
import os
import sys
import threading
from pathlib import Path

from cockpit import j02_gateway
from runner import j02_station
from sim import live

ROOT = Path(__file__).resolve().parents[1]
SECOND = j02_station.SECOND


def configure(station, mode):
    if mode == "observe":
        station.review = None
        station.execute = False
    elif mode != "interact" or not station.execute or not callable(station.review):
        raise ValueError("invalid J02 mode")


def readonly(handler, station):
    class ReadOnly(handler):
        def do_POST(self):
            station.halt("unexpected_input")
            with station.lock:
                station.note("post_rejected")
            self.send_error(403)

    return ReadOnly


class Observation(j02_station.Trial):
    published = None

    def guard(self, now):
        if not super().guard(now):
            return False
        s = self.gateway
        with s.lock:
            if s.execute or s.review is not None or s.pending or s.chain or s.attempt:
                s.halt("unexpected_input")
                return False
            if s.frame and self.published is None:
                self.published = now
            if self.published is not None and now - self.published >= 10 * SECOND:
                s.halt("no_selection")
                return False
        return True


def stream(op):
    """Read-only live state on 127.0.0.1 for the owner's viewer, or None when the port is taken. Never an input.

    The header carries the parcel's geometry so the viewer can rebuild it; its code is replaced by a placeholder.
    """
    try:
        pub = live.Publisher()
    except OSError:
        return None
    shown = op.item | dict(code="SA00000000" if op.item["code"] else None)
    pub.start("j02", shown, op.station.model.nq)
    return pub


def events(station):
    """The panel's latest point, lane and receipt as it shows them, plus the station phase. Who clicked stays
    unverified here; the launcher that started Skydive is the only witness."""
    with station.lock:
        cmd = next((e["command"] for e in reversed(station.events) if e["kind"] == "command"), None)
        reply = station.recent[0] if station.recent else None
        ev = dict(source="unverified", panel="skydive", phase=station.phase, frame=station.frame)
        if cmd:
            ev.update(action=cmd.get("action"), point=cmd.get("point"), lane=cmd.get("lane"))
        if reply:
            ev["reply"] = " ".join(str(reply.get(k, "")) for k in ("action", "result", "reason"))
        if station.terminal:
            ev["terminal"] = f"{station.terminal['status']} {station.terminal['reason']}"
    return ev


def interrupt(trial):
    try:
        os.read(0, 1)
    finally:
        trial.cancel()


def listen(server, closing, trial):
    try:
        while not closing.is_set():
            server.handle_request()
    finally:
        if not closing.is_set():
            trial.cancel()


def launch(trial, mode, assets, fd):
    station = trial.gateway
    configure(station, mode)
    trial.timing.update(mode=mode, fixture=trial.op.fixture)
    closing = threading.Event()
    thread = None
    server = None
    try:
        threading.Thread(target=interrupt, args=(trial,), daemon=True).start()
        server = j02_gateway.gateway(station, assets)
        if mode == "observe":
            server.RequestHandlerClass = readonly(server.RequestHandlerClass, station)
        server.timeout = 0.05

        def on_error(request, address):
            trial.cancel()

        server.handle_error = on_error
        with (ROOT / "page.sha256").open("xb") as stream:
            stream.write(j02_gateway.digest(station.session.encode("ascii")).encode("ascii"))
            stream.flush()
            os.fsync(stream.fileno())
            os.fchmod(stream.fileno(), 0o400)
        (ROOT / "loaded").write_bytes(mode.encode())
        thread = threading.Thread(target=listen, args=(server, closing, trial), daemon=True)
        thread.start()
        os.write(fd, f"{server.server_port}\n".encode("ascii"))
        os.close(fd)
        result = trial.drive()
        if mode == "observe":
            trial.cancelled.wait(3)
        else:
            trial.hold()
    finally:
        closing.set()
        if thread and thread.ident is not None:
            thread.join(2.5)
        if server:
            server.server_close()
        if thread and thread.is_alive():
            trial.cancel()
            raise RuntimeError("listener did not stop")
        if not trial.started:
            trial.cancel()
            trial.drive()
        (ROOT / "closed").touch(exist_ok=False)
        trial.seal()
    return int(mode != "interact" or result["status"] != "done")


class Online(j02_station.Trial):
    stream = None

    def pace(self, k):
        if self.stream is not None and k % live.EVERY == 0:
            self.stream.frame(self.op.station.data, events(self.gateway))
        return super().pace(k)

    def integrate(self):
        (ROOT / "online").touch(exist_ok=False)
        super().integrate()


class OnlineObservation(Observation, Online):
    pass


def main():
    os.umask(0o077)
    fd = os.dup(1)
    os.dup2(2, 1)
    if ROOT != Path.cwd() or ROOT.name != "snapshot" or len(sys.argv) != 1:
        raise ValueError("supervisor snapshot required")
    mode = json.loads((ROOT / "mode.json").read_bytes())
    if mode not in ("observe", "interact"):
        raise ValueError("invalid mode")
    chosen = ROOT / "rules.json"
    table = json.loads(chosen.read_bytes()) if chosen.exists() else "evaluation/nero_routes.txt"
    if table not in ("evaluation/nero_routes.txt", "evaluation/nero_routes_v2.txt"):
        raise ValueError("unknown rules table")
    rules = (ROOT / table).read_bytes()
    history = ROOT / "prior.json"
    assets = {route: (ROOT / "cockpit" / (route[1:] or "j02.html")).read_bytes() for route in j02_gateway.PINS}
    path = ROOT / "fixture.json"
    fixture = json.loads(path.read_bytes()) if path.exists() else 0
    original = j02_station.build(fixture, rules, json.loads(history.read_bytes()) if history.exists() else [])
    trial = (OnlineObservation if mode == "observe" else Online)(original.op)
    trial.stream = stream(original.op)
    return launch(trial, mode, assets, fd)


if __name__ == "__main__":
    sys.exit(main())
