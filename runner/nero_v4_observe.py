"""Pinned V4 cube observation only. Never launch an automation client."""

import ast
import json
import os
import secrets
import signal
import stat
import subprocess
import sys
from pathlib import Path

if __name__ == "__main__":
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from runner import nero_foreground as fg
from runner import nero_supervisor as base
from runner import nero_v4

V4 = "11592e7583759da5e45ac10855f5791a12ee343c1e68a871d65e42af0baa1fab"
HOST = "cockpit/native/out/Host-v4"
BACKDROP = "cockpit/native/out/Backdrop-v4"
CELL = "runner/nero_v4_cell.py"
SELF = "runner/nero_v4_observe.py"


def assemble():
    paths = nero_v4.check()
    base.check(len(paths) == 43 and base.digest(paths) == V4, "V4 assembly changed")
    source = (base.ROOT / "scripts/check_boundaries.py").read_bytes()
    (pins,) = [
        ast.literal_eval(node.value)
        for node in ast.parse(source).body
        if isinstance(node, ast.Assign)
        and len(node.targets) == 1
        and isinstance(node.targets[0], ast.Name)
        and node.targets[0].id == "EXPERIMENTS"
    ]
    base.check({SELF, CELL} <= pins.keys(), "unregistered observation")
    paths.update({name: pins[name] for name in (SELF, CELL)})
    return {name: base.read(base.ROOT / name, pin) for name, pin in paths.items()}, base.sha(source)


def no_input(report, native):
    events = report["timeline"]
    shots = [e for e in events if e["kind"] == "published"]
    ends = [e for e in events if e["kind"] == "terminal"]
    if len(shots) != 1 or len(ends) != 1:
        return False
    start, end = shots[0], ends[0]
    frame = start["frame"]
    beats = report["heartbeat_ns"]
    if not beats or beats[0] > start["ns"] or beats[-1] < end["ns"]:
        return False
    return (
        frame > 0
        and all(0 < b - a < 2_000_000_000 for a, b in zip(beats[:-1], beats[1:], strict=True))
        and frame == end["frame"]
        and end["status"] == "no_selection"
        and end["ns"] - start["ns"] >= 10_000_000_000
        and end["step"] == report["steps"]
        and end["step"] > start["step"]
        and report["clock"]["paused"] is False
        and report["clock"]["lag_tripped"] is False
        and report["status"] == "no_selection"
        and report["terminal"] == "no_selection"
        and report["attempts"] == 0
        and report["first_control"] is None
        and report["receipts"] == []
        and native["clicks"] == []
        and native["edges"] == []
        and not any(
            e["kind"] in ("command", "outcome", "stop") or (e["kind"] == "http_rejected" and e["method"] == "POST")
            for e in report["timeline"]
        )
        and {
            e["channel"]
            for e in report["timeline"]
            if e["kind"] == "preview" and e["served_frame"] == frame and start["ns"] <= e["ns"] < end["ns"]
        }
        == {"rgb", "depth"}
        and any(
            e["kind"] == "state" and e["served_frame"] == frame and start["ns"] <= e["ns"] < end["ns"]
            for e in report["timeline"]
        )
    )


class Observe(fg.Foreground):
    observed = False

    def start_background(self):
        binary = self.snapshot / BACKDROP
        base.read(binary, nero_v4.BINARIES[BACKDROP])
        with (self.folder / "background.stderr").open("xb") as err:
            self.background = subprocess.Popen(
                [str(binary)],
                cwd=self.snapshot,
                env=self.env,
                stdin=subprocess.PIPE,
                stdout=subprocess.PIPE,
                stderr=err,
                start_new_session=True,
            )
        os.set_blocking(self.background.stdout.fileno(), False)

    def start_station(self):
        base.check(self.enabled and self.station is None, "invalid start")
        self.watch()
        base.read(self.folder / "preregistration.json", self.preregistration_pin)
        base.read(self.snapshot / CELL, self.cell_pin)
        with (self.folder / "station.stderr").open("xb") as err:
            self.station = subprocess.Popen(
                [str(base.PYTHON), "-B", "-s", "-m", "runner.nero_v4_cell"],
                cwd=self.snapshot,
                env=self.env,
                stdin=subprocess.PIPE,
                stdout=subprocess.PIPE,
                stderr=err,
                start_new_session=True,
            )
        os.set_blocking(self.station.stdout.fileno(), False)

    def start_host(self, port):
        base.check(self.enabled and self.host is None, "invalid handoff")
        self.watch()
        binary = self.snapshot / HOST
        base.read(binary, nero_v4.BINARIES[HOST])
        with (self.folder / "native.json").open("xb") as out, (self.folder / "host.stderr").open("xb") as err:
            self.host = subprocess.Popen(
                [str(binary), str(port), "--audit", "--supervised"],
                cwd=self.snapshot,
                env=self.env,
                stdin=subprocess.PIPE,
                stdout=out,
                stderr=err,
                start_new_session=True,
            )
        self.notify_host(self.host)

    def handoff(self, child):
        base.check(
            child is self.host
            and child is not None
            and child.poll() is None
            and self.enabled
            and "host_notice_ns" in self.diagnostics
            and "host_prepared_ns" in self.diagnostics
            and "yield_requested_ns" not in self.diagnostics
            and child.args[0] == str(self.snapshot / HOST)
            and child.pid == self.diagnostics["host_pid"],
            "invalid handoff",
        )
        base.check(self.next_line() is None and not self.pending, "early handoff")
        self.stamp("yield_requested_ns")
        base.check(base.send(self.background, f"yield {child.pid}\n".encode("ascii")), "yield_failed")

    def verify(self):
        base.read(self.folder / "preregistration.json", self.preregistration_pin)
        status = super().verify()
        report = json.loads((self.snapshot / "runner/out/session/report.json").read_bytes())
        native = json.loads((self.folder / "native.json").read_bytes())
        self.observed = no_input(report, native)
        self.diagnostics["no_input_observed"] = self.observed
        return status

    def hold(self, complete):
        return super().hold(complete and self.observed)


def main():
    base.check(sys.argv[1:] in (["--check"], ["--run"]), "choose --check or --run")
    files, policy = assemble()
    manifest = {name: base.sha(raw) for name, raw in files.items()}
    if sys.argv[1] == "--check":
        print("v4-observe", base.digest(manifest), len(manifest))
        return 0
    for fd in (0, 1):
        base.check(stat.S_ISFIFO(os.fstat(fd).st_mode), "dedicated control pipes required")
        os.set_blocking(fd, False)
    os.umask(0o077)
    folder = base.ROOT / "runner/out" / ("v4-observe-" + secrets.token_hex(16))
    base.check(folder.resolve() == folder, "redirected output")
    folder.mkdir(parents=True, exist_ok=False)
    print(folder, file=sys.stderr, flush=True)
    driver = Observe(folder)
    driver.cell_pin = manifest[CELL]
    preregistration = base.canonical(
        dict(
            mode="v4_observe",
            case="cube",
            source="unverified",
            score=False,
            assembly=V4,
            inputs=base.digest(manifest),
            created_ns=base.uptime(),
            expected="no_selection",
            expected_exit=1,
            think=10,
            result_hold=3,
            launcher=False,
        )
    )
    driver.preregistration_pin = base.sha(preregistration)
    base.seal(folder / "preregistration.json", preregistration)
    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, driver.cancel)
    for name, raw in files.items():
        base.seal(driver.snapshot / name, raw, 0o500 if name in (HOST, BACKDROP) else 0o400)
    base.seal(
        driver.snapshot / "sources.json", base.canonical({name: manifest[name] for name in base.SOURCES | {CELL}})
    )
    return fg.session(driver, manifest, policy)


if __name__ == "__main__":
    sys.exit(main())
