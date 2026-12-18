"""Fixed public J02 sample only. A separate commitment for each explicit mode."""

import ast
import json
import os
import secrets
import signal
import stat
import subprocess
import sys
import time
from pathlib import Path

if __name__ == "__main__":
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from runner import nero_foreground as fg
from runner import nero_supervisor as base

HOST = "cockpit/native/out/Host-J02"
BACKDROP = "cockpit/native/out/Backdrop-J02"
CELL = "runner/j02_cell.py"
RULES = "evaluation/nero_routes.txt"
FIXED = {
    HOST: "544461c2a43a44d7e519178db7371a49adc192d7f6e5850cef36266984566534",
    BACKDROP: "484a7f4014cffb8c94b077ce17c6c8093a3858510766ee00cd44ed2f9858e1ac",
    "perception/decoder.py": "1ac9ced16d1a3a64e83d0422612a212d72b1b0b8684d63d15070af23d80610ae",
    "perception/labels.py": "c675705b021a79ceb8991a132c2b4a86542d3f7f4a7619da4b8aa7b0945ca308",
    "research/nero.sha256": base.MANIFEST,
}
REVIEWED = {
    group + "/" + name
    for group, names in {
        "runner": "j02_station.py j02_supervisor.py j02_cell.py nero_foreground.py nero_supervisor.py",
        "cockpit": "j02.html j02.js j01.css j02_gateway.py j01_gateway.py nero_panel.py",
        "cockpit/native": "Host.swift v4/HostV4.swift j02/Audit.swift j02/Backdrop.swift",
        "perception": "belt_pose.py belt_select.py feed_read.py nero_print.py top_read.py prints/1.png",
        "sim": (
            "feed_cell.py feed_sense.py feed_transfer.py feed_transfer_trial.py feed_trial.py mixed_feed.py "
            "nero.py nero_index.py nero_integrated.py nero_integrated_trial.py nero_operator.py nero_outfeed.py "
            "nero_pick.py nero_press.py nero_printed.py nero_printed_trial.py nero_transfer.py nero_trial.py"
        ),
    }.items()
    for name in names.split()
} | {RULES}


def assemble():
    base.check(sys.executable == str(base.PYTHON) and sys.version_info[:2] == (3, 12), "wrong interpreter")
    source = (base.ROOT / "scripts/check_boundaries.py").read_bytes()
    (pins,) = [
        ast.literal_eval(n.value)
        for n in ast.parse(source).body
        if isinstance(n, ast.Assign)
        and len(n.targets) == 1
        and isinstance(n.targets[0], ast.Name)
        and n.targets[0].id == "EXPERIMENTS"
    ]
    base.check(REVIEWED <= pins.keys(), "unregistered J02")
    base.check(pins[RULES] == "94a48df244d9a583f89ebb591eb19089c01b0a897c902d0133b83f11d7041e41", "wrong rules")
    files = {k: base.read(base.ROOT / k, h) for k, h in (FIXED | {k: pins[k] for k in REVIEWED}).items()}
    for line in files["research/nero.sha256"].decode().splitlines():
        pin, relative = line.split()
        path = base.STOCK + "/" + relative
        files[path] = base.read(base.ROOT / path, pin)
    return files, base.sha(source)


def plan(mode, inputs):
    base.check(mode in ("observe", "interact"), "explicit mode required")
    return dict(
        mode=mode,
        inputs=inputs,
        fixture=0,
        prior_reads=[],
        source="unverified",
        score=False,
        expected="no_selection" if mode == "observe" else None,
        think=10 if mode == "observe" else 180,
        hold=3 if mode == "observe" else 20,
        heartbeat=2,
        dt_ns=2_000_000,
    )


def observed(report, events, native):
    published = [e for e in events if e["kind"] == "publish"]
    terminal = [e for e in events if e["kind"] == "terminal"]
    if len(published) != 1 or len(terminal) != 1:
        return False
    first, end = published[0], terminal[0]
    beats = [e["ns"] for e in events if e["kind"] == "state"]
    return bool(
        report["terminal"]["reason"] == "no_selection"
        and report["terminal"]["status"] == "failed"
        and end["reason"] == "no_selection"
        and end["ns"] - first["ns"] >= 10_000_000_000
        and first["narrow"]
        and report["command"] is None
        and len(report["exposures"]) == 1
        and native["edges"] == []
        and native["clicks"] == []
        and beats
        and beats[0] <= first["ns"]
        and beats[-1] >= end["ns"]
        and all(0 < b - a < 2_000_000_000 for a, b in zip(beats[:-1], beats[1:], strict=True))
        and not any(
            e["kind"]
            in ("post_rejected", "invalid", "command", "dequeue", "renew", "index_permit", "recheck", "motion_permit")
            for e in events
        )
        and {e["shot"] for e in events if e["kind"] == "preview" and first["ns"] <= e["ns"] < end["ns"]}
        == {first["wide"]["shot"], first["narrow"]["shot"]}
    )


def executed(report, events):
    """Check the actual permission sequence without inferring physical delivery."""
    cmd = report["command"]
    if not cmd or len(report["exposures"]) != 3 or report["terminal"]["id"] != cmd["id"]:
        return False
    order = ["dequeue", "renew", "index_permit", "recheck", "motion_permit"]
    trace = [e for e in events if e["kind"] in order]
    if [e["kind"] for e in trace] != order or any(e["id"] != cmd["id"] for e in trace):
        return False
    _, second, index, third, motion = trace
    if third["step"] - second["step"] != 3000:
        return False
    for sample, permit in ((second, index), (third, motion)):
        if not (
            sample["accepted"] is True
            and 0 <= permit["ns"] - sample["captured_ns"] < 5_000_000_000
            and permit["step"] == sample["step"] == sample["wide"]["geometry_step"] + 1
        ):
            return False
    return True


def wait_evidence(supervisor):
    """Called only by the independent controller on its own direct child."""
    start = time.monotonic_ns()
    before = base.uptime()
    code = supervisor.wait()
    after = base.uptime()
    return dict(
        controller_pid=os.getpid(),
        supervisor_pid=supervisor.pid,
        exit_code=code,
        wait_start_ns=start,
        wait_end_ns=time.monotonic_ns(),
        uptime_before_ns=before,
        uptime_after_ns=after,
    )


class Supervisor(fg.Foreground):
    fixture = 0

    def wait_for(self, name, seconds, probe, *children):
        return super().wait_for(name, 285 if name == "closed" else seconds, probe, *children)

    def bind(self):
        base.read(self.snapshot / "loaded", base.sha(self.mode.encode()))
        super().bind()

    def start_background(self):
        binary = self.snapshot / BACKDROP
        base.read(binary, FIXED[BACKDROP])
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
        base.read(self.snapshot / "mode.json", base.digest(self.mode))
        base.read(self.snapshot / CELL, self.cell_pin)
        with (self.folder / "station.stderr").open("xb") as err:
            self.station = subprocess.Popen(
                [str(base.PYTHON), "-B", "-s", "-m", "runner.j02_cell"],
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
        base.read(binary, FIXED[HOST])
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
        base.read(self.folder / "binding.json", base.sha(self.bound))
        native = json.loads((self.folder / "native.json").read_bytes())
        base.check(
            native["registration"] == self.reg
            and native["operator"] == "unverified"
            and native["stopped"] is False
            and base.uptime() < self.reg["expires_ns"],
            "invalid audit",
        )
        path = self.snapshot / "sim/out/nero_operator"
        (folder,) = path.iterdir()
        trial = folder / "trial"
        timing = json.loads((trial / "runner.json").read_bytes())
        report = json.loads(base.read(trial / "report.json", timing["report_sha256"]))
        events = json.loads(base.read(trial / "events.json", report["sha256"]["events.json"]))
        fg.verify_binding(self.reg, self.record, report["session"])
        base.check(
            report["session"] == timing["session"] == folder.name
            and timing["mode"] == self.mode
            and timing["score"] is False
            and report["fixture"] == self.fixture
            and report["source"] == timing["source"] == "unverified"
            and report["steps"] == timing["steps"],
            "wrong trial",
        )
        terminal = report["terminal"]
        done = self.mode == "interact" and terminal["status"] == "done"
        base.check(self.station_exit == int(not done), "worker exit")
        if self.mode == "observe":
            self.diagnostics["no_input_observed"] = observed(report, events, native)
            self.complete = self.diagnostics["no_input_observed"]
        else:
            self.complete = done and terminal["reason"] == "completed" and executed(report, events)
        return terminal["reason"]


def session(driver, manifest, policy):
    folder = driver.folder
    status = "aborted"
    sealed = False
    try:
        driver.prepare()
        driver.reg = base.registration(base.uptime())
        original = base.canonical(
            dict(
                registration=driver.reg,
                registration_sha256=base.digest(driver.reg),
                policy_sha256=policy,
                files=manifest,
                source="unverified",
                case=f"j02-public-{driver.fixture}",
                mode=driver.mode,
                preregistration_sha256=driver.preregistration_pin,
                score=False,
            )
        )
        base.seal(folder / "registration.json", original)
        status = driver.supervise()
        if status == "sealed":
            status = "verification_failed"
            base.read(folder / "registration.json", base.sha(original))
            for name, expected in manifest.items():
                base.read(driver.snapshot / name, expected)
            status = driver.verify()
            sealed = driver.complete
    except (InterruptedError, TimeoutError) as error:
        status = str(error)
    except (OSError, ValueError, KeyError, RuntimeError) as error:
        status = type(error).__name__
    finally:
        saved = False
        try:
            outputs = ["native.json", "binding.json", "preregistration.json"]
            for item in (driver.snapshot / "sim/out/nero_operator").glob("*/trial/*.json"):
                outputs.append(str(item.relative_to(folder)))
            evidence = {name: base.sha((folder / name).read_bytes()) for name in outputs if (folder / name).is_file()}
            base.seal(
                folder / "result.json",
                base.canonical(
                    dict(
                        status=status,
                        operator="unverified",
                        mode=driver.mode,
                        complete=sealed,
                        supervisor_pid=os.getpid(),
                        background_pid=getattr(driver.background, "pid", None),
                        host_pid=getattr(driver.host, "pid", None),
                        station_pid=getattr(driver.station, "pid", None),
                        score=False,
                        events=driver.events,
                        station_exit=getattr(driver, "station_exit", None),
                        host_exit=getattr(driver, "host_exit", None),
                        ended_ns=base.uptime(),
                        evidence=evidence,
                    )
                ),
            )
            saved = True
        finally:
            try:
                release = driver.hold(saved and sealed)
                base.seal(folder / "release.json", base.canonical(dict(release=release, ns=base.uptime())))
            finally:
                base.seal(
                    folder / "background.json", base.canonical(dict(clock="CLOCK_UPTIME_RAW", **driver.diagnostics))
                )
    return int(not sealed or status != "completed" or release != "confirmed")


def main():
    base.check(sys.argv[1:] in (["--check"], ["--observe"], ["--interact"]), "explicit mode required")
    files, policy = assemble()
    manifest = {k: base.sha(v) for k, v in files.items()}
    inputs = base.digest(manifest)
    if sys.argv[1] == "--check":
        print("J02", len(files), inputs)
        for mode in ("observe", "interact"):
            print(mode, base.digest(plan(mode, inputs)))
        return 0
    mode = sys.argv[1][2:]
    for fd in (0, 1):
        base.check(stat.S_ISFIFO(os.fstat(fd).st_mode), "dedicated pipes required")
        os.set_blocking(fd, False)
    os.umask(0o077)
    folder = base.ROOT / "runner/out" / ("j02-" + mode + "-" + secrets.token_hex(16))
    base.check(folder.resolve() == folder, "redirected folder")
    folder.mkdir(parents=True, exist_ok=False)
    print(folder, file=sys.stderr, flush=True)
    driver = Supervisor(folder)
    driver.mode = mode
    driver.cell_pin = manifest[CELL]
    preregistration = base.canonical(plan(mode, inputs))
    driver.preregistration_pin = base.sha(preregistration)
    base.seal(folder / "preregistration.json", preregistration)
    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, driver.cancel)
    files["mode.json"] = base.canonical(mode)
    manifest["mode.json"] = base.sha(files["mode.json"])
    for name, raw in files.items():
        base.seal(driver.snapshot / name, raw, 0o500 if name in (HOST, BACKDROP) else 0o400)
    return session(driver, manifest, policy)


if __name__ == "__main__":
    sys.exit(main())
