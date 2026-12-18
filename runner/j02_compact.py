"""Public compact J02 with one native, pre-input Launcher transition. No scoring."""

import ast
import os
import secrets
import signal
import stat
import subprocess
import sys
from pathlib import Path

if __name__ == "__main__":
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from runner import j02_layout as layout
from runner import j02_supervisor as original
from runner import nero_supervisor as base

PARENT = "1b28e3e6478e5edab149237dd89bc5004f731132a1b60c26dd9997b5eb7a9e28"
SELF = "runner/j02_compact.py"
HOST = "cockpit/native/out/Host-Compact"
BACKDROP = "cockpit/native/out/Backdrop-Compact"
FIXED = {
    HOST: "32e8391e9ba713e1848ae46b6f03a27cad9ccbb781125fe688576b25544cc123",
    BACKDROP: "e98c890b5ada253be3376438ccfac166a7a0607688f54e4f238a0461dc978020",
}
SOURCES = {SELF, "cockpit/native/compact/HostCompact.swift", "cockpit/native/compact/Backdrop.swift"}
RETIRED = {original.HOST, original.BACKDROP, "cockpit/native/v4/HostV4.swift", "cockpit/native/j02/Backdrop.swift"}
FAILURES = {
    "fail_" + reason
    for reason in (
        "startup pipe registration control ready_timeout expired navigation focus occluded closed terminated "
        "unverified transition_timeout launcher_timeout repeat_loss edge input output"
    ).split()
}


def validate(files):
    base.check(len(files) == 59 and base.digest(layout.manifest(files)) == PARENT, "wrong compact parent")


def assemble():
    files, policy = layout.assemble()
    validate(files)
    source = base.read(base.ROOT / "scripts/check_boundaries.py", policy)
    (pins,) = [
        ast.literal_eval(n.value)
        for n in ast.parse(source).body
        if isinstance(n, ast.Assign)
        and len(n.targets) == 1
        and isinstance(n.targets[0], ast.Name)
        and n.targets[0].id == "EXPERIMENTS"
    ]
    base.check(SOURCES <= pins.keys(), "unregistered handoff sources")
    result = {key: raw for key, raw in files.items() if key not in RETIRED}
    for name, pin in (FIXED | {key: pins[key] for key in SOURCES}).items():
        result[name] = base.read(base.ROOT / name, pin)
    base.check(len(result) == 60, "invalid handoff assembly")
    return result, policy


def plan(inputs):
    return layout.plan("interact", inputs) | dict(
        compact_parent=PARENT,
        focus_policy="official-launcher-once-before-input-v1",
        transition_ms=250,
        launcher_ms=30000,
    )


def parse(args):
    base.check(args in (["--check"], ["--interact"]), "explicit interaction required")
    return args[0][2:]


def native_log(raw):
    """Record only fixed native diagnostics. Never translate focus events to page actions."""
    first = None
    down = up = 0
    for row in raw.split(b"\n")[:-1]:
        stamp, sep, event = row.partition(b" ")
        if not sep or not stamp.isdigit() or len(stamp) > 19 or not event.isascii():
            continue
        code = event.decode("ascii")
        if first is None and code in FAILURES:
            first = dict(ns=int(stamp), code=code)
        down += int(code == "activation_down")
        up += int(code == "activation_up")
    return dict(
        host_stderr_sha256=base.sha(raw), host_first_failure=first, host_activation_down=down, host_activation_up=up
    )


class Supervisor(original.Supervisor):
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

    def hold(self, complete):
        if self.host is not None:
            try:
                self.diagnostics.update(native_log((self.folder / "host.stderr").read_bytes()))
            except OSError:
                self.diagnostics["host_log_unavailable"] = True
        return super().hold(complete)


def main():
    mode = parse(sys.argv[1:])
    files, policy = assemble()
    hashes = layout.manifest(files)
    inputs = base.digest(hashes)
    if mode == "check":
        print("J02-handoff", len(files), inputs)
        print("interact", base.digest(plan(inputs)))
        return 0
    for fd in (0, 1):
        base.check(stat.S_ISFIFO(os.fstat(fd).st_mode), "dedicated pipes required")
        os.set_blocking(fd, False)
    os.umask(0o077)
    folder = base.ROOT / "runner/out" / ("j02-handoff-" + mode + "-" + secrets.token_hex(16))
    base.check(folder.resolve() == folder, "redirected folder")
    folder.mkdir(parents=True, exist_ok=False)
    print(folder, file=sys.stderr, flush=True)
    driver = Supervisor(folder)
    driver.mode = mode
    driver.cell_pin = hashes[original.CELL]
    preregistration = base.canonical(plan(inputs))
    driver.preregistration_pin = base.sha(preregistration)
    base.seal(folder / "preregistration.json", preregistration)
    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, driver.cancel)
    files["mode.json"] = base.canonical(mode)
    hashes["mode.json"] = base.sha(files["mode.json"])
    for name, raw in files.items():
        base.seal(driver.snapshot / name, raw, 0o500 if name in (HOST, BACKDROP) else 0o400)
        base.read(driver.snapshot / name, hashes[name])
    return original.session(driver, hashes, policy)


if __name__ == "__main__":
    sys.exit(main())
