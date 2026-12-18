"""Separate public J02 snapshot with native layer-104 checks before input only."""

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

from runner import j02_compact as compact
from runner import j02_layout as layout
from runner import j02_supervisor as original
from runner import nero_supervisor as base

PARENT = "b45fa8c7af915776b60ccf6fc4fd70eda6f2d0e2f0f6f8fcfb15e5df4de08ec5"
SELF = "runner/j02_panel.py"
HOST = "cockpit/native/out/Host-Panel"
BACKDROP = "cockpit/native/out/Backdrop-Panel"
FIXED = {
    HOST: "24030786f61feb36e87f5ee63609484d70a7c4040fc59f53206c02017db6fc0c",
    BACKDROP: "40b352c728fd1169bccae06432d075362de5bdfb4311789f4a8aec517241ad3f",
}
TABLE_V2 = "evaluation/nero_routes_v2.txt"
SOURCES = {SELF, "cockpit/native/panel/HostPanel.swift", "cockpit/native/panel/Backdrop.swift"}
# Station-side paper sources for every development fixture. The page never serves them.
PRINTS = {f"perception/prints/{i}.png" for i in (0, *range(2, 26))} | {TABLE_V2}
RETIRED = {
    compact.HOST,
    compact.BACKDROP,
    "cockpit/native/compact/HostCompact.swift",
    "cockpit/native/compact/Backdrop.swift",
}
FAILURES = compact.FAILURES | {
    "fail_panel_" + reason for reason in "query missing owner geometry signature changed inactive".split()
}


def validate(files):
    base.check(len(files) == 60 and base.digest(layout.manifest(files)) == PARENT, "wrong handoff parent")


def assemble():
    files, policy = compact.assemble()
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
    base.check(SOURCES | PRINTS <= pins.keys(), "unregistered panel sources")
    result = {key: raw for key, raw in files.items() if key not in RETIRED}
    for name, pin in (FIXED | {key: pins[key] for key in SOURCES | PRINTS}).items():
        result[name] = base.read(base.ROOT / name, pin)
    base.check(len(result) == 61 + len(PRINTS), "invalid panel assembly")
    return result, policy


TABLES = {"v1": "evaluation/nero_routes.txt", "v2": "evaluation/nero_routes_v2.txt"}


def plan(inputs, fixture=0, rules="v1", prior=()):
    return compact.plan(inputs) | dict(
        handoff_parent=PARENT,
        focus_policy="official-panel-104-before-input-v1",
        fixture=fixture,
        rules=TABLES[rules],
        prior_reads=list(prior),
    )


def code(text):
    return len(text) == 10 and text.startswith("SA") and text[2:].isascii() and text[2:].isdigit()


def parse(args):
    """Options pick a development fixture, the rules table and one row of earlier public reads, never a lane.

    --interact alone keeps public fixture 0, rules v1 and an empty history.
    """
    opts = dict(zip(args[1::2], args[2::2], strict=False))
    fixture, rules, prior = opts.get("--fixture", "0"), opts.get("--rules", "v1"), opts.get("--prior")
    row = sorted(set(prior.split(","))) if prior else []
    base.check(
        len(args) % 2 == 1
        and len(opts) * 2 == len(args) - 1
        and set(opts) <= {"--fixture", "--rules", "--prior"}
        and fixture in {str(i) for i in range(128)}
        and rules in TABLES
        and (prior is None or (row and len(row) <= 64 and all(map(code, row)))),
        "invalid options",
    )
    return compact.parse(args[:1]), int(fixture), rules, [row] if row else []


def native_log(raw):
    """Record only fixed native diagnostics. Never translate focus events to page actions."""
    first = None
    down = up = verified = 0
    for row in raw.split(b"\n")[:-1]:
        stamp, sep, event = row.partition(b" ")
        if not sep or not stamp.isdigit() or len(stamp) > 19 or not event.isascii():
            continue
        code = event.decode("ascii")
        if first is None and code in FAILURES:
            first = dict(ns=int(stamp), code=code)
        verified += int(code == "panel_verified")
        down += int(code == "activation_down")
        up += int(code == "activation_up")
    return dict(
        host_panel_verified=verified,
        host_stderr_sha256=base.sha(raw),
        host_first_failure=first,
        host_activation_down=down,
        host_activation_up=up,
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
    mode, fixture, rules, prior = parse(sys.argv[1:])
    files, policy = assemble()
    hashes = layout.manifest(files)
    inputs = base.digest(hashes)
    if mode == "check":
        print("J02-panel", len(files), inputs)
        print("interact", base.digest(plan(inputs, fixture, rules, prior)))
        return 0
    for fd in (0, 1):
        base.check(stat.S_ISFIFO(os.fstat(fd).st_mode), "dedicated pipes required")
        os.set_blocking(fd, False)
    os.umask(0o077)
    folder = base.ROOT / "runner/out" / ("j02-panel-" + mode + "-" + secrets.token_hex(16))
    base.check(folder.resolve() == folder, "redirected folder")
    folder.mkdir(parents=True, exist_ok=False)
    print(folder, file=sys.stderr, flush=True)
    driver = Supervisor(folder)
    driver.mode = mode
    driver.fixture = fixture
    driver.cell_pin = hashes[original.CELL]
    preregistration = base.canonical(plan(inputs, fixture, rules, prior))
    driver.preregistration_pin = base.sha(preregistration)
    base.seal(folder / "preregistration.json", preregistration)
    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, driver.cancel)
    files["mode.json"] = base.canonical(mode)
    hashes["mode.json"] = base.sha(files["mode.json"])
    files["fixture.json"] = base.canonical(fixture)
    hashes["fixture.json"] = base.sha(files["fixture.json"])
    files["rules.json"] = base.canonical(TABLES[rules])
    hashes["rules.json"] = base.sha(files["rules.json"])
    files["prior.json"] = base.canonical(prior)
    hashes["prior.json"] = base.sha(files["prior.json"])
    for name, raw in files.items():
        base.seal(driver.snapshot / name, raw, 0o500 if name in (HOST, BACKDROP) else 0o400)
        base.read(driver.snapshot / name, hashes[name])
    return original.session(driver, hashes, policy)


if __name__ == "__main__":
    sys.exit(main())
