"""Optional local foreground session. External consent and release use separate one-use tokens."""

import argparse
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

from runner import nero_supervisor as base

BACKDROP = "cockpit/native/out/Backdrop-v3"
BACKDROP_SHA = "8dee1383020c7534b0dca45820a19594ee8ec9813475ac4aac1ed7632270faf5"
EXTRA = {"runner/nero_foreground.py", "cockpit/native/Backdrop.swift"}


def assemble():
    files, policy = base.assemble(foreground=True)
    source = base.read(base.ROOT / "scripts/check_boundaries.py", policy)
    (pins,) = [
        ast.literal_eval(n.value)
        for n in ast.parse(source).body
        if isinstance(n, ast.Assign)
        and len(n.targets) == 1
        and isinstance(n.targets[0], ast.Name)
        and n.targets[0].id == "EXPERIMENTS"
    ]
    base.check(EXTRA <= pins.keys(), "foreground review incomplete")
    for name in sorted(EXTRA):
        files[name] = base.read(base.ROOT / name, pins[name])
    files[BACKDROP] = base.read(base.ROOT / BACKDROP, BACKDROP_SHA)
    return files, policy


def binding_record(reg, page_sha, stamp):
    return dict(
        registration_sha256=base.digest(reg),
        page_session_sha256=page_sha,
        binding_sha256=base.binding(reg, page_sha),
        bound_ns=stamp,
    )


def verify_binding(reg, record, session):
    base.check(
        type(session) is str and len(session) == 32 and all(c in "0123456789abcdef" for c in session),
        "invalid page session",
    )
    expected = binding_record(reg, base.sha(session.encode("ascii")), record["bound_ns"])
    base.check(
        type(record["bound_ns"]) is int
        and record == expected
        and reg["registered_ns"] < record["bound_ns"] < reg["expires_ns"],
        "wrong binding",
    )


def receive(fd):
    try:
        return os.read(fd, 128)
    except BlockingIOError:
        return None
    except OSError:
        return b""


class Foreground(base.Local):
    foreground = True
    pending = b""

    def __init__(self, folder):
        super().__init__(folder, None)
        self.background = None
        self.enabled = False
        self.enable_token = secrets.token_hex(16)
        self.release_token = None
        self.disconnected = False
        self.diagnostics = {}

    def stamp(self, name):
        self.diagnostics.setdefault(name, base.uptime())

    def incoming(self):
        return receive(0)

    def announce(self, line):
        raw = (line + "\n").encode("ascii")
        base.check(os.write(1, raw) == len(raw), "control_write")

    def start_background(self):
        binary = self.snapshot / BACKDROP
        base.read(binary, BACKDROP_SHA)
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

    def watch(self, allow_enable=False):
        if self.background.poll() is not None:
            raise InterruptedError("background_closed")
        if self.cancelled:
            raise InterruptedError("takeover")
        if "ready_received_ns" in self.diagnostics and (
            "yield_requested_ns" not in self.diagnostics or "registered_host_ns" in self.diagnostics
        ):
            base.check(self.next_line() is None and not self.pending, "unexpected_background_status")
        msg = self.incoming()
        if msg is None:
            return False
        if msg == b"":
            self.disconnected = True
            raise InterruptedError("control_eof")
        if msg in (b"stop\n", b"takeover\n"):
            raise InterruptedError(msg.strip().decode())
        if allow_enable and not self.enabled and msg == f"enable {self.enable_token}\n".encode():
            self.enabled = True
            return True
        raise InterruptedError("invalid_control")

    def background_bytes(self):
        return receive(self.background.stdout.fileno())

    def next_line(self):
        if b"\n" not in self.pending:
            raw = self.background_bytes()
            if raw is None:
                return None
            base.check(raw and len(self.pending) + len(raw) <= 128, "background_protocol")
            self.pending += raw
        line, sep, rest = self.pending.partition(b"\n")
        if not sep:
            return None
        self.pending = rest
        if line == b"inactive":
            self.stamp("background_inactive_ns")
            raise InterruptedError("background_inactive")
        return line

    def expect(self, expected):
        line = self.next_line()
        if line is None:
            return False
        base.check(line == expected, "unexpected_background_status")
        return True

    def phase(self, expected, seconds):
        deadline = self.now() + seconds
        while self.now() < deadline:
            self.watch()
            if self.expect(expected):
                return
            self.sleep(0.05)
        raise TimeoutError(expected.decode("ascii"))

    def prepare(self):
        base.check(self.background is None, "duplicate background")
        self.stamp("launch_ns")
        self.start_background()
        self.stamp("spawned_ns")
        self.announce(f"BACKGROUND {self.background.pid} awaiting_activation")
        self.stamp("background_notice_ns")
        try:
            self.phase(b"prepared", 15)
            self.stamp("prepared_ns")
            self.announce(f"PREPARED {self.background.pid}")
            self.phase(b"activating", 180)
            self.stamp("activating_ns")
            self.wait_for("background", 15, lambda: self.expect(b"ready"))
            base.check(not self.pending, "unexpected_background_status")
        except TimeoutError:
            self.stamp("ready_timeout_ns")
            raise
        self.stamp("ready_received_ns")
        self.watch()
        self.announce(f"READY {self.background.pid} {self.enable_token}")
        super().wait_for("enable", 180, lambda: self.watch(True))
        self.watch()

    def wait_for(self, name, seconds, probe, *children):
        def guarded():
            self.watch()
            return probe()

        return super().wait_for(name, seconds, guarded, *children)

    def start_station(self):
        base.check(self.enabled, "not enabled")
        self.watch()
        super().start_station()

    def bind(self):
        self.watch()
        path = self.snapshot / "page.sha256"
        base.check(path.resolve() == path and path.stat().st_mode & 0o777 == 0o400, "page not sealed")
        self.record = binding_record(self.reg, path.read_bytes().decode("ascii"), base.uptime())
        self.pin = self.record["binding_sha256"]
        self.bound = base.canonical(self.record)
        base.seal(self.folder / "binding.json", self.bound)

    def start_host(self, port):
        base.check(self.enabled and self.host is None, "invalid handoff")
        self.watch()
        super().start_host(port)
        self.notify_host(self.host)

    def notify_host(self, child):
        base.check(
            self.enabled
            and child is self.host
            and child is not None
            and child.pid != self.background.pid
            and child.poll() is None
            and "host_notice_ns" not in self.diagnostics,
            "invalid handoff",
        )
        self.announce(f"HOST {child.pid} awaiting_activation")
        self.diagnostics["host_pid"] = child.pid
        self.stamp("host_notice_ns")

    def host_prepared(self):
        with (self.folder / "host.stderr").open("rb") as stream:
            line = stream.readline(32)
        return self.prepared_line(line)

    @staticmethod
    def prepared_line(line):
        base.check(b"prepared\n".startswith(line), "host_protocol")
        return line == b"prepared\n"

    def handoff(self, child):
        base.check(
            child is self.host
            and child is not None
            and child.poll() is None
            and self.enabled
            and "host_notice_ns" in self.diagnostics
            and "host_prepared_ns" in self.diagnostics
            and "yield_requested_ns" not in self.diagnostics
            and child.args[0] == str(self.snapshot / base.HOST_V3)
            and child.pid == self.diagnostics["host_pid"],
            "invalid handoff",
        )
        base.check(self.next_line() is None and not self.pending, "early handoff")
        self.stamp("yield_requested_ns")
        base.check(base.send(self.background, f"yield {child.pid}\n".encode("ascii")), "yield_failed")

    def online(self):
        if "yield_requested_ns" not in self.diagnostics:
            if not self.host_prepared():
                return False
            self.stamp("host_prepared_ns")
            self.handoff(self.host)
            return False
        if "registered_host_ns" not in self.diagnostics:
            if not self.expect(b"yielded"):
                return False
            base.check(self.next_line() is None and not self.pending, "duplicate handoff")
            self.stamp("yielded_ns")
            self.watch()
            base.check(base.send(self.host, base.handshake(self.reg)), "registration_failed")
            self.stamp("registered_host_ns")
            return False
        if not super().online():
            return False
        base.check(self.host.poll() is None and self.station.poll() is None, "premature_exit")
        self.announce(f"HOST_ONLINE {self.host.pid} {self.record['page_session_sha256']}")
        return True

    def verify(self):
        report = json.loads((self.snapshot / "runner/out/session/report.json").read_bytes())
        verify_binding(self.reg, self.record, report["session"])
        return super().verify()

    def finish_background(self):
        """Only called after confirmed external stop and a successful pipe write."""
        try:
            self.background.stdin.close()
        except OSError:
            self.stamp("close_error_ns")
        try:
            code = self.background.wait(timeout=5)
        except subprocess.TimeoutExpired:
            self.stamp("terminate_requested_ns")
            self.background.terminate()
            try:
                code = self.background.wait(timeout=3)
            except subprocess.TimeoutExpired:
                self.stamp("kill_requested_ns")
                self.background.kill()
                try:
                    code = self.background.wait(timeout=3)
                except subprocess.TimeoutExpired:
                    self.stamp("unreaped_ns")
                    return "release_error"
        self.diagnostics["exit_code"] = code
        self.stamp("reaped_ns")
        return "confirmed" if code == 0 and "terminate_requested_ns" not in self.diagnostics else "release_error"

    def hold(self, complete):
        """No timeout, signal, invalid line or EOF can stand in for external confirmation."""
        if self.background is None:
            return "not_started"
        self.release_token = secrets.token_hex(16)
        if self.release_token == self.enable_token:
            self.disconnected = True
        if not self.disconnected and self.background.poll() is None:
            try:
                self.announce(("SEALED" if complete else "FAILED") + " " + self.release_token)
                self.stamp("prompt_sent_ns")
            except (OSError, ValueError):
                self.disconnected = True
        while self.background.poll() is None:
            if not self.disconnected:
                msg = self.incoming()
                if msg == b"" or (msg is not None and not msg.endswith(b"\n")):
                    self.disconnected = True
                elif msg == f"stopped {self.release_token}\n".encode():
                    self.stamp("external_confirmed_ns")
                    if base.send(self.background, b"stopped\n"):
                        self.stamp("pipe_flushed_ns")
                        return self.finish_background()
                    self.stamp("pipe_failed_ns")
                    self.disconnected = True
            self.sleep(0.05)
        self.diagnostics["exit_code"] = self.background.wait(timeout=1)
        self.stamp("reaped_ns")
        if not self.disconnected:
            try:
                self.announce("BACKGROUND_CLOSED")
            except (OSError, ValueError):
                self.disconnected = True
        return "release_error" if "pipe_failed_ns" in self.diagnostics else "manual_close"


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
                case="cube",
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
            sealed = True
    except (InterruptedError, TimeoutError) as error:
        status = str(error)
    except (OSError, ValueError, KeyError, RuntimeError) as error:
        status = type(error).__name__
    finally:
        saved = False
        try:
            outputs = ["native.json", "binding.json", "snapshot/runner/out/session/report.json"]
            evidence = {name: base.sha((folder / name).read_bytes()) for name in outputs if (folder / name).is_file()}
            base.seal(
                folder / "result.json",
                base.canonical(
                    dict(
                        status=status,
                        operator="unverified",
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
    return int(not sealed or status != "reviewed" or release != "confirmed")


def main():
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--check", action="store_true")
    mode.add_argument("--run", action="store_true")
    args = parser.parse_args()
    files, policy = assemble()
    manifest = {name: base.sha(raw) for name, raw in files.items()}
    if args.check:
        print("foreground", base.digest(manifest), len(files))
        return 0
    for fd in (0, 1):
        base.check(stat.S_ISFIFO(os.fstat(fd).st_mode), "dedicated control pipes required")
        os.set_blocking(fd, False)
    os.umask(0o077)
    folder = base.ROOT / "runner/out" / ("foreground-" + secrets.token_hex(16))
    base.check(folder.resolve() == folder, "redirected output")
    folder.mkdir(parents=True, exist_ok=False)
    print(folder, file=sys.stderr, flush=True)
    driver = Foreground(folder)
    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, driver.cancel)
    for name, raw in files.items():
        base.seal(driver.snapshot / name, raw, 0o500 if name in (base.HOST_V3, BACKDROP) else 0o400)
    base.seal(driver.snapshot / "sources.json", base.canonical({name: manifest[name] for name in base.SOURCES}))
    return session(driver, manifest, policy)


if __name__ == "__main__":
    sys.exit(main())
