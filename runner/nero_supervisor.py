"""Local supervisor for one unverified cube session. No automation or scoring."""

import argparse
import ast
import hashlib
import json
import os
import secrets
import signal
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
PYTHON = ROOT / "sim/.venv/bin/python"
HOST = "cockpit/native/out/Host-supervised"
HOST_SHA = "e8ff148f7774572b449b22d92241816eaa2d3c77db2dd0c54e1e04afc22b3267"
HOST_SOURCE = "cockpit/native/Host.swift"
LEGACY_SOURCE = "cockpit/native/out/Host-v2.swift"
LEGACY_SOURCE_SHA = "f9d6e698433b6586d32ada17310c5dc2b4af7dced94df2a65fdaedbf0e8b5a15"
HOST_V3_SOURCE_SHA = "dab49719474e56f4e63a6a96710111066c16adacc9a21f99b0b126bbd13c3248"
HOST_V3 = "cockpit/native/out/Host-v3"
HOST_V3_SHA = "fb613d41229f6329caeafad97c493fa08ea61e66a39ddd51fcc226949a50b1d2"
STOCK = "research/work/grip8e1/a/mujoco/agilex_arm/agilex_nero"
A02 = "sim/out/feed_arrival/a02"
PLAN = "32289339462acb2070eae4227c99016918e6e8381837a7f8bca6a171ada60e6a"
MANIFEST = "127e4032d2743a9cae5b79f5de3b3f25ff024d5eaa429e086d38b2ae4670b979"
SOURCES = {
    group + "/" + name
    for group, names in {
        "runner": "nero_session.py nero_interactive.py nero_station.py",
        "cockpit": "nero_live.py nero_panel.py nero.html nero.js nero.css",
        "perception": "belt_pose.py belt_select.py",
        "sim": (
            "feed_trial.py feed_cell.py feed_sense.py mixed_feed.py nero.py nero_pick.py nero_press.py nero_trial.py"
        ),
    }.items()
    for name in names.split()
}
REVIEWED = SOURCES | {"runner/nero_supervisor.py", "cockpit/native/Host.swift", "cockpit/native/Audit.swift"}


def sha(raw):
    return hashlib.sha256(raw).hexdigest()


def canonical(value):
    return json.dumps(value, sort_keys=True, separators=(",", ":"), allow_nan=False).encode()


def digest(value):
    return sha(canonical(value))


def check(condition, reason):
    if not condition:
        raise ValueError(reason)


def read(path, expected):
    check(path.resolve() == path and path.is_file(), f"missing or redirected: {path}")
    raw = path.read_bytes()
    check(sha(raw) == expected, f"unreviewed: {path}")
    return raw


def host_artifact(foreground=False):
    check(type(foreground) is bool, "invalid host mode")
    return (HOST_V3, HOST_V3_SHA) if foreground else (HOST, HOST_SHA)


def assemble(*, foreground=False):
    """Read all inputs once. Never execute repository policy or discover arbitrary files."""
    check(sys.executable == str(PYTHON) and sys.version_info[:2] == (3, 12), "use sim/.venv/bin/python")
    policy = (ROOT / "scripts/check_boundaries.py").read_bytes()
    entries = [
        ast.literal_eval(n.value)
        for n in ast.parse(policy).body
        if isinstance(n, ast.Assign)
        and len(n.targets) == 1
        and isinstance(n.targets[0], ast.Name)
        and n.targets[0].id == "EXPERIMENTS"
    ]
    check(len(entries) == 1 and REVIEWED <= entries[0].keys(), "review registration incomplete")
    host, pin = host_artifact(foreground)
    files = {name: read(ROOT / name, entries[0][name]) for name in sorted(REVIEWED - {HOST_SOURCE})}
    if foreground:
        check(entries[0][HOST_SOURCE] == HOST_V3_SOURCE_SHA, "wrong foreground source")
        files[HOST_SOURCE] = read(ROOT / HOST_SOURCE, HOST_V3_SOURCE_SHA)
    else:
        files[HOST_SOURCE] = read(ROOT / LEGACY_SOURCE, LEGACY_SOURCE_SHA)
    files[host] = read(ROOT / host, pin)
    files["research/nero.sha256"] = read(ROOT / "research/nero.sha256", MANIFEST)
    for line in files["research/nero.sha256"].decode().splitlines():
        expected, relative = line.split()
        path = STOCK + "/" + relative
        files[path] = read(ROOT / path, expected)
    files[A02 + "/plan.json"] = read(ROOT / A02 / "plan.json", PLAN)
    plan = json.loads(files[A02 + "/plan.json"])
    check(plan["stock"] == MANIFEST, "wrong stock")
    files[A02 + "/cube/scene.xml"] = read(ROOT / A02 / "cube/scene.xml", plan["scenes"]["cube"])
    return files, sha(policy)


def seal(path, raw, mode=0o400):
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("xb") as stream:
        stream.write(raw)
        stream.flush()
        os.fsync(stream.fileno())
        os.fchmod(stream.fileno(), mode)


def registration(now):
    window, session = secrets.token_hex(8), secrets.token_hex(8)
    check(window != session, "duplicate tags")
    commitment = digest(["skyarm-click-v1", window, session, 1, sha(secrets.token_bytes(32))])
    return dict(
        window=window, session=session, registered_ns=now, expires_ns=now + 420_000_000_000, commitments=[commitment]
    )


def handshake(reg):
    return (
        " ".join(
            [
                reg["window"],
                reg["session"],
                str(reg["registered_ns"]),
                str(reg["expires_ns"]),
                digest(reg),
                *reg["commitments"],
            ]
        )
        + "\n"
    ).encode("ascii")


def binding(reg, page_sha):
    check(len(page_sha) == 64 and all(c in "0123456789abcdef" for c in page_sha), "invalid page commitment")
    return digest(dict(registration_sha256=digest(reg), page_session_sha256=page_sha))


def uptime():
    return time.clock_gettime_ns(time.CLOCK_UPTIME_RAW)


def send(child, message):
    if child is not None and child.poll() is None:
        try:
            child.stdin.write(message)
            child.stdin.flush()
            return True
        except (OSError, ValueError):
            pass
    return False


def reap(child, grace):
    if child is None:
        return None
    try:
        child.stdin.close()
    except OSError:
        pass
    try:
        return child.wait(timeout=grace)
    except subprocess.TimeoutExpired:
        child.terminate()
    try:
        return child.wait(timeout=3)
    except subprocess.TimeoutExpired:
        child.kill()
        return child.wait(timeout=3)


class Supervisor:
    now = staticmethod(time.monotonic)
    sleep = staticmethod(time.sleep)

    def __init__(self):
        self.station = self.host = None
        self.cancelled = False
        self.events = []

    def cancel(self, *_):
        self.cancelled = True

    def wait_for(self, name, seconds, probe, *children):
        deadline = self.now() + seconds
        while True:
            if self.cancelled:
                raise InterruptedError("takeover")
            if self.now() >= deadline:
                raise TimeoutError(name)
            value = probe()
            if value:
                self.events.append(dict(phase=name, uptime_ns=uptime()))
                return value
            for child in children:
                if child.poll() is not None:
                    # A worker can exit immediately after writing its final marker.
                    if child is self.station and name == "closed" and probe():
                        return True
                    raise RuntimeError("window_closed" if child is self.host else "station_closed")
            self.sleep(0.05)

    def supervise(self):
        status = "aborted"
        try:
            self.start_station()
            port = self.wait_for("port", 45, self.port, self.station)
            check(1024 <= port <= 65535, "invalid port")
            self.bind()
            check(self.station.poll() is None, "station_closed")
            if self.cancelled:
                raise InterruptedError("takeover")
            self.start_host(port)
            self.wait_for("online", 30, self.online, self.host, self.station)
            self.wait_for("closed", 250, self.closed, self.host, self.station)
            check(send(self.host, b"finish\n"), "window_closed")
            self.wait_for("window_exit", 8, lambda: self.host.poll() is not None)
            check(self.host.poll() == 0, "window_failed")
            self.wait_for("archive", 75, lambda: self.station.poll() is not None)
            status = "sealed"
        except (RuntimeError, InterruptedError, TimeoutError, ValueError) as exc:
            status = str(exc)
        finally:
            if status != "sealed":
                send(self.station, b"takeover\n")
                send(self.host, b"takeover\n")
            try:
                self.host_exit = reap(self.host, 5)
            finally:
                self.station_exit = reap(self.station, 75)
        return status


class Local(Supervisor):
    foreground = False

    def __init__(self, folder, reg):
        super().__init__()
        self.folder = folder
        self.snapshot = folder / "snapshot"
        self.reg = reg
        self.buffer = b""
        self.env = dict(
            PATH="/usr/bin:/bin",
            HOME=str(Path.home()),
            PYTHONNOUSERSITE="1",
            OPENBLAS_NUM_THREADS="1",
            OMP_NUM_THREADS="1",
            VECLIB_MAXIMUM_THREADS="1",
            MKL_NUM_THREADS="1",
        )

    def start_station(self):
        with (self.folder / "station.stderr").open("xb") as err:
            self.station = subprocess.Popen(
                [str(PYTHON), "-B", "-s", "-m", "runner.nero_session"],
                cwd=self.snapshot,
                env=self.env,
                stdin=subprocess.PIPE,
                stdout=subprocess.PIPE,
                stderr=err,
                start_new_session=True,
            )
        os.set_blocking(self.station.stdout.fileno(), False)

    def port(self):
        try:
            more = os.read(self.station.stdout.fileno(), 16)
        except BlockingIOError:
            return None
        self.buffer += more
        check(len(self.buffer) <= 6, "invalid port")
        if more:
            return None
        self.station.stdout.close()
        check(self.buffer.endswith(b"\n") and self.buffer[:-1].isdigit(), "invalid port")
        return int(self.buffer[:-1])

    def bind(self):
        page = self.snapshot / "page.sha256"
        check(page.resolve() == page and page.stat().st_mode & 0o777 == 0o400, "page not sealed")
        self.pin = binding(self.reg, page.read_text("ascii"))
        self.bound = canonical(dict(binding_sha256=self.pin, bound_ns=uptime()))
        seal(self.folder / "binding.json", self.bound)

    def start_host(self, port):
        host, pin = host_artifact(self.foreground)
        binary = self.snapshot / host
        read(binary, pin)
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
        if not self.foreground:
            check(send(self.host, handshake(self.reg)), "registration_failed")

    def online(self):
        return (self.snapshot / "online").is_file()

    def closed(self):
        return (self.snapshot / "closed").is_file()

    def verify(self):
        read(self.folder / "binding.json", sha(self.bound))
        native = json.loads((self.folder / "native.json").read_bytes())
        report = json.loads((self.snapshot / "runner/out/session/report.json").read_bytes())
        check(
            native["registration"] == self.reg
            and native["operator"] == "unverified"
            and native["stopped"] is False
            and uptime() < self.reg["expires_ns"],
            "invalid audit",
        )
        check(binding(self.reg, sha(report["session"].encode("ascii"))) == self.pin, "session changed")
        check(
            report["source"] == "unverified"
            and report["source_consistent"] is True
            and report["identity"] == "unverified"
            and report["score"] is False
            and report["certified"] is False,
            "invalid station",
        )
        check(self.station_exit == int(report["status"] != "reviewed"), "station exit mismatch")
        return report["status"]


def main():
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--check", action="store_true")
    mode.add_argument("--run", action="store_true")
    args = parser.parse_args()
    files, policy = assemble()
    manifest = {name: sha(raw) for name, raw in files.items()}
    if args.check:
        print("assembly", digest(manifest), len(files))
        return 0
    os.umask(0o077)
    folder = ROOT / "runner/out" / ("supervised-" + secrets.token_hex(16))
    check(folder.resolve() == folder, "redirected output")
    folder.mkdir(parents=True, exist_ok=False)
    print(folder, flush=True)
    snapshot = folder / "snapshot"
    for name, raw in files.items():
        seal(snapshot / name, raw, 0o500 if name == HOST else 0o400)
    seal(snapshot / "sources.json", canonical({name: manifest[name] for name in SOURCES}))
    reg = registration(uptime())
    registration_bytes = canonical(
        dict(
            registration=reg,
            registration_sha256=digest(reg),
            policy_sha256=policy,
            files=manifest,
            source="unverified",
            case="cube",
            score=False,
        )
    )
    seal(folder / "registration.json", registration_bytes)
    driver = Local(folder, reg)
    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, driver.cancel)
    result = dict(status="aborted", operator="unverified", score=False)
    try:
        status = driver.supervise()
        result["status"] = status
        if status == "sealed":
            result["status"] = "verification_failed"
            read(folder / "registration.json", sha(registration_bytes))
            for name, expected in manifest.items():
                read(snapshot / name, expected)
            result["status"] = driver.verify()
        return int(result["status"] != "reviewed" or driver.station_exit != 0)
    finally:
        outputs = ["native.json", "binding.json", "snapshot/runner/out/session/report.json"]
        result.update(
            evidence={name: sha((folder / name).read_bytes()) for name in outputs if (folder / name).is_file()},
            events=driver.events,
            station_exit=getattr(driver, "station_exit", None),
            host_exit=getattr(driver, "host_exit", None),
            ended_ns=uptime(),
        )
        seal(folder / "result.json", canonical(result))


if __name__ == "__main__":
    sys.exit(main())
