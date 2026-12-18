"""Skydive capability probe server. Loopback page, append-only event log, read-only JSON-lines stream.

No simulator, no robot, no scoring: runner/probe_score.py scores a run folder offline.
  page    http://127.0.0.1:8784/   cockpit/probe.html + probe.js + probe.css, session and seed in the page
  log     POST /api/log            {"seq": n, "events": [...]} -> runner/out/probe-*/events.jsonl, one event a line
  stream  127.0.0.1:8785           {"type":"run",...} then {"type":"events","rx":wall,"events":[...]} lines; the read
                                   side is shut at accept, as in sim/live.py, so no client can steer the run
Run on the Mac that Skydive watches:  sim/.venv/bin/python -m cockpit.probe --open
"""

import argparse
import hashlib
import json
import secrets
import socket
import subprocess
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, HTTPServer
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
HERE = ROOT / "cockpit"
PAGE_PORT, STREAM_PORT = 8784, 8785
PROMPT = ROOT / "runner/probe_prompt.txt"
PROMPT_SHA256 = "8e1781cc334a33b1e3dad795906178560a983a41a1c06baca79669edc34757e4"
ASSETS = {
    "/": ("probe.html", "text/html; charset=utf-8"),
    "/probe.js": ("probe.js", "text/javascript"),
    "/probe.css": ("probe.css", "text/css"),
}
CSP = (  # the j01_gateway policy (not imported: that module pulls numpy) plus nothing
    "default-src 'none'; script-src 'self'; style-src 'self'; connect-src 'self'; "
    "img-src 'none'; frame-src 'none'; worker-src 'none'; frame-ancestors 'none'; base-uri 'none'; form-action 'none'"
)
MAX_BODY = 256 * 1024
MAX_EVENTS = 400


def sha256(data):
    return hashlib.sha256(data).hexdigest()


def page(assets, path, mode, session="", seed=0):
    data = assets[path]
    if path == "/":
        data = data.replace(b"__SESSION__", session.encode()).replace(b"__SEED__", str(seed).encode())
        data = data.replace(b"__MODE__", mode.encode())
    return data


def loaded():
    return {path: (HERE / name).read_bytes() for path, (name, _) in ASSETS.items()}


def finite_only(name):
    raise ValueError(f"non-finite {name}")


def valid_events(body):
    """The page's batch: a seq and a short list of JSON objects with a type. None if anything else."""
    try:
        batch = json.loads(body, parse_constant=finite_only)
    except (ValueError, RecursionError):
        return None
    if type(batch) is not dict or set(batch) != {"seq", "events"} or type(batch["seq"]) is not int:
        return None
    events = batch["events"]
    if type(events) is not list or not 0 < len(events) <= MAX_EVENTS:
        return None
    for e in events:
        if type(e) is not dict or type(e.get("type")) is not str or "seq" in e or "rx" in e:
            return None
    return batch


class Stream:
    """Fan-out of JSON lines to read-only clients; a late client first gets the whole run so far."""

    def __init__(self, port):
        self.server = socket.create_server(("127.0.0.1", port))
        self.port = self.server.getsockname()[1]
        self.lock = threading.Lock()
        self.lines, self.clients = [], []
        threading.Thread(target=self._accept, daemon=True).start()

    def _accept(self):
        while True:
            try:
                conn, _ = self.server.accept()
            except OSError:
                return
            conn.shutdown(socket.SHUT_RD)
            conn.settimeout(0.5)  # a stalled viewer is dropped, never allowed to block the page's log requests
            with self.lock:
                if all(self._send(conn, line) for line in self.lines):
                    self.clients.append(conn)

    @staticmethod
    def _send(conn, line):
        try:
            conn.sendall(line)
            return True
        except OSError:
            conn.close()
            return False

    def publish(self, msg):
        line = (json.dumps(msg, ensure_ascii=False, allow_nan=False, separators=(",", ":")) + "\n").encode()
        with self.lock:
            self.lines.append(line)
            self.clients = [c for c in self.clients if self._send(c, line)]

    def close(self):
        self.server.close()
        with self.lock:
            for c in self.clients:
                c.close()


class Run:
    def __init__(self, out, stream, assets, prompt_sha256):
        self.session, self.seed = secrets.token_hex(16), secrets.randbits(31)
        self.name = f"probe-{time.strftime('%Y%m%dT%H%M%S')}-{secrets.token_hex(4)}"
        self.dir = Path(out) / self.name
        self.dir.mkdir(parents=True, exist_ok=False)
        self.lock = threading.Lock()
        self.seq, self.ended = 0, None
        self.stream = stream
        head = dict(type="run", run=self.name, seed=self.seed, prompt_sha256=prompt_sha256)
        meta = head | dict(
            started=time.strftime("%Y-%m-%dT%H:%M:%S%z"),
            assets={path: sha256(data) for path, data in assets.items()},
            stream_port=stream.port,
        )
        (self.dir / "run.json").write_text(json.dumps(meta, indent=1) + "\n")
        self.log = (self.dir / "events.jsonl").open("a", encoding="utf-8")
        stream.publish(head)

    def append(self, batch):
        """True once the batch is on disk. A repeated seq is the page retrying a batch already kept."""
        with self.lock:
            if batch["seq"] <= self.seq:
                return True
            if batch["seq"] != self.seq + 1:
                return False
            rx = round(time.time(), 3)
            for e in batch["events"]:
                self.log.write(json.dumps(dict(seq=batch["seq"], rx=rx) | e, ensure_ascii=False) + "\n")
                if e["type"] == "end" and self.ended is None:
                    self.ended = time.monotonic()
            self.log.flush()
            self.seq = batch["seq"]
            self.stream.publish(dict(type="events", rx=rx, events=batch["events"]))
            return True

    def close(self):
        self.log.close()
        self.stream.publish(dict(type="closed", run=self.name))


def checked(headers, port):
    host = f"127.0.0.1:{port}"
    return headers.get("Host") == host and headers.get("Origin", f"http://{host}") == f"http://{host}"


def server(run, assets, port=PAGE_PORT):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def setup(self):
            super().setup()
            self.connection.settimeout(2)

        def send(self, code, data, kind="application/json"):
            self.send_response(code)
            self.send_header("Content-Type", kind)
            self.send_header("Content-Length", str(len(data)))
            self.send_header("Content-Security-Policy", CSP)
            self.send_header("Cache-Control", "no-store")
            self.send_header("X-Content-Type-Options", "nosniff")
            self.end_headers()
            self.wfile.write(data)

        def do_GET(self):
            if not checked(self.headers, self.server.server_port):
                return self.send(403, b"{}")
            if self.path not in ASSETS:
                return self.send(404, b"{}")
            self.send(200, page(assets, self.path, "probe", run.session, run.seed), ASSETS[self.path][1])

        def do_POST(self):
            h = self.headers
            length = h.get("Content-Length", "")
            if (
                not checked(h, self.server.server_port)
                or self.path != "/api/log"
                or h.get("X-Probe-Session") != run.session
                or h.get("Content-Type") != "application/json"
            ):
                return self.send(403, b"{}")
            if not (length.isascii() and length.isdigit() and 0 < int(length) <= MAX_BODY):
                return self.send(413, b"{}")
            batch = valid_events(self.rfile.read(int(length)))
            if batch is None:
                return self.send(400, b"{}")
            self.send(200 if run.append(batch) else 409, b"{}")

    return HTTPServer(("127.0.0.1", port), Handler)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--port", type=int, default=PAGE_PORT)
    ap.add_argument("--stream", type=int, default=STREAM_PORT)
    ap.add_argument("--out", default=str(ROOT / "runner/out"))
    ap.add_argument("--open", action="store_true", help="open the page in this Mac's default browser")
    ap.add_argument("--linger", type=float, default=20, help="seconds to keep serving after the page logs its end")
    ap.add_argument("--limit", type=float, default=900, help="hard stop in seconds")
    args = ap.parse_args(argv)
    prompt = sha256(PROMPT.read_bytes())
    if prompt != PROMPT_SHA256:
        raise SystemExit(f"{PROMPT} changed: sha256 {prompt}, frozen {PROMPT_SHA256}")
    assets = loaded()
    stream = Stream(args.stream)
    run = Run(args.out, stream, assets, prompt)
    httpd = server(run, assets, args.port)
    httpd.timeout = 0.2
    url = f"http://127.0.0.1:{httpd.server_port}/"
    print(f"probe {url}  stream 127.0.0.1:{stream.port}  log {run.dir}", flush=True)
    if args.open:
        subprocess.run(["/usr/bin/open", url], check=True)
    deadline = time.monotonic() + args.limit
    try:
        while time.monotonic() < deadline and (run.ended is None or time.monotonic() - run.ended < args.linger):
            httpd.handle_request()
    except KeyboardInterrupt:
        pass
    finally:
        httpd.server_close()
        run.close()
        time.sleep(0.5)  # let the stream deliver "closed"
        stream.close()
    print(f"score: {sys.executable} -I {ROOT / 'runner/probe_score.py'} {run.dir}", flush=True)


if __name__ == "__main__":
    main()
