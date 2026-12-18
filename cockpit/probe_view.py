"""Read-only live observer of a capability probe run, for this Mac. Nothing here can reach the probe page.

Reads the probe's JSON-lines stream on 127.0.0.1:8785 (an ssh tunnel to the Mac running cockpit/probe.py) and
serves http://127.0.0.1:8783/: the same stations redrawn from the run's seed, with every pointer, key and text
event overlaid as it arrives. Kept up by `scripts/live_agents.sh install probe`.
"""

import json
import socket
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

from cockpit import probe

PORT = 8783


class Feed:
    """The current run's stream lines; a new run header starts a new generation."""

    def __init__(self):
        self.changed = threading.Condition()
        self.lines, self.generation, self.link = [], 0, "connecting"

    def add(self, msg):
        with self.changed:
            if msg.get("type") == "run":
                self.lines, self.generation = [], self.generation + 1
            self.lines.append(msg)
            self.changed.notify_all()

    def read(self, port=probe.STREAM_PORT):
        while True:
            try:
                with socket.create_connection(("127.0.0.1", port), timeout=5) as conn, conn.makefile("rb") as lines:
                    conn.settimeout(None)
                    self.link = "connected"
                    for line in lines:
                        self.add(json.loads(line))
            except (OSError, ValueError) as exc:
                self.link = f"no stream ({exc.__class__.__name__}), retrying"
            time.sleep(1)


def handler(feed):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def do_GET(self):
            path = self.path.split("?")[0]
            if path == "/events":
                return self.events()
            if path not in probe.ASSETS:
                return self.send_error(404)
            data = probe.page(probe.loaded(), path, "view")
            self.send_response(200)
            self.send_header("Content-Type", probe.ASSETS[path][1])
            self.send_header("Content-Length", str(len(data)))
            self.send_header("Content-Security-Policy", probe.CSP)
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(data)

        def events(self):
            self.send_response(200)
            self.send_header("Content-Type", "text/event-stream")
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            generation, sent = -1, 0
            try:
                while True:
                    with feed.changed:
                        feed.changed.wait_for(
                            lambda g=generation, n=sent: feed.generation != g or len(feed.lines) > n, timeout=15
                        )
                        if feed.generation != generation:
                            generation, sent = feed.generation, 0
                        batch, sent = feed.lines[sent:], len(feed.lines)
                    # an empty comment keeps the connection alive while no run is streaming
                    self.wfile.write(b"".join(b"data: " + json.dumps(m).encode() + b"\n\n" for m in batch) or b":\n\n")
                    self.wfile.flush()
            except OSError:
                return

    return Handler


def main(port=PORT):
    feed = Feed()
    threading.Thread(target=feed.read, daemon=True).start()
    ThreadingHTTPServer(("127.0.0.1", port), handler(feed)).serve_forever()


if __name__ == "__main__":
    main(int(sys.argv[1]) if len(sys.argv) > 1 else PORT)
