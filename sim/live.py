"""Read-only live state stream of a running station on 127.0.0.1. Feeders: sim/live_j02.py, sim/live_mix.py.

The stream is JSON lines out only: the socket's read side is shut at accept, so no client can steer the run.
  {"type":"item","item":N,"build":B,"args":A,"commit":SHA,"nq":NQ}  once per item; the viewer rebuilds B from A
  {"type":"frame","item":N,"t":T,"qpos":[...],"ev":{...}}                         every EVERY steps (31 Hz at 2 ms)
  {"type":"result","item":N,...}                                                  the item's conclusion
Expected lanes and verdicts go out only in "result", after the item is over.
"""

import json
import socket
import subprocess
import threading
import time
from pathlib import Path

PORT = 8781
EVERY = 16
ROOT = Path(__file__).resolve().parent.parent


def commit():
    return subprocess.run(["git", "rev-parse", "HEAD"], cwd=ROOT, capture_output=True, text=True).stdout.strip()


class Publisher:
    def __init__(self, port=PORT):
        self.server = socket.create_server(("127.0.0.1", port))
        self.lock = threading.Lock()
        self.clients = []
        self.header = None
        self.item = 0
        threading.Thread(target=self._accept, daemon=True).start()

    def _accept(self):
        while True:
            conn, _ = self.server.accept()
            conn.shutdown(socket.SHUT_RD)
            conn.settimeout(0.2)  # a stalled viewer is dropped, never allowed to slow the station clock
            with self.lock:
                if self.header is not None and not self._send(conn, self.header):
                    continue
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
        line = (json.dumps(msg, allow_nan=False, separators=(",", ":")) + "\n").encode()
        with self.lock:
            if msg["type"] == "item":
                self.header = line
            self.clients = [c for c in self.clients if self._send(c, line)]

    def start(self, build, args, nq):
        self.item += 1
        self.publish(dict(type="item", item=self.item, build=build, args=args, commit=commit(), nq=nq))

    def frame(self, data, ev):
        self.publish(
            dict(
                type="frame",
                item=self.item,
                t=round(float(data.time), 4),
                wall=time.time(),
                qpos=data.qpos.tolist(),
                ev=ev,
            )
        )

    def result(self, **fields):
        self.publish(dict(type="result", item=self.item) | fields)
