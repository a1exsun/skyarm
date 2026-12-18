"""Read-only live state stream of a running station on 127.0.0.1, and a scripted public demo that feeds it.

The stream is JSON lines out only: the socket's read side is shut at accept, so no client can steer the run.
  {"type":"item","item":N,"build":"printed","fixture":F,"commit":SHA,"nq":NQ}  once per item, rebuilt by the viewer
  {"type":"frame","item":N,"t":T,"qpos":[...],"ev":{...}}                         every EVERY steps (31 Hz at 2 ms)
  {"type":"result","item":N,...}                                                  the item's conclusion
Expected lanes and verdicts go out only in "result", after the item is over.

  sim/.venv/bin/python -m sim.live demo [ROUNDS]           scripted public fixtures 0 to 3 at 1x clock
  sim/.venv/bin/python -m sim.live mjb BUILD FIXTURE OUT   one item's compiled model, for the viewer
"""

import json
import socket
import subprocess
import sys
import tempfile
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

    def start(self, build, fixture, nq):
        self.item += 1
        self.publish(dict(type="item", item=self.item, build=build, fixture=fixture, commit=commit(), nq=nq))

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


def save(build, fixture, path):
    """Compile an item's model from this checkout and write it as MJB, so a viewer never imports the station code."""
    import mujoco

    if build != "printed":
        raise ValueError(f"unknown build {build}")
    from sim import nero_printed_trial as trial

    mujoco.mj_saveModel(trial.build(fixture)[1], path, None)


def demo(rounds):
    """Run the public scripted fixtures through nero_printed_trial.run, publishing and pacing every Cell step."""
    from sim import nero_integrated_trial as prior
    from sim import nero_printed_trial as trial

    pub = Publisher()
    plain = prior.Cell.step
    ev = {}
    clock = {}

    def step(cell):
        plain(cell)
        data = cell.data
        k = round(data.time / cell.model.opt.timestep)
        if k % EVERY:
            return
        if k == EVERY:
            clock["epoch"] = time.monotonic() - data.time
        pub.frame(data, ev)
        lag = clock["epoch"] + data.time - time.monotonic()
        if lag > 0:
            time.sleep(lag)

    prior.Cell.step = step  # shortcut: demo-only patch of the scripted run, the Skydive path hooks runner.j02_station
    cases = [(0, "B"), (1, "C"), (2, "Q"), (3, "Q"), (0, "D")]  # public fixtures and their scripted lanes
    for r in range(rounds):
        for i, (fixture, lane) in enumerate(cases):
            ev.clear()
            ev.update(source="script", lane=lane)
            _, model = trial.build(fixture)
            pub.start("printed", fixture, model.nq)
            started = time.monotonic()
            with tempfile.TemporaryDirectory() as tmp:  # demo traces are not evidence, keep them off the trial budget
                trial.OUT = Path(tmp)
                trial.run(f"{r}_{i}", fixture, lane)
                report = json.loads((trial.OUT / f"{r}_{i}/trial/report.json").read_text())
            pub.result(source="script", lane=lane, error=report["error"], seconds=round(time.monotonic() - started, 1))


if __name__ == "__main__":
    if sys.argv[1:2] == ["mjb"]:
        save(sys.argv[2], int(sys.argv[3]), sys.argv[4])
    elif sys.argv[1:2] == ["demo"]:
        demo(int(sys.argv[2]) if len(sys.argv) > 2 else 1)
    else:
        raise SystemExit(__doc__)
