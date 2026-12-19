"""Replay a sealed desk item's commands to a sim time and serve that frozen panel, to see what Skydive saw.

  sim/.venv/bin/python -m runner.desk_replay ARCHIVE [--at SECONDS] [--port 8791]

ARCHIVE is a runner/out/desk/ folder (its commands.json and seed). Each command is applied at the sim time it was
logged, from the same seed, so the state matches the live run as far as the physics repeats. The page and views are
runner/desk.py's own; nothing steps after --at.
"""

import json
import sys
import threading
from http.server import ThreadingHTTPServer
from pathlib import Path

import numpy as np

from runner import desk


def replay(archive, at=None, pub=None, each=None):
    """The desk item posed at sim time `at` (default: after the last command). `pub` gets the desk's item message;
    `each(desk)` runs after every step."""
    folder = Path(archive)
    seed = json.loads((folder / "report.json").read_text())["fixture"]
    log = json.loads((folder / "commands.json").read_text())
    item = desk.Item(seed, pub or desk.Unstreamed())
    d = item.desk

    def step():
        d.step()
        if each:
            each(d)

    at = log[-1][0] if at is None else at
    for t, _, op, value, _ in [c for c in log if c[0] <= at]:
        while d.data.time < t - 1e-9:
            step()
        d.command(op, np.asarray(value) / 1000 if op == "point" else tuple(value) if op == "jog" else value)
    while d.data.time < at - 1e-9:
        step()
    item.pose, item.state = d.data.qpos.copy(), item.read()
    return item


def main(archive, at, port):
    desk.survey(0)  # the reach outline from the kept grid
    item = replay(archive, at)
    threading.Thread(target=item.render, daemon=True).start()
    server = ThreadingHTTPServer(("127.0.0.1", port), desk.handler([item]))
    print(f"t={item.desk.data.time:.2f} parcel={np.round(item.desk.parcel(), 3).tolist()} http://127.0.0.1:{port}/")
    print(json.dumps(item.state["arms"]), flush=True)
    server.serve_forever()


if __name__ == "__main__":
    if len(sys.argv) < 2:
        raise SystemExit(__doc__)
    args = dict(zip(sys.argv[2::2], sys.argv[3::2], strict=True))
    at = float(args["--at"]) if "--at" in args else None
    main(sys.argv[1], at, int(args.get("--port", 8791)))
