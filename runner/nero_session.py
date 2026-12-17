"""Private cube worker for the supervised, immutable local snapshot."""

import argparse
import io
import json
import os
import sys
from pathlib import Path

import numpy as np

from runner import nero_interactive as live


class SessionPage(live.Page):
    def note(self, kind, **details):
        super().note(kind, **details)
        if kind == "state" and not self.online.is_set():
            (live.ROOT / "online").touch(exist_ok=False)


class SessionCell(live.Interactive):
    def make_panel(self):
        return SessionPage(self.box)


def main():
    os.umask(0o077)
    port_fd = os.dup(1)
    os.dup2(2, 1)
    root = live.ROOT
    if root != Path.cwd() or root.name != "snapshot" or len(sys.argv) != 1:
        raise ValueError("supervisor snapshot required")
    base = live.base
    files = live.FILES | {Path(__file__).resolve()}
    snapshot = {p: p.read_bytes() for p in files}
    hashes = {str(p.relative_to(root)): base.digest(v) for p, v in snapshot.items()}
    if hashes != json.loads((root / "sources.json").read_bytes()):
        raise ValueError("snapshot changed")
    case = base.feed_trial.OUT / "a02"
    raw = (case / "plan.json").read_bytes()
    plan = json.loads(raw)
    scene = (case / "cube/scene.xml").read_bytes()
    if (
        base.digest(raw) != base.PIN
        or base.digest(scene) != plan["scenes"]["cube"]
        or plan["stock"] != base.nero.MANIFEST
    ):
        raise ValueError("a02 registration changed")
    folder = root / "runner/out/session"
    folder.mkdir(parents=True)
    with io.BytesIO() as data:
        np.savez_compressed(
            data, **{str(p.relative_to(root)): np.frombuffer(v, dtype=np.uint8) for p, v in snapshot.items()}
        )
        base.save(folder / "sources.npz", data.getvalue())
    base.save(folder / "scene.xml", scene)
    args = argparse.Namespace(ready_timeout=30, think=180, result_hold=20)
    drive = plan["drives"]["cube"]
    base.record(
        folder / "intent.json",
        dict(
            source="unverified",
            case="cube",
            plan=base.PIN,
            stock=base.nero.MANIFEST,
            xml=base.digest(scene),
            drive=drive,
            code=hashes,
            python=sys.version,
            numpy=np.__version__,
            mujoco=sys.modules["mujoco"].__version__,
            clock="monotonic_1x",
            dt=0.002,
            review_only=True,
            limits=vars(args),
        ),
    )
    cell = SessionCell(folder, scene.decode(), drive)
    cell.snapshot = snapshot
    cell.report["status"] = "execution"
    try:
        with (root / "page.sha256").open("xb") as seal:
            seal.write(base.digest(cell.panel.session.encode("ascii")).encode("ascii"))
            seal.flush()
            os.fsync(seal.fileno())
            os.fchmod(seal.fileno(), 0o400)
        status = live.run(cell, args, port_fd)
        (root / "closed").touch(exist_ok=False)
    finally:
        cell.archive_trace()
    return int(status != "reviewed" or not cell.report["source_consistent"])


if __name__ == "__main__":
    sys.exit(main())
