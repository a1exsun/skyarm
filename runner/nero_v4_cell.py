"""V4 read-only cube worker for the supervised, immutable local snapshot."""

import argparse
import io
import json
import os
import sys
from pathlib import Path

import numpy as np

from runner import nero_interactive as live
from runner import nero_session


class ObservationPage(nero_session.SessionPage):
    def _enabled(self):
        return [] if self.failure or self.terminal else ["estop"]

    def _decide(self, obj):
        self.halt("operator_stop" if type(obj) is dict and obj.get("action") == "estop" else "unexpected_input")
        return dict(result="rejected", reason="interlock")


class ObservationCell(live.Interactive):
    def make_panel(self):
        return ObservationPage(self.box)

    def attempt(self, think):
        self.panel.check()
        if think != 10 or live.base.changed(self.snapshot):
            return "source_changed"
        self.arrive()
        self.panel.deadline = self.panel.clock() + think
        while self.panel.clock() < self.panel.deadline:
            self.step("review")
        self.panel.check()
        return "no_selection"


def main():
    os.umask(0o077)
    port_fd = os.dup(1)
    os.dup2(2, 1)
    root = live.ROOT
    if root != Path.cwd() or root.name != "snapshot" or len(sys.argv) != 1:
        raise ValueError("supervisor snapshot required")
    base = live.base
    files = live.FILES | {Path(__file__).resolve(), Path(nero_session.__file__).resolve()}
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
    args = argparse.Namespace(ready_timeout=30, think=10, result_hold=3)
    drive = plan["drives"]["cube"]
    base.record(
        folder / "intent.json",
        dict(
            source="unverified",
            case="cube",
            mode="v4_observe",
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
    cell = ObservationCell(folder, scene.decode(), drive)
    cell.snapshot = snapshot
    cell.report["status"] = "execution"
    try:
        with (root / "page.sha256").open("xb") as seal:
            seal.write(base.digest(cell.panel.session.encode("ascii")).encode("ascii"))
            seal.flush()
            os.fsync(seal.fileno())
            os.fchmod(seal.fileno(), 0o400)
        live.run(cell, args, port_fd)
        (root / "closed").touch(exist_ok=False)
    finally:
        cell.archive_trace()
    return 1  # Observation never earns an operational success.


if __name__ == "__main__":
    sys.exit(main())
