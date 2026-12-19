"""回放: stream sealed Skydive desk items to the live viewer, looping, by re-running each item's logged commands.

  sim/.venv/bin/python -m runner.desk_play [--speed X] ARCHIVE...
  sim/.venv/bin/python -m runner.desk_play --frames ARCHIVE...     once each, as fast as it runs, into ARCHIVE/frames.npz

The archives keep contacts, not poses, so each item is re-simulated from its seed with runner/desk_replay.py, which
applies every logged command at its sim time (5037 lands within a millimetre of its archived parcel). The stream is
runner/desk.py's own: its item message, a frame every live.EVERY steps paced to sim time / X, then the archive's
sealed grade as the result, its source marked 回放. A bag simulates slower than real time and plays as fast as it can.
"""

import json
import sys
import time
from pathlib import Path

from runner import desk, desk_replay
from sim import live


def play(folder, pub, speed):
    folder = Path(folder)
    report = json.loads((folder / "report.json").read_text())
    start = time.monotonic()
    k = [0]

    def each(d):
        k[0] += 1
        if k[0] % live.EVERY:
            return
        ev = dict(panel="desk 回放", trial=folder.name, arm=d.arm, belt="run" if d.speed else "stop", last=d.message)
        pub.frame(d.data, ev)
        time.sleep(max(0.0, start + d.data.time / speed - time.monotonic()))

    d = desk_replay.replay(folder, None, pub, each).desk
    while d.steps < report["steps"]:  # the recorded tail after the last command
        d.step()
        each(d)
    grade = json.loads((folder / "grade.json").read_text())
    want, got = grade.get("expected"), grade.get("actual")
    pub.result(
        source=f"回放 {folder.name}", expected=want, landed=got, correct=grade.get("correct"), anomaly=want == "Q",
        isolated=got == "Q", misdelivered=got is not None and got != want, trial=folder.name,
    )  # fmt: skip
    return d


def main(folders, speed):
    pub = live.Publisher()
    while True:
        for folder in folders:
            d = play(folder, pub, speed)
            print(folder, f"t={d.data.time:.1f}", [round(v, 3) for v in d.parcel()], flush=True)


if __name__ == "__main__":
    argv = sys.argv[1:]
    speed = 1.0
    if "--speed" in argv:
        i = argv.index("--speed")
        speed = float(argv.pop(i + 1))
        argv.pop(i)
    frames = "--frames" in argv
    folders = [a for a in argv if a != "--frames"]
    if not folders:
        raise SystemExit(__doc__)
    if frames:  # items sealed before runner/desk.py kept frames.npz
        for folder in folders:
            rec = desk.Recorder(desk.Unstreamed())
            play(folder, rec, float("inf"))
            rec.save(Path(folder) / "frames.npz")
            print(folder, len(rec.t), flush=True)
    else:
        main(folders, speed)
