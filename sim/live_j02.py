"""Scripted public J02 fixtures 0 to 3 on the live stream of sim/live.py, at 1x clock. No Skydive.

sim/.venv/bin/python -m sim.live_j02 demo [ROUNDS]
sim/.venv/bin/python -m sim.live_j02 mjb FIXTURE OUT     one item's compiled model, for the viewer
"""

import json
import sys
import tempfile
import time
from pathlib import Path

from sim import live


def save(fixture, path):
    """Compile an item's model from this checkout and write it as MJB, so a viewer never imports the station code."""
    import mujoco

    from sim import nero_printed_trial as trial

    mujoco.mj_saveModel(trial.build(fixture)[1], path, None)


def demo(rounds):
    """Run the public scripted fixtures through nero_printed_trial.run, publishing and pacing every Cell step."""
    from sim import nero_integrated_trial as prior
    from sim import nero_printed_trial as trial

    pub = live.Publisher()
    plain = prior.Cell.step
    ev = {}
    clock = {}

    def step(cell):
        plain(cell)
        data = cell.data
        k = round(data.time / cell.model.opt.timestep)
        if k % live.EVERY:
            return
        if k == live.EVERY:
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
        save(json.loads(sys.argv[2]), sys.argv[3])
    elif sys.argv[1:2] == ["demo"]:
        demo(int(sys.argv[2]) if len(sys.argv) > 2 else 1)
    else:
        raise SystemExit(__doc__)
