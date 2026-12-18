"""Still station for reviewing mixed parcels (sim/parcel_mix.py) on the live stream of sim/live.py. Arms never move.

Each batch draws up to six parcels of mixed shape and size class with free yaw and label face, spot and tape, lays
them on the belt front to back, lets physics settle them at 1x clock with the arms holding home, then keeps the
settled scene up for review before the next batch. Arms move only under Skydive commands, which this file never sends.

  sim/.venv/bin/python -m sim.live_mix show [HOLD_S]    batches forever, each held HOLD_S seconds (default 60)
  sim/.venv/bin/python -m sim.live_mix mjb ARGS OUT     one batch's compiled model (JSON), for the viewer
"""

import dataclasses
import json
import random
import sys
import time
from pathlib import Path

import mujoco
import numpy as np

from sim import live

sys.path.insert(0, str(Path(__file__).resolve().parent))  # parcel_mix keeps its flat sim/ imports
import parcel_mix as pm  # noqa: E402

FRONT, BACK, GAP = 0.09, -1.85, 0.05  # belt x span between the end stop and the infeed end, and the spacing
SETTLE = 4.0  # seconds of physics before a batch counts as settled


def item(args):
    tuples = dict(size=tuple(args["size"]), offset=tuple(args["offset"]), lumps=tuple(map(tuple, args["lumps"])))
    return pm.Item(**args | tuples)


def build(args):
    """args: {"items": [Item fields], "pos": [[x, y, z]]}. The same call on the station and in the viewer."""
    pairs = zip(args["items"], args["pos"], strict=True)
    return pm.ex.Sim([pm.parcel(item(a), f"p{i}", tuple(p)) for i, (a, p) in enumerate(pairs)])


def batch(rng):
    """Up to six parcels, one of each shape first, front to back on the belt while the yawed footprints fit."""
    shapes = list(pm.SHAPES)
    random.shuffle(shapes)
    classes = [(s, random.choice(pm.SIZES)) for s in shapes]
    classes += random.sample([(s, z) for s in pm.SHAPES for z in pm.SIZES], 8)
    items, pos, front = [], [], FRONT
    for shape, size in classes:
        it = pm.draw(rng, shape, size)
        c, s = abs(np.cos(it.yaw)), abs(np.sin(it.yaw))
        dx = it.size[0] * c + it.size[1] * s
        if front - dx < BACK:
            continue
        items.append(dataclasses.asdict(it))
        pos.append([front - dx / 2, 0.0, pm.scene.BELT_Z + it.size[2] / 2 + 0.002])
        front -= dx + GAP
        if len(items) == 6:
            break
    return dict(items=items, pos=pos)


def describe(args):
    """HUD lines, one per parcel: what the owner checks by eye. Codes stay out."""
    ev = dict(source="still, arms hold home")
    for i, a in enumerate(args["items"]):
        it = item(a)
        dims = " x ".join(f"{100 * v:.0f}" for v in it.size)
        label = f"label {it.face} ({it.facing}) {it.spot} {100 * it.label:.0f} cm, tape {it.cover:.0%}"
        ev[f"p{i}"] = f"{it.shape} {it.size_class} {dims} cm {it.mass:.2f} kg yaw {np.degrees(it.yaw):.0f}, {label}"
    return ev


def show(hold):
    pub = live.Publisher()
    rng = np.random.default_rng()
    while True:
        args = batch(rng)
        sim = build(args)
        ev = describe(args)
        pub.start("mix", args, sim.model.nq)
        start = time.monotonic()
        for k in range(round(SETTLE / sim.model.opt.timestep)):
            sim.step()
            if k % live.EVERY == 0:
                pub.frame(sim.data, ev)
                time.sleep(max(0.0, start + sim.data.time - time.monotonic()))
        ev["state"] = "settled"
        while time.monotonic() - start < SETTLE + hold:
            pub.frame(sim.data, ev)  # the settled state, unchanged, so a late viewer still sees it
            time.sleep(0.5)


def save(args, path):
    mujoco.mj_saveModel(build(args).model, path, None)


if __name__ == "__main__":
    if sys.argv[1:2] == ["mjb"]:
        save(json.loads(sys.argv[2]), sys.argv[3])
    elif sys.argv[1:2] == ["show"]:
        show(float(sys.argv[2]) if len(sys.argv) > 2 else 60.0)
    else:
        raise SystemExit(__doc__)
