"""Scripted mixed-parcel infeed (sim/parcel_mix.py) on the live stream of sim/live.py, at 1x clock. No Skydive.

sim/.venv/bin/python -m sim.live_mix run [ITEMS]    all shapes and sizes, shuffled per round, fresh draws
sim/.venv/bin/python -m sim.live_mix mjb ARGS OUT   one item's compiled model (Item fields as JSON), for the viewer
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


def item(args):
    return pm.Item(
        **args | dict(size=tuple(args["size"]), offset=tuple(args["offset"]), lumps=tuple(map(tuple, args["lumps"])))
    )


def save(args, path):
    mujoco.mj_saveModel(pm.ex.Sim([pm.parcel(item(args))]).model, path, None)


def describe(it):
    """HUD lines: what the owner checks by eye. The code itself is left out; its outlet shows in the result."""
    return dict(
        source="script",
        shape=it.shape,
        size=f"{it.size_class} {' x '.join(f'{100 * v:.1f}' for v in it.size)} cm",
        mass=f"{it.mass:.2f} kg",
        yaw=f"{np.degrees(it.yaw):.0f} deg",
        label=f"{it.face} ({it.facing}) {it.spot} {100 * it.label:.1f} cm",
        tape=f"{it.cover:.0%}",
    )


def run(count):
    pub = live.Publisher()
    ev = {}
    begin = pm.ex._start

    def start(*args, **kwargs):
        sim, *rest = begin(*args, **kwargs)
        sim.add_step_callback(lambda m, d: pub.frame(d, ev), live.EVERY)
        return (sim, *rest)

    pm.ex._start = start  # shortcut: demo-only hook of the scripted cell; a Skydive station needs its own hook
    rng = np.random.default_rng()
    classes = [(s, z) for s in pm.SHAPES for z in pm.SIZES]
    done = 0
    while done < count:
        random.shuffle(classes)
        for shape, size in classes[: count - done]:
            it = pm.draw(rng, shape, size)
            ev.clear()
            ev.update(describe(it))
            pub.start("mix", dataclasses.asdict(it), None)
            started = time.monotonic()
            rep = pm._safe((it, "parcel_mix/live", True))
            done += 1
            pub.result(
                source="script",
                shape=shape,
                size=size,
                facing=it.facing,
                spot=it.spot,
                receipt=rep.get("receipt"),
                why=rep.get("why"),
                pick=rep.get("pick"),
                scan=rep.get("scan"),
                place=rep.get("place"),
                expected=pm.ex.ROUTES.get(it.code),
                lane=rep.get("outlet"),
                landed=rep.get("outlet_truth"),
                seconds=round(time.monotonic() - started, 1),
            )


if __name__ == "__main__":
    if sys.argv[1:2] == ["mjb"]:
        save(json.loads(sys.argv[2]), sys.argv[3])
    elif sys.argv[1:2] == ["run"]:
        run(int(sys.argv[2]) if len(sys.argv) > 2 else 10**6)
    else:
        raise SystemExit(__doc__)
