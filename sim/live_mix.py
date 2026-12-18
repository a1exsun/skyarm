"""Still NERO station for reviewing mixed parcels (sim/parcel_mix.py) on the live stream of sim/live.py. Arms hold.

The scene is the J02 station of sim/NERO.md (two stock NERO arms from agx_arm_sim 10eb262 with their own grippers,
either side of the flat belt, receiver rack) with its single J02 cube removed and mixed parcels put on the belt.
Each batch draws six parcels of mixed shape and size class with free yaw and label face, spot and tape, lays them
on the belt front to back, lets physics settle them at 1x clock with the arms holding a bent standby pose, then
keeps the settled scene up for review. Arms move only under Skydive commands, which this file never sends.

  sim/.venv/bin/python -m sim.live_mix show [HOLD_S]    batches forever, each held HOLD_S seconds (default 60)
  sim/.venv/bin/python -m sim.live_mix mjb ARGS OUT     one batch's compiled model (JSON), for the viewer
  sim/.venv/bin/python -m sim.live_mix mjb-j02 ARGS OUT one J02 Skydive item's model (Item fields), for the viewer
  sim/.venv/bin/python -m sim.live_mix mjb-desk ARGS OUT the same item at the desk, whose lanes sit within reach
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
from sim import nero_index as idx
from sim import nero_integrated as planner
from sim import nero_mixed as mixed

sys.path.insert(0, str(Path(__file__).resolve().parent))  # parcel_mix keeps its flat sim/ imports
import parcel_mix as pm  # noqa: E402

FRONT, GAP = -0.30, 0.06  # first parcel's front edge upstream of the arms, and the spacing behind it
SETTLE = 4.0  # seconds of physics before a batch counts as settled
STATION = "松灵 NERO × 2 · 原装夹爪 · 原厂模型 10eb262"
STANDBY = np.array([0.0, 0.9, 0.0, 1.6, 0.0, 0.8, 0.0])  # joints 1 to 7, bent over the belt and clear of parcels


def item(args):
    tuples = dict(size=tuple(args["size"]), offset=tuple(args["offset"]), lumps=tuple(map(tuple, args["lumps"])))
    return pm.Item(**args | tuples)


def build(args):
    """args: {"items": [Item fields], "pos": [[x, y, z]]}. The same call on the station and in the viewer."""
    spec = idx.spec()
    spec.delete(spec.body("feed_000"))  # the J02 cube; the mixed parcels take its place on the flat belt
    for i, (a, p) in enumerate(zip(args["items"], args["pos"], strict=True)):
        pm.add_parcel(spec, item(a), f"p{i}", tuple(p))  # rigid body p{i}, or a bag as flex p{i}_bag
    return spec.compile()


def home(model):
    """Both arms bent over the belt, grippers down, with gravity feed-forward servo targets so they stay there."""
    data = mujoco.MjData(model)
    arm = planner.press.Arm()
    hold = STANDBY + arm.pose(STANDBY)[3] / arm.gain
    for i, q in enumerate(np.r_[STANDBY, 0.0, STANDBY, 0.0]):
        data.qpos[model.jnt_qposadr[model.actuator_trnid[i, 0]]] = q  # policy: allow B2 private -- initial home pose
    data.ctrl[:] = np.r_[hold, 0.0, hold, 0.0, 0.0]
    mujoco.mj_forward(model, data)
    return data


def batch(rng):
    """Six parcels, one of each shape first, front to back on the belt."""
    shapes = list(pm.SHAPES)
    random.shuffle(shapes)
    classes = [(s, random.choice(pm.SIZES)) for s in shapes]
    classes += random.sample([(s, z) for s in pm.SHAPES for z in pm.SIZES], 8)
    items, pos, front = [], [], FRONT
    for shape, size in classes[:6]:
        it = pm.draw(rng, shape, size)
        c, s = abs(np.cos(it.yaw)), abs(np.sin(it.yaw))
        dx = it.size[0] * c + it.size[1] * s
        items.append(dataclasses.asdict(it))
        lift = 0.004 if shape == "bag" else 0.002  # a bag's 3 mm node radius sits on the belt
        pos.append([front - dx / 2, 0.0, it.size[2] / 2 + lift])  # the J02 belt top is z = 0
        front -= dx + GAP
    return dict(items=items, pos=pos)


def describe(args):
    """HUD lines, one per parcel: what the owner checks by eye. Codes stay out."""
    ev = dict(station=STATION, source="still, arms hold standby")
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
        model = build(args)
        data = home(model)
        ev = describe(args)
        pub.start("mix", args, model.nq)
        start = time.monotonic()
        for k in range(round(SETTLE / model.opt.timestep)):
            mujoco.mj_step(model, data)
            if k % live.EVERY == 0:
                pub.frame(data, ev)
                time.sleep(max(0.0, start + data.time - time.monotonic()))
        ev["state"] = "settled"
        while time.monotonic() - start < SETTLE + hold:
            pub.frame(data, ev)  # the settled state, unchanged, so a late viewer still sees it
            time.sleep(0.5)


def save(args, path):
    mujoco.mj_saveModel(build(args), path, None)


def save_j02(args, path):
    """The Skydive J02 station with one mixed parcel, as the cell streams it (sim/nero_mixed.py)."""
    mujoco.mj_saveModel(mixed.build(args), path, None)


if __name__ == "__main__":
    if sys.argv[1:2] == ["mjb"]:
        save(json.loads(sys.argv[2]), sys.argv[3])
    elif sys.argv[1:2] == ["mjb-j02"]:
        save_j02(json.loads(sys.argv[2]), sys.argv[3])
    elif sys.argv[1:2] == ["mjb-desk"]:
        mujoco.mj_saveModel(mixed.build(json.loads(sys.argv[2]), desk=True), sys.argv[3], None)
    elif sys.argv[1:2] == ["show"]:
        show(float(sys.argv[2]) if len(sys.argv) > 2 else 60.0)
    else:
        raise SystemExit(__doc__)
