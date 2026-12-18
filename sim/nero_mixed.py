"""Mixed parcels for the J02 dual NERO station: one sim/parcel_mix.py item per trial, named feed_000.

The parcel carries a J02 public table code, an unlisted code or a blank label. Its shape, size, yaw and label
placement come from parcel_mix.draw. Nothing here routes, picks a point or knows a lane.
"""

import dataclasses
import sys
from pathlib import Path

import mujoco
import numpy as np

from perception import feed_read
from sim import nero_index as idx

sys.path.insert(0, str(Path(__file__).resolve().parent))  # parcel_mix keeps its flat sim/ imports
import parcel_mix as pm  # noqa: E402

TABLE = Path(__file__).resolve().parents[1] / "evaluation/nero_routes_v2.txt"
START = -0.57  # infeed centre of the J02 cube; longer parcels start further upstream


def codes():
    return [line.split()[0] for line in TABLE.read_text(encoding="utf-8").splitlines() if line.startswith("SA")]


def draw(rng):
    """Any shape and size class, free yaw and label placement; listed, unlisted or blank code."""
    item = pm.draw(rng, str(rng.choice(pm.SHAPES)), str(rng.choice(pm.SIZES)))
    listed = codes()
    kind = rng.choice(["listed"] * 6 + ["unlisted", "blank"])
    code = None
    if kind == "listed":
        code = str(rng.choice(listed))
    elif kind == "unlisted":
        code = next(c for c in (f"SA{rng.integers(10**8):08d}" for _ in range(100)) if c not in listed)
    return dataclasses.replace(item, code=code)


def seeded(seed):
    """The item a J02 fixture number stands for: a fresh draw from its own seed, as plain fields."""
    return dataclasses.asdict(draw(np.random.default_rng(seed)))


def item(args):
    tuples = dict(size=tuple(args["size"]), offset=tuple(args["offset"]), lumps=tuple(map(tuple, args["lumps"])))
    return pm.Item(**args | tuples)


def build(args):
    """args: parcel_mix Item fields. The J02 station with this parcel on the infeed instead of the J02 cube."""
    it = item(args)
    spec = idx.spec()
    spec.delete(spec.body("feed_000"))
    c, s = abs(np.cos(it.yaw)), abs(np.sin(it.yaw))
    dx = it.size[0] * c + it.size[1] * s
    pos = (START + 0.03 - dx / 2, 0.0, it.size[2] / 2 + 0.002)
    pm.scene.add_parcel(spec, pm.parcel(it, "feed_000", pos))
    for side in (-1, 1):  # side guides: a yawed tube walks sideways on the belt. They hang between the 5 mm and
        # 35 mm curtain beams, so every beam still sees every body.
        spec.worldbody.add_geom(
            name=f"guide_{'lr'[side > 0]}", type=mujoco.mjtGeom.mjGEOM_BOX, size=[0.75, 0.005, 0.009],
            pos=[-0.67, side * 0.315, 0.021], rgba=[0.75, 0.75, 0.72, 1],
        )  # fmt: skip
    spec.worldbody.add_camera(name="feed_top", pos=[0, 0, 1.4], fovy=45)
    for camera, (x, y) in feed_read.CAMERAS.items():
        spec.worldbody.add_camera(name=camera, pos=[x, y, 1.4], fovy=11.5)
    return spec.compile()
