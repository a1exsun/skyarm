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
from sim import nero_integrated_trial as prior

sys.path.insert(0, str(Path(__file__).resolve().parent))  # parcel_mix keeps its flat sim/ imports
import parcel_mix as pm  # noqa: E402

TABLE = Path(__file__).resolve().parents[1] / "evaluation/nero_routes_v2.txt"
START = -0.57  # infeed centre of the J02 cube; longer parcels start further upstream
PLATE = 0.002  # m, top of the bag plate above the fixed belt
# The bag plate's friction. MuJoCo takes the larger of a pair, so a bag rides it at its own 0.35 to 0.55, enough to
# start at belt speed within 0.1 s; at the belt's 0.9 a bag stopped at the belt end could not be pushed off it.
PLATE_FRICTION = 0.3
# Desk receivers: three flat pads level with the belt past its end, 10 mm apart with no wall between them, all inside
# the overview (|y| < 0.58 m at the pad top). Each is 0.37 m wide, wider than the shorter side of any parcel, so a
# parcel too wide for the fingers can still be pushed into one lane and lie on it alone. Q is straight ahead of the
# belt, A on the right arm's side and B on the left's (sim/test_nero_desk.py, Reach and Grade).
DESK_X, DESK_LONG = 0.41, 0.30  # pad centre x and half length: x 0.11 to 0.71
DESK_LANES = {"A": (-0.385, 0.185), "Q": (0.0, 0.185), "B": (0.385, 0.185)}  # centre y and half width
# Sliding friction of the lane pads, a smooth painted table (assumed). MuJoCo takes the larger of a pair, so a parcel
# slides at its own 0.30 to 0.65; at the belt's 1.0 no finger pressing on a parcel's top could drag it along a lane.
DESK_PAD_FRICTION = 0.3
DESK_TABLE = TABLE.parent / "nero_routes_desk.txt"
# Desk arm bases 0.45 m either side of the belt centre line, posts just clear of the 0.36 m belt edge: from 0.64 m a
# stock NERO (0.58 m upper arm plus forearm) could not point its tool straight down over the belt centre.
DESK_MOUNT = 0.45
# A camera on each stock gripper's link7, beside the gripper body, looking along the fingers (link7 +x) with the
# fingers' closing line (link7 z) across the image, as the open-source cockpits mount theirs. The right one is
# mounted mirrored, so at the ready pose both show world +X to the right and +Y up, like the overview.
WRIST = {
    "left": dict(pos=[0.1, 0.045, -0.0235], xyaxes=[0, 0, 1, 0.26, 0.966, 0], fovy=70),
    "right": dict(pos=[0.1, -0.045, -0.0235], xyaxes=[0, 0, -1, 0.26, -0.966, 0], fovy=70),
}
# Desk bags: nodes 0.07 m apart instead of 0.04 m (an L bag has 90 nodes, not 320) and edges 0.4 times the drawn
# constraint time constant (0.019 to 0.023 s). The fine bag ran at a fifth of real time on the second Mac, and its edges were so
# weak against the plate's friction that a finger pushing it sank in and smeared it; this one runs about six times
# faster and a closed gripper pushes it off the belt end whole, still deforming under the finger
# (sim/test_nero_desk.py, Bag).
BAG_PITCH, BAG_STIFFER = 0.07, 0.4
DRIVEN = 17  # arm, gripper and rack actuators the operator commands; a bag plate comes after them
# The vendor MJCF's joint servos (kp 80 / 40 N m/rad) let 40 N at the fingertip push the tool up by centimetres, so a
# finger pushing a parcel climbs onto it. The desk holds joints ten times stiffer, damped in proportion, as a real
# position-controlled arm does; masses, limits, torque limits and the gripper stay the vendor's.
STIFF = 10.0


def codes():
    return [line.split()[0] for line in TABLE.read_text(encoding="utf-8").splitlines() if line.startswith("SA")]


def draw(rng, all_faces=False):
    """Any shape and size class, free yaw and label placement on the top face (all_faces: on any face); listed,
    unlisted or blank code. Top only is a stage-1 simplification while every desk camera looks down; finding a label on
    any face stays the project's aim (runner/AUTOLOOP.md)."""
    item = pm.draw(rng, str(rng.choice(pm.SHAPES)), str(rng.choice(pm.SIZES)), top_only=not all_faces)
    listed = codes()
    kind = rng.choice(["listed"] * 6 + ["unlisted", "blank"])
    code = None
    if kind == "listed":
        code = str(rng.choice(listed))
    elif kind == "unlisted":
        code = next(c for c in (f"SA{rng.integers(10**8):08d}" for _ in range(100)) if c not in listed)
    return dataclasses.replace(item, code=code)


def seeded(seed, all_faces=False):
    """The item a J02 fixture number stands for: a fresh draw from its own seed, as plain fields."""
    return dataclasses.asdict(draw(np.random.default_rng(seed), all_faces))


def item(args):
    tuples = dict(size=tuple(args["size"]), offset=tuple(args["offset"]), lumps=tuple(map(tuple, args["lumps"])))
    return pm.Item(**args | tuples)


def plate(spec, front):
    """A moving belt plate under a bag: surface velocity does not move a flex. It rides 2 mm above the fixed belt,
    below the 5 mm curtain beam, and collides only with the bag (bit 2), so it never rubs the belt or receivers. Its
    front edge stops at the belt end: past it, the plate would carry the bag over the receivers without ever setting it
    down on one, so from there a bag is pushed off like any parcel the belt has brought to its end."""
    belt = spec.geom("feed_belt")
    travel = belt.pos[0] + belt.size[0] - (front + 0.03)
    body = spec.worldbody.add_body(name="feed_plate", pos=[front + 0.03 - 0.75, 0, PLATE - 0.005])
    body.add_joint(
        name="feed_plate", type=mujoco.mjtJoint.mjJNT_SLIDE, axis=[1, 0, 0], range=[-0.05, travel],
        limited=mujoco.mjtLimited.mjLIMITED_TRUE,
    )  # fmt: skip
    body.add_geom(
        name="feed_plate", type=mujoco.mjtGeom.mjGEOM_BOX, size=[0.75, 0.36, 0.005], mass=40, contype=2,
        conaffinity=2, friction=[PLATE_FRICTION, 0.005, 0.0001], rgba=[0.23, 0.29, 0.36, 1],
    )  # fmt: skip
    act = spec.add_actuator(name="feed_plate", trntype=mujoco.mjtTrn.mjTRN_JOINT, target="feed_plate")
    act.set_to_velocity(kv=20000)
    for flex in spec.flexes:
        flex.conaffinity |= 2


class Cell(prior.Cell):
    """The J02 cell whose belt command also drives the bag plate when there is one."""

    def belt(self, speed):
        super().belt(speed)
        if self.model.nu > DRIVEN:
            self.data.ctrl[DRIVEN] = speed


def build(args, desk=False):
    """args: parcel_mix Item fields. The J02 station with this parcel on the infeed instead of the J02 cube. The
    desk station (sim/nero_desk.py) has no lane indexing, so its receivers sit where the arms can drop into them."""
    it = item(args)
    if desk and it.shape == "bag":
        it = dataclasses.replace(it, soft=it.soft * BAG_STIFFER)
    spec = idx.spec()
    if desk:
        for lane in "ABCDQ":  # the desk sorts into three lanes only, and has no lane curtain to reflect
            spec.delete(spec.geom(f"reflect_{lane}"))
            if lane in "CD":
                spec.delete(spec.geom(f"receive_{lane}"))
        for lane, (y, half) in DESK_LANES.items():
            spec.geom(f"receive_{lane}").pos = [DESK_X, y, -0.02]
            spec.geom(f"receive_{lane}").size = [DESK_LONG, half, 0.02]
            spec.geom(f"receive_{lane}").friction[0] = DESK_PAD_FRICTION
        for frame in spec.frames:  # the two arm mounts, then their posts
            if abs(frame.pos[1]) > 0.3:
                frame.pos = [frame.pos[0], np.sign(frame.pos[1]) * DESK_MOUNT, frame.pos[2]]
        for post in ("post0", "post1"):
            x, y, z = spec.geom(post).pos
            spec.geom(post).pos = [x, np.sign(y) * DESK_MOUNT, z]
        for side in ("left", "right"):
            spec.body(f"{side}_link7").add_camera(name=f"{side}_wrist", **WRIST[side])
            for i in range(1, 8):
                servo = spec.actuator(f"{side}_joint{i}")
                servo.gainprm[0] *= STIFF
                servo.biasprm[1] *= STIFF
                servo.biasprm[2] *= np.sqrt(STIFF)
        spec.visual.map.znear = 0.0002  # of the 22 m model extent: 4.5 mm, so a wrist camera sees its own fingers
    spec.delete(spec.body("feed_000"))
    c, s = abs(np.cos(it.yaw)), abs(np.sin(it.yaw))
    dx = it.size[0] * c + it.size[1] * s
    lift = PLATE + 0.004 if it.shape == "bag" else 0.002  # a bag's 3 mm node radius rests on the plate
    front = START + 0.03
    pm.add_parcel(spec, it, "feed_000", (front - dx / 2, 0.0, it.size[2] / 2 + lift), BAG_PITCH if desk else 0.04)
    if it.shape == "bag":
        plate(spec, front)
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
