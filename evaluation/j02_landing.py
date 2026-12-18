"""Independent J02 landing grade from a sealed desk trial only. Run with python -I; numpy + json, no sim imports.

usage: j02_landing.py TRIAL_FOLDER EXPECTED_LANE
Physical lane = the only receive_* geom carrying the parcel (positive vertical contact force) over the last 500
steps, with no gripper contact there. A desk trial whose report lists its lanes (world x0, x1, y0, y1 in m) grades by
the lane under the parcel's final centre of mass instead, as a chute would, once receivers carry it through those 500
steps with no gripper contact: a parcel wider than a lane may rest on two pads. Arm-arm and arm-structure contact
steps are counted from the same trace.
"""

import json
import os
import sys

import numpy as np

trial, expected = sys.argv[1], sys.argv[2]
report = json.load(open(os.path.join(trial, "report.json")))
geoms = report["geoms"]  # every geom, then one name per flex (a bag is flex feed_000_bag)
parcel = {i for i, g in enumerate(geoms) if g.startswith("feed_000")}
lanes = {i: g[-1] for i, g in enumerate(geoms) if g.startswith("receive_")}
grip = {i for i, g in enumerate(geoms) if "gripper" in g}
side = {i: g.split("_")[0] for i, g in enumerate(geoms) if g.startswith(("left_", "right_"))}
FIXED = ("feed_belt", "post0", "post1", "crossbeam")
fixed = {i for i, g in enumerate(geoms) if g in FIXED or g.startswith(("receive_", "reflect_", "guide_"))}
arm_steps = set()
structure = {}
steps = report["steps"]
load = np.zeros((steps, 5))
gripped = np.zeros(steps, bool)
order = "ABCDQ"
min_dist = 0.0
for _, _, name in report["blocks"]:
    z = np.load(os.path.join(trial, name), allow_pickle=False)
    for k, (a, b), f, fr, d in zip(
        z["contact_step"], z["contact_geom"], z["contact_force"], z["contact_frame"], z["contact_dist"], strict=True
    ):
        if {side.get(a), side.get(b)} == {"left", "right"}:
            arm_steps.add(int(k))
        if (a in side and b in fixed) or (b in side and a in fixed):
            pair = f"{geoms[a]}|{geoms[b]}" if a in side else f"{geoms[b]}|{geoms[a]}"
            structure.setdefault(pair, set()).add(int(k))
        if a in parcel or b in parcel:
            other = b if a in parcel else a
            fz = (f[:3] @ fr.reshape(3, 3))[2] * (-1 if a in parcel else 1)
            if other in lanes:
                load[k, order.index(lanes[other])] += fz
            if other in grip:
                gripped[k] = True
            min_dist = min(min_dist, float(d))
final = np.load(os.path.join(trial, "final.npz"), allow_pickle=False)["parcel"]
positive = (load > 0).sum(0)
tail = load[-500:]
carriers = [order[j] for j in range(5) if (tail[:, j] > 0).all()]
actual = carriers[0] if len(carriers) == 1 and not gripped[-500:].any() and (tail > 0).sum(1).max() == 1 else None
if "lanes" in report:
    under = [k for k, (x0, x1, y0, y1) in report["lanes"].items() if x0 <= final[0] <= x1 and y0 <= final[1] <= y1]
    rests = (tail.sum(1) > 0).all() and not gripped[-500:].any()
    actual = under[0] if rests and len(under) == 1 else None
out = dict(
    trial=os.path.basename(os.path.normpath(trial)),
    fixture=report["fixture"],
    actual=actual,
    expected=expected,
    correct=actual == expected,
    positive_steps=dict(zip(order, positive.tolist(), strict=True)),
    last_gripper_step=int(np.flatnonzero(gripped)[-1]) if gripped.any() else None,
    tail_load_N=float(tail.sum(1).min()),
    final_m=np.round(final, 6).tolist(),
    max_penetration_mm=-min_dist * 1000,
    steps=steps,
    arm_arm_contact_steps=len(arm_steps),
    arm_structure_contact_steps={k: len(v) for k, v in sorted(structure.items())},
    commands=report.get("commands", 0),
)
print(json.dumps(out, ensure_ascii=False))
