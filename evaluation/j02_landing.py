"""Independent J02 landing grade from sealed traces only. Run with python -I; numpy + json, no sim imports.

usage: landing.py RUN_FOLDER EXPECTED_LANE
Physical lane = the only receive_* geom carrying the parcel (positive vertical contact force) over the
last 500 steps, with no gripper contact there. Requested lane, reads and terminal are reported separately.
"""

import glob
import json
import os
import sys

import numpy as np

run, expected = sys.argv[1], sys.argv[2]
(trial,) = glob.glob(os.path.join(run, "snapshot/sim/out/nero_operator/*/trial"))
report = json.load(open(os.path.join(trial, "report.json")))
events = json.load(open(os.path.join(trial, "events.json")))
geoms = report["geoms"]
parcel = {i for i, g in enumerate(geoms) if g.startswith("feed_000")}
lanes = {i: g[-1] for i, g in enumerate(geoms) if g.startswith("receive_")}
grip = {i for i, g in enumerate(geoms) if "gripper" in g}
side = {i: g.split("_")[0] for i, g in enumerate(geoms) if g.startswith(("left_", "right_"))}
arm_steps = set()
FIXED = ("feed_belt", "post0", "post1", "crossbeam")
fixed = {i for i, g in enumerate(geoms) if g in FIXED or g.startswith(("receive_", "reflect_"))}
structure = {}
steps = report["steps"]
load = np.zeros((steps, 5))
gripped = np.zeros(steps, bool)
order = "ABCDQ"
qpos0 = qposN = None
min_dist = 0.0
for _, _, name in report["blocks"]:
    z = np.load(os.path.join(trial, name), allow_pickle=False)
    if qpos0 is None:
        qpos0 = z["qpos"][0, 1:4].copy()
    qposN = z["qpos"][-1, 1:4].copy()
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
final = np.load(os.path.join(trial, "final.npz"), allow_pickle=False)["qpos"][1:4]
positive = (load > 0).sum(0)
tail = load[-500:]
carriers = [order[j] for j in range(5) if (tail[:, j] > 0).all()]
actual = carriers[0] if len(carriers) == 1 and not gripped[-500:].any() and (tail > 0).sum(1).max() == 1 else None
cmd = report["command"] or {}
reads = sorted({c["text"] for e in events if e["kind"] == "publish" for c in (e.get("narrow") or {}).get("codes", [])})
out = dict(
    run=os.path.basename(run),
    fixture=report["fixture"],
    terminal=report["terminal"],
    requested=cmd.get("lane"),
    point=cmd.get("point"),
    narrow_reads=reads,
    actual=actual,
    expected=expected,
    correct=actual == expected,
    positive_steps=dict(zip(order, positive.tolist(), strict=True)),
    last_gripper_step=int(np.flatnonzero(gripped)[-1]) if gripped.any() else None,
    tail_load_N=float(tail.sum(1).min()),
    moved_mm=float((final[0] - qpos0[0]) * 1000),
    final_m=final.round(6).tolist(),
    max_penetration_mm=-min_dist * 1000,
    steps=steps,
    arm_arm_contact_steps=len(arm_steps),
    arm_structure_contact_steps={k: len(v) for k, v in sorted(structure.items())},
)
publish = next((e["ns"] for e in events if e["kind"] == "publish"), None)
commands = [e for e in events if e["kind"] == "command"]
native = json.load(open(os.path.join(run, "native.json")))
handoff = None
for row in open(os.path.join(run, "host.stderr"), "rb").read().split(b"\n"):
    stamp, _, code = row.partition(b" ")
    if code == b"lost_key" and handoff is None:
        handoff = int(stamp)
out.update(
    commands=[(c["command"]["action"], c["command"]["lane"], c["command"]["point"]) for c in commands],
    rejected=[e["kind"] for e in events if e["kind"] in ("post_rejected", "invalid")],
    native_clicks=len(native["clicks"]),
    handoff_to_first_click_s=(native["clicks"][0]["ns"] - handoff) / 1e9 if handoff and native["clicks"] else None,
    handoff_to_last_command_s=(commands[-1]["ns"] - handoff) / 1e9 if handoff and commands else None,
    publish_to_last_command_s=(commands[-1]["ns"] - publish) / 1e9 if commands and publish else None,
)
print(json.dumps(out, ensure_ascii=False))
