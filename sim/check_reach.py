"""Kinematic reachability and swept-clearance check (no physics stepping, no rendering).

For every outlet and the parcel classes of ADR 0001 section 5.1, solve IK for the above and release poses of each arm
that may place there (left: all, right: scene.RIGHT_OUTLETS) and run the planning sweep (20 mm margin, held-parcel
phantom) on the straight descent. Big boxes (350x250x200) are left-only and must reach all five outlets.

Usage: .venv/bin/python check_reach.py    -> prints a table, writes out/check_reach.json, exit 1 on any failure
"""

import json
import pathlib
import sys

import ik
import numpy as np
import scene
import skills
from sweep import Sweep

PARCELS = {"220x160x80": (0.22, 0.16, 0.08), "300x220x110": (0.30, 0.22, 0.11), "350x250x200": (0.35, 0.25, 0.20)}
OUT = pathlib.Path(__file__).resolve().parent / "out"


def main() -> int:
    m = scene.build([]).compile()
    arms = {s: ik.ArmIK(m, s) for s in ("left", "right")}
    sw = Sweep()
    rows, bad = [], 0
    for pname, size in PARCELS.items():
        L, W, h = size
        for k, (x, y, yaw) in scene.OUTLETS.items():
            # left: centred top suction; right: gripped across the height at the +x end (only +x take-away outlets)
            for side in ("left", "right"):
                if side == "right" and (k not in scene.RIGHT_OUTLETS or h > 0.13):
                    continue
                if side == "left":
                    zc = scene.BELT_Z + 0.006 + h / 2
                    R = ik.down(yaw)
                    off = np.array([0.0, 0.0, h / 2])
                    tcp = lambda c, R=R, off=off: np.asarray(c) - R @ off  # noqa: E731
                    sw.hold("left", (L, W, h), off)
                    allow = [("phantom_left", f"outlet_{k}")]
                else:
                    zc = scene.BELT_Z + 0.003 + h / 2
                    R = skills.grip_frame((-1, 0, 0), (0, 0, 1))
                    off = np.array([0.0, 0.0, L / 2 - 0.025])
                    x = x + scene.OUTLET_HALF[0] + 0.065 - L / 2  # gripped end overhangs the plate end
                    tcp = lambda c, R=R, off=off: np.asarray(c) - R @ off  # noqa: E731
                    sw.hold("right", (W, h, L), off)
                    allow = [("phantom_right", f"outlet_{k}"), ("right_", f"outlet_{k}"), ("right_", f"bin_{k}")]
                a = arms[side]
                above, down_ = tcp([x, y, zc + 0.12]), tcp([x, y, zc])
                qa, oka, *_ = a.solve(above, R, ik.seed_for(a, above))
                qd, okd, *_ = a.solve(down_, R, qa) if oka else (None, False)
                other = "right" if side == "left" else "left"
                hit = None
                if oka and okd:
                    path = qa + np.outer(np.linspace(0, 1, 15), qd - qa)
                    hit = sw.check(side, path, np.array(scene.HOME[other]), allow)
                ok = oka and okd and hit is None
                bad += not ok
                rows.append({"parcel": pname, "outlet": k, "arm": side, "ik_above": oka, "ik_release": okd,
                             "sweep": hit, "ok": ok})  # fmt: skip
                sw.hold(side, None)
    for r in rows:
        sweep_txt = "clear" if r["sweep"] is None else r["sweep"]["pair"]
        print(f"{r['parcel']:12s} {r['outlet']} {r['arm']:5s} ik={r['ik_above']!s:5} {r['ik_release']!s:5} "
              f"sweep={sweep_txt} {'OK' if r['ok'] else 'FAIL'}")  # fmt: skip
    big = [r for r in rows if r["parcel"] == "350x250x200"]
    reach_all = {r["outlet"] for r in big if r["ok"]} == set(scene.OUTLETS)
    print("350 box reaches all outlets with the left arm:", reach_all)
    OUT.mkdir(exist_ok=True)
    (OUT / "check_reach.json").write_text(json.dumps({"rows": rows, "big_reaches_all": reach_all}, indent=1))
    return 0 if bad == 0 and reach_all else 1


if __name__ == "__main__":
    sys.exit(main())
