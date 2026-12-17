"""A2. Run from repository root with PYTHONPATH=sim."""

import argparse
import json
import math
import random

COUNT = 1000
SEED = 20261217


def errors(p, r, target, rotation):
    distance = math.dist(p, target) * 1000
    cosine = (sum(a * b for a, b in zip(r, rotation, strict=True)) - 1) / 2
    if not math.isfinite(distance) or not math.isfinite(cosine):
        raise ValueError("nonfinite FK")
    return distance, math.degrees(math.acos(max(-1, min(1, cosine))))


def trial(model, arm, index):
    import ik
    import mujoco
    import numpy as np

    data = mujoco.MjData(model)

    def forward(q):
        data.qpos[arm.adr] = q  # policy: allow B2 private -- isolated FK workspace only
        mujoco.mj_forward(model, data)
        site = data.site(arm.site)
        return site.xpos.copy(), site.xmat.copy()

    rng = random.Random(SEED + index)

    def sample():
        return np.array([rng.uniform(a, b) for a, b in zip(arm.lo, arm.hi, strict=True)])

    witness = sample()
    pos, rot = forward(witness)
    attempts = []
    for seed in [ik.seed_for(arm, pos), *(sample() for _ in range(5))]:
        row = dict(initial=seed.tolist(), passed=False)
        attempts.append(row)
        try:
            q, ok, _, _ = arm.solve(pos, rot.reshape(3, 3), seed)
            mm, deg = errors(*forward(q), pos, rot)
            valid = bool(np.all((q >= arm.lo) & (q <= arm.hi)))
            row.update(
                solution=q.tolist(),
                mm=mm,
                deg=deg,
                solver=bool(ok),
                limits=valid,
                passed=bool(ok and valid and mm <= 1 and deg <= 0.5),
            )
        except Exception as exc:
            row["error"] = repr(exc)
        if row["passed"]:
            break
    return dict(
        index=index,
        side=arm.side,
        witness=witness.tolist(),
        xyz=pos.tolist(),
        rotation=rot.tolist(),
        attempts=attempts,
        passed=row["passed"],
    )


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--count", type=int, default=COUNT)
    args = parser.parse_args()
    if not 1 <= args.count <= COUNT:
        parser.error("count outside 1..1000")
    import ik
    import scene

    model = scene.build([]).compile()
    arms = [ik.ArmIK(model, side) for side in ("left", "right")]
    first = solved = 0
    for i in range(args.count):
        row = trial(model, arms[i % 2], i)
        print(json.dumps(row, allow_nan=False), flush=True)
        first += row["attempts"][0]["passed"]
        solved += row["passed"]
    passed = solved >= 990 if args.count == COUNT else None
    print(json.dumps(dict(seed=SEED, denominator=args.count, first=first, solved=solved, passed=passed)))
    return int(passed is False)


if __name__ == "__main__":
    raise SystemExit(main())
