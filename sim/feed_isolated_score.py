"""Read-only k04 physical checks. Stream evidence in time order, with no plant imports."""

import hashlib
import json
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent / "out/feed_pair/k04"


def packet(file, report):
    path = ROOT / file
    if path.is_symlink() or hashlib.sha256(path.read_bytes()).hexdigest() != report["sha256"][file]:
        raise ValueError("evidence mismatch")
    with np.load(path, allow_pickle=False) as archive:
        return dict(archive)


def local(q, v):
    axis = -q[:, 1:]
    return v + 2 * np.cross(axis, q[:, :1] * v + np.cross(axis, v))


def loads(names, trace, lane, item, side, start):
    n = len(trace["t"])
    # Columns: inlet, movable, fixed. The last two are disjoint even at the seam.
    result = np.zeros((n, 3))
    near = np.full((n, 2), np.inf)
    hand = np.zeros((n, 2), bool)
    if not len(trace["contact_geom"]):
        return result, near, hand, 0
    pairs = names[trace["contact_geom"]]
    right = pairs[:, 1] == item
    relevant = right | (pairs[:, 0] == item)
    other = np.where(right, pairs[:, 0], pairs[:, 1])
    steps = trace["contact_step"] - start
    z = np.einsum("ij,ij->i", trace["contact_frame"][:, 2::3], trace["contact_force"][:, :3]) * np.where(right, 1, -1)
    inlet = other == "feed_belt"
    moving = (other == "receive_" + lane) | np.char.startswith(other, "grade_" + lane + "_")
    fixed = other == "fixed_" + lane
    allowed = inlet | moving | fixed
    for i, mask in enumerate((inlet, moving, fixed)):
        rows = mask & relevant
        np.add.at(result[:, i], steps[rows], z[rows])
        if i:
            positive = rows & (z > 0)
            retreat = abs(trace["contact_pos"][positive, 0] - (6.91 if i == 1 else 6.916))
            np.minimum.at(near[:, i - 1], steps[positive], retreat)
    for i in range(2):
        pad = other == f"{side}_gripper_link{i + 1}"
        hand[steps[relevant & pad & (trace["contact_force"][:, 0] > 0)], i] = True
        allowed |= pad
    return result, near, hand, int((relevant & ~allowed).sum())


def verdict(rows, arm, unload, lane):
    a = arm["k"]
    start = a + arm["phases"]["raise"][0]
    stop = a + arm["phases"]["lower"][1]
    seated = a + arm["phases"]["settle"][0]
    travel = slice(start, stop)
    force = rows["load"]
    inlet, deck, fixed = force.T
    landed = np.flatnonzero(inlet > 0)
    both = np.flatnonzero((deck > 0) & (fixed > 0))
    span = 0.006 + rows["near"][both].sum(1)
    if not len(landed) or not len(both) or stop > len(deck):
        return dict(ok=False, reason="incomplete support")
    relative = rows["wrist"][travel]
    drift = np.linalg.norm(relative - relative[0], axis=1).max()
    gaps = np.flatnonzero((fixed + deck)[seated:] <= 0) + seated
    held = (fixed > 0) & (deck == 0) & ~rows["hand"].any(axis=1)
    last = int(both[-1])
    stable = held[last + 1 :].all() and len(deck) - last > 250
    pos = rows["center"]
    end_speed = np.linalg.norm(rows["velocity"][-250:], axis=1).max()
    belt = rows["belt"]
    diff = abs(belt[both, 0] - belt[both, 1]).max()
    target = abs(pos[-1, 0] - 7.416)
    return dict(
        lane=lane,
        first=int(landed[0]),
        overlap=[int(both[0]), last, len(both)],
        max_span=float(span.max()),
        unsupported=gaps.tolist(),
        max_drift=float(drift),
        stable=bool(stable),
        end_speed=float(end_speed),
        final=pos[-1].tolist(),
        speed_error=float(diff),
        ok=bool(
            (inlet[landed[0] : start] > 0).all()
            and not len(gaps)
            and stable
            and span.max() <= 0.006000001
            and end_speed <= 0.01
            and drift <= 0.001
            and diff <= 0.002
            and target <= 0.02
            and (deck[seated:unload] > 0).all()
            and abs(pos[seated:, 1]).max() + 0.03 * np.sqrt(3) <= 0.27
            and rows["hand"][travel].all()
            and not rows["hand"][seated:].any()
        ),
    )


def score():
    report = json.loads((ROOT / "report.json").read_text())
    model = packet("model.npz", report)
    final = packet("final.npz", report)
    bodies = model["name_body"].tolist()
    names = model["name_geom"]
    arms = {e["lane"]: e for e in report["events"] if e.get("phase") == "arm"}
    unloads = {e["lane"]: e["k"] for e in report["events"] if e.get("phase") == "unload"}
    parts = {lane: [] for lane in "CB"}
    count = unexpected = loaded_motion = warnings = limits = 0
    depth = 0.0
    sweep = False
    bad_lock = 0
    for file in sorted(name for name in report["sha256"] if name.startswith("steps_") and name.endswith(".npz")):
        t = packet(file, report)
        n = len(t["t"])
        end = count + n
        np.testing.assert_allclose(t["t"], np.arange(count, end) * 0.002, rtol=0, atol=1e-8)
        samples = np.arange(count, end, 10)
        np.testing.assert_array_equal(t["sample_step"], samples)
        if t["raw"].shape != (len(samples), 5, 2, 519) or t["ranges"].shape != (len(samples), 5, 444, 2):
            raise ValueError("missing scans")
        depth = max(depth, float(-t["contact_dist"].min(initial=0)))
        warnings += int(t["warnings"].sum())
        limits += int((t["niter"] >= model["iterations"]).sum())
        enc = t["sensordata"]
        moving = (abs(enc[:, 1]) > 0.002) | (abs(t["ctrl"][:, -1] - enc[:, 0]) > 0.001)
        sweep |= bool(moving.any())
        if len(t["contact_geom"]):
            pairs = names[t["contact_geom"]]
            unexpected += int((~np.isin(pairs, ["feed_000", "feed_001"]).any(axis=1)).sum())
        for i, lane in enumerate("CB"):
            item = f"feed_{i:03d}"
            body = bodies.index(item)
            arm = arms.get(lane)
            side = "left" if arm and arm["side"] == 0 else "right"
            wrist = bodies.index(side + "_link7")
            center = t["xpos"][:, body].copy()
            address = model["jnt_dofadr"][model["body_jntadr"][body]]
            load, near, hand, bad = loads(names, t, lane, item, side, count)
            unexpected += bad
            loaded_motion += int(((load[:, 1] > 0) & moving).sum())
            if arm:
                stop = next(
                    (e["k"] for e in report["events"] if e.get("state") == "clear" and e.get("lane") == lane), end
                )
                active = (np.arange(count, end) >= arm["k"]) & (np.arange(count, end) <= stop)
                bad_lock += int((active & ((abs(enc[:, 0] - 0.6 * i) > 0.001) | (abs(enc[:, 1]) > 0.002))).sum())
            parts[lane].append(
                dict(
                    load=load,
                    near=near,
                    hand=hand,
                    center=center,
                    velocity=t["qvel"][:, address : address + 3].copy(),
                    wrist=local(t["xquat"][:, wrist], center - t["xpos"][:, wrist]),
                    belt=t["speed"][:, model["channels"] == lane][:, -2:],
                )
            )
        count = end
    if count != report["steps"] or abs(float(final["t"]) - count * 0.002) > 1e-8:
        raise ValueError("incomplete clock")
    result = dict(
        error=report["error"],
        unexpected=unexpected,
        loaded_motion=loaded_motion,
        depth=depth,
        warnings=warnings,
        limits=limits,
        steps=count,
        sweep=sweep,
        bad_lock=bad_lock,
    )
    result["final_clock"] = float(final["t"])
    result["last_solved"] = count - 1
    result["terminal_velocity"] = {}
    for name in ("receiver_rack", "feed_000", "feed_001"):
        addr = model["jnt_dofadr"][model["body_jntadr"][bodies.index(name)]]
        width = 1 if name == "receiver_rack" else 3
        result["terminal_velocity"][name] = final["qvel"][addr : addr + width].tolist()
    if not count:
        return result | dict(ok=False)
    rows = {
        lane: {key: np.concatenate([p[key] for p in blocks]) for key in blocks[0]} for lane, blocks in parts.items()
    }
    first = arms["C"]["k"] + arms["C"]["phases"]["raise"][0] if "C" in arms else count
    separation = rows["C"]["center"][:first, 0] - rows["B"]["center"][:first, 0]
    result["min_pitch"] = float(separation.min())
    result["conservative_gap"] = float(separation.min() - 0.06 * np.sqrt(3))
    for lane in "CB":
        if lane in arms and lane in unloads:
            result[lane] = verdict(rows[lane], arms[lane], unloads[lane], lane)
    result["ok"] = bool(
        not report["error"]
        and not (unexpected or loaded_motion or warnings or limits or bad_lock)
        and sweep
        and depth <= 0.001
        and result["conservative_gap"] > 0
        and all(result.get(lane, {}).get("ok") for lane in "CB")
    )
    return result


def prefix():
    """Offline only. Compare the full shared prefix, including k02's short last block."""
    ref = ROOT.parent / "k02"
    ledger = ref / "report.json"
    if (
        ledger.is_symlink()
        or hashlib.sha256(ledger.read_bytes()).hexdigest()
        != "9057dd5e3806162f873742efc53422fc6b9edd497a5504e626d8f1e8baffd2db"
    ):
        raise ValueError("baseline")
    old = json.loads(ledger.read_text())
    new = json.loads((ROOT / "report.json").read_text())
    n = min(old["steps"], new["steps"])
    diffs = dict(qpos=0.0, qvel=0.0, ctrl=0.0, feed=0.0, speed=0.0)
    witness = {}
    for start in range(0, n, 1000):
        stop = min(n, start + 1000)
        filename = f"steps_{min(old['steps'], start + 1000):06d}.npz"
        original = ref / filename
        if original.is_symlink() or hashlib.sha256(original.read_bytes()).hexdigest() != old["sha256"][filename]:
            raise ValueError("original trace")
        other = packet(f"steps_{min(new['steps'], start + 1000):06d}.npz", new)
        with np.load(original, allow_pickle=False) as before:
            for key in diffs:
                delta = before[key][: stop - start] - other[key][: stop - start]
                diffs[key] = max(diffs[key], float(abs(delta).max()))
            for k in (36871, 36880):
                if start <= k < stop:
                    witness[k] = [a["sensordata"][k - start, 30:].reshape(5, 5).tolist() for a in (before, other)]
    return dict(count=n, max_abs=diffs, loads=witness)
