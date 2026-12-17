"""Read-only k01 scoring, never imported by the plant."""

import hashlib
import json
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent / "out/feed_dock/k01"


def loaded(m, t, receivers):
    n = len(t["t"])
    support = np.zeros((n, 2))
    near = np.full((n, 2), np.inf)
    moving, fixed = receivers[1:]
    cube = int(np.flatnonzero(m["name_geom"] == "feed_000")[0])
    noses = m["geom_pos"][[moving, fixed], 0] + m["geom_size"][[moving, fixed], 0] * [1, -1]
    for j, g in enumerate((moving, fixed)):
        pairs = t["contact_geom"]
        order = (pairs[:, 0] == g) & (pairs[:, 1] == cube)
        reverse = (pairs[:, 1] == g) & (pairs[:, 0] == cube)
        chosen = order | reverse
        if j == 0:
            allowed = chosen.copy()
        else:
            allowed |= chosen
        z = np.einsum("ij,ij->i", t["contact_force"][:, :3], t["contact_frame"][:, 2::3]) * np.where(order, 1, -1)
        mask = chosen & (z > 0)
        step = t["contact_step"][mask]
        np.add.at(support[:, j], step, z[mask])
        np.minimum.at(near[:, j], step, abs(t["contact_pos"][mask, 0] - noses[j]))
    both = np.flatnonzero((support > 0).all(axis=1))
    positive = np.flatnonzero(support.sum(axis=1) > 0)
    if not len(positive) or not len(both):
        return dict(pass_seam=False, reason="no load or no overlap")
    gaps = near[both].sum(axis=1) + np.diff(noses)[0]
    # Closest simultaneously loaded pair, plus worst instantaneous contact spacing.
    body = m["geom_bodyid"][cube]
    center = t["xpos"][:, body]
    addr = m["jnt_dofadr"][m["body_jntadr"][body]]
    vel = t["qvel"][:, addr : addr + 3]
    speed = t["speed"][:, 1:]
    lost = np.flatnonzero(support.sum(axis=1)[positive[0] :] <= 0) + positive[0]
    fixed_only = (support[-250:, 1] > 0).all() and not support[-250:, 0].any()
    side = np.max(abs(center[:, 1])) + np.sqrt(3) * 0.03
    end_speed = np.max(np.linalg.norm(vel[-250:], axis=1))
    error = abs(center[-1, 0] - 7.416)
    diff = np.max(abs(speed[:, 0] - speed[:, 1]))
    return dict(
        pass_seam=bool(
            allowed.all()
            and not len(lost)
            and fixed_only
            and side <= 0.27
            and error <= 0.02
            and end_speed <= 0.01
            and diff <= 0.002
            and gaps.max() <= 0.006000001
            and t["states"][-1] == "clear"
        ),
        first=int(positive[0]),
        both=[int(both[0]), int(both[-1]), len(both)],
        lost=lost.tolist(),
        support_min=float(support.sum(axis=1)[positive[0] :].min()),
        peak=support.max(axis=0).tolist(),
        final_fixed=bool(fixed_only),
        unexpected=int((~allowed).sum()),
        side_bound=float(side),
        center=center[-1].tolist(),
        end_speed=float(end_speed),
        speed_difference=float(diff),
        slip=float(abs(vel[both, 0] - speed[both, 0]).max()),
        minimum_span=float(gaps.min()),
        effective_span=float(gaps.max()),
        worst_retreat=near[both[gaps.argmax()]].tolist(),
        closest_retreat=near[both[gaps.argmin()]].tolist(),
    )


def score(case):
    folder = ROOT / case
    report = json.loads((folder / "report.json").read_text())
    model, trace = {}, {}
    for name, store in (("model.npz", model), ("trace.npz", trace)):
        p = folder / name
        if p.is_symlink() or hashlib.sha256(p.read_bytes()).hexdigest() != report["sha256"][name]:
            raise ValueError("invalid evidence")
        with np.load(p, allow_pickle=False) as packet:
            store.update(packet)
    enc = trace["sensordata"]
    target = 0.6 if case == "empty" else 0.0
    delta = float(abs(enc[-125:, 0] - target).max())
    rate = float(abs(enc[-125:, 1]).max())
    force = float(abs(trace["actuator_force"][:, -1]).max())
    depth = float(-trace["contact_dist"].min(initial=0))
    result = dict(
        case=case,
        error=report["error"],
        steps=len(enc),
        delta=delta,
        rate=rate,
        force=force,
        depth=depth,
        warnings=int(trace["warnings"].max()),
        iterations=int(trace["niter"].max()),
        edges=report["edges"],
    )
    if case == "seam" and len(trace["contact_geom"]):
        result.update(loaded(model, trace, report["receivers"]))
    result["passed"] = bool(
        not report["error"]
        and len(enc) == report["expected"]
        and delta <= 0.001
        and rate <= 0.002
        and abs(enc[:, 0]).max() <= 1.22
        and force <= 600
        and depth <= 0.001
        and not result["warnings"]
        and result["iterations"] < report["iterations"]
        and (not len(trace["contact_geom"]) if case == "empty" else result.get("pass_seam", False))
    )
    return result


if __name__ == "__main__":
    for case in ("empty", "seam"):
        print(json.dumps(score(case), allow_nan=False))
