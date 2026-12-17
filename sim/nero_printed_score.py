"""Read-only j02 diagnostics, isolated from selection and trajectory planning."""

import json
from pathlib import Path

import numpy as np

from sim import nero_transfer as tr

ROOT = Path(__file__).resolve().parent / "out/nero_printed/j02"


def score(name):
    folder = ROOT / name / "trial"
    r = json.loads((folder / "report.json").read_text())
    frames = sum(1 + int(scan["lens"] is not None) for scan in r["scans"])
    if frames > 4 or (not r["error"] and frames != 4) or (name == "reject" and (frames != 2 or not r["error"])):
        raise ValueError("unexpected exposures")
    expected = {"initial.xml", "rack.xml", "model.npz", "trace.npz", "receipts.json"}
    expected.update(f"frame{i + 1}.npz" for i in range(frames))
    recorded = {key for key in r["sha256"] if not key.endswith(".py")}
    if recorded != expected or {p.name for p in folder.iterdir()} != expected | {"report.json"}:
        raise ValueError("incomplete evidence")
    for file in folder.iterdir():
        if file.name != "report.json" and tr.digest(file) != r["sha256"][file.name]:
            raise ValueError("changed evidence")
    with np.load(folder / "trace.npz", allow_pickle=False) as trace:
        a = dict(trace)
    with np.load(folder / "model.npz", allow_pickle=False) as model:
        bodies = model["name_body"].tolist()
        limits = model["jnt_range"][2:]
    n = r["steps"]
    np.testing.assert_allclose(a["t"], np.arange(n) * 0.002, atol=1e-9, rtol=0)
    np.testing.assert_allclose(a["final_t"], n * 0.002, atol=1e-9, rtol=0)
    pos = np.vstack((a["qpos"], a["final_qpos"]))[:, 8:]
    vel = np.vstack((a["qvel"], a["final_qvel"]))[:, 7:].reshape(-1, 2, 9)
    margin = np.minimum(pos - limits[:, 0], limits[:, 1] - pos).reshape(-1, 2, 9)
    force = abs(a["actuator_force"][:, :16]).reshape(-1, 2, 8)
    out = dict(
        error=r["error"],
        steps=n,
        lane=r["lane"],
        point=r["point"],
        warnings=a["warnings"][-1],
        iterations=a["niter"].max(),
        feed_mm=a["feed"].sum() * 2,
        belt_mm=a["speed"].sum(0) * 2,
        min_rad=margin[:, :, :7].min(),
        min_finger_mm=margin[:, :, 7:].min() * 1000,
        peak_rad_s=abs(vel[:, :, :7]).max(),
        finger_m_s=abs(vel[:, :, 7:]).max(),
        torque_Nm=force[:, :, :7].max(),
        finger_N=force[:, :, 7].max(),
        rack_N=abs(a["actuator_force"][:, 16]).max(),
    )
    out["seen"] = [
        dict(texts=scan["read"]["texts"], associated=scan["associated"], reasons=scan["reasons"])
        if scan["lens"] is not None
        else scan["reasons"]
        for scan in r["scans"]
    ]
    if r["error"]:
        if name == "reject":
            start, end = r["phases"]["refused"]
            if (
                end - start != 250
                or start != r["error"][0] + 1
                or end != n
                or np.any(a["speed"])
                or np.any(a["feed"][start:])
                or np.any(a["ctrl"] != a["ctrl"][0])
            ):
                raise ValueError("unsafe refusal")
            out["tail"] = end - start
        return out
    spans = {key: slice(*bounds) for key, bounds in r["phases"].items()}
    full = slice(spans["raise"].start, spans["lower"].stop)
    side = "left" if r["side"] == 0 else "right"
    wrist = bodies.index(side + "_link7")
    item = bodies.index("feed_000")
    x = a["xpos"]
    rot = tr.nero_trial.rotations(a["xquat"][:, wrist])
    rel = tr.back(rot, x[:, item] - x[:, wrist])
    for key, span in (("full", full), ("hold", spans["hold"])):
        if span.start < span.stop:
            drift = np.linalg.norm(rel[span] - rel[span.start], axis=1) * 1000
            out[key + "_mm"] = drift.max()
            out[key + "_first"] = int(span.start + np.argmax(drift > 1)) if np.any(drift > 1) else None
    t = a["contact_step"]
    names = np.array(r["geoms"])[a["contact_geom"]]
    parcel = names == "feed_000"
    sign = np.where(parcel[:, 1], 1, -1)
    other = np.where(parcel[:, 1], names[:, 0], names[:, 1])
    frame = a["contact_frame"].reshape(-1, 3, 3)
    normal = frame[:, 0] * sign[:, None]
    world = tr.back(frame, a["contact_force"][:, :3]) * sign[:, None]
    targets = ["receive_" + lane for lane in "ABCDQ"]
    support = []
    for target in targets:
        mask = parcel.any(1) & (other == target)
        support.append(np.bincount(t[mask], weights=world[mask, 2], minlength=n))
    support = np.array(support)
    fingers = [side + "_gripper_link1", side + "_gripper_link2"]
    hands = parcel.any(1) & np.isin(other, fingers)
    pressure = np.bincount(t[hands], weights=a["contact_force"][hands, 0], minlength=n)
    independent = (support > 0) & (pressure == 0)
    bad = []
    valid = []
    for finger in fingers:
        j = bodies.index(finger)
        ids = np.flatnonzero(hands & (other == finger))
        step = t[ids]
        axes = tr.nero_trial.rotations(a["xquat"][step, j])
        surface = a["contact_pos"][ids] - normal[ids] * a["contact_dist"][ids, None] / 2
        ok = tr.pad(tr.back(axes, surface - x[step, j]), tr.back(axes, normal[ids]))
        bad.extend(step[~ok].tolist())
        valid.append(np.bincount(step[ok], minlength=n) > 0)
    start = spans["convey"].start
    stop = spans["stop"]
    air = spans["transfer"]
    turn = tr.nero_trial.rotations(a["xquat"][:, item])
    bottom = x[:, item, 2] - 0.03 * abs(turn[:, 2]).sum(1)
    tilt = np.degrees(np.arccos(np.clip(abs(turn[:, 2]).max(1), 0, 1)))
    unexpected = ~parcel.any(1) | ~np.isin(other, targets + fingers + ["feed_belt"])
    out.update(
        support_steps=(support > 0).sum(1),
        settle=independent[:, spans["settle"]].sum(1),
        stop=independent[:, stop].sum(1),
        peak_support_N=support.max(1),
        travel_mm=1000 * (a["final_qpos"][1] - a["qpos"][start, 1]),
        end_m_s=np.linalg.norm(a["qvel"][stop, 1:4], axis=1).max(),
        plane_mm=bottom[air].min() * 1000,
        release_mm=bottom[spans["release"].start] * 1000,
        peak_deg=tilt[full].max(),
        bad_rows=len(bad),
        first_bad=min(bad, default=None),
        unexpected=int(unexpected.sum()),
        depth_mm=-a["contact_dist"].min() * 1000,
        lock_mm=1000 * abs(a["sensordata"][spans["approach"].start :, 0] - (2 - "ABCDQ".index(r["lane"])) * 0.60).max(),
    )
    if r["hold"]:
        hold = spans["hold"]
        out.update(
            hold_min_mm=bottom[hold].min() * 1000,
            hold_deg=tilt[hold].max(),
            missing=int((~np.all(valid, axis=0)[hold]).sum()),
        )
    return out


if __name__ == "__main__":
    for trial in ("single", "wrong", "turn", "conflict", "blank", "reject"):
        print(trial, json.dumps(score(trial), default=lambda x: x.tolist()))
