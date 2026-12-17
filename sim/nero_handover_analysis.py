"""Read sealed H03 and check alternate H04 static poses. No station or integration."""

import json
from pathlib import Path

import numpy as np

from sim import nero_handover_trial as trial
from sim import nero_outfeed, nero_press, nero_trial

REPORT = "c5567b4ad683273972002f264a18bfa1e116d359de93c2acfd5d3a1cd08ee283"


def angle(matrix):
    return np.degrees(np.arccos(np.clip((np.trace(matrix, axis1=-1, axis2=-2) - 1) / 2, -1, 1)))


def intervals(mask):
    edges = np.flatnonzero(np.diff(np.r_[False, mask, False]))
    return edges.reshape(-1, 2)


def summary(relative, start, stop):
    """Local peak, end and signed small rotation vector in parcel coordinates."""
    delta = relative[start].T @ relative[start:stop]
    a = angle(delta)
    r = delta[-1]
    v = np.array([r[2, 1] - r[1, 2], r[0, 2] - r[2, 0], r[1, 0] - r[0, 1]])
    return np.r_[a.max(), a[-1], v * a[-1] / max(np.linalg.norm(v), 1e-12)]


def audit():
    root = Path(__file__).parent / "out/nero_handover/h03"
    if trial.digest(root / "report.json") != REPORT:
        raise ValueError("changed H03 report")
    report = json.loads((root / "report.json").read_text())
    if trial.digest(root / "trace.npz") != report["sha256"]["trace.npz"]:
        raise ValueError("changed H03 trace")
    with np.load(root / "trace.npz", allow_pickle=False) as a:
        rot = nero_trial.rotations(a["xquat"].reshape(-1, 4)).reshape(-1, 7, 3, 3)
        step = a["contact_step"]
        pair = a["contact_geom"]
        force = a["contact_force"]
        frame = a["contact_frame"].reshape(-1, 3, 3)
        ctrl = a["ctrl"]
        height = a["xpos"][:, 0, 2] - abs(rot[:, 0, 2]) @ trial.HALF
        travel = a["qpos"][:, [23, 24]]
        np.testing.assert_allclose(a["t"], np.arange(16000) * 0.002, atol=1e-8)
    assert np.all((pair == 4).any(1))
    other = np.where(pair[:, 0] == 4, pair[:, 1], pair[:, 0])
    z = np.einsum("ij,ij->i", frame[:, :, 2], force[:, :3]) * np.where(pair[:, 0] == 4, -1, 1)

    def total(geom, values):
        return np.bincount(step, weights=values * (other == geom), minlength=len(rot))

    support = total(0, z)
    fingers = [26, 28, 50, 52]
    normal = np.stack([total(g, force[:, 0]) for g in fingers], 1)
    contacts = np.stack([total(g, 1) for g in fingers], 1)
    loaded = normal > 0
    print(
        "empty after landing",
        [
            (int(t), float(1000 * height[t]))
            for t in np.flatnonzero(np.bincount(step, minlength=len(rot)) == 0)
            if t >= 14091
        ],
    )
    print(
        "positive share",
        np.sum((total(26, z) + total(28, z) > 0)[8250:8750] & (total(50, z) + total(52, z) > 0)[8250:8750]),
    )

    for index, (j, cuts) in enumerate(
        (
            (2, [3974, 4250, 4625, 6000, 7000, 7980, 8250, 8750, 8929]),
            (5, [7980, 7983, 8250, 8750, 8931, 10000, 10500, 13000, 14091, 14903, 14922]),
        )
    ):
        good = loaded[:, 2 * index : 2 * index + 2].all(1)
        print("holds", intervals(good))
        relative = rot[:, j].transpose(0, 2, 1) @ rot[:, 0]
        full = angle(relative[cuts[0]].T @ relative)
        print("first over 3", cuts[0] + np.flatnonzero(full[cuts[0] : cuts[-1]] > 3)[0])
        for start, stop in zip(cuts[:-1], cuts[1:], strict=True):
            print(start, stop, summary(relative, start, stop).round(4), round(full[stop - 1], 4))
        print("whole", summary(relative, cuts[0], cuts[-1]).round(4))
        if index:
            print("continuous", summary(relative, 7983, 14903).round(4))
            for t in np.flatnonzero(~good[7980:14922]) + 7980:
                print(
                    t,
                    contacts[t, 2:].astype(int),
                    normal[t, 2:].round(4),
                    round(support[t], 4),
                    (travel[t] * 1000).round(3),
                    round(1000 * ctrl[t, 15], 3),
                )
    for t in (10500, 12999, 14090, 14091, 14902, 14921):
        print("base up", t, round(np.rad2deg(np.arccos(-rot[t, 0, 2, 2])), 4))


def quintic(duration):
    """Peak speed, acceleration and angular inertial torque of the parcel alone around y."""
    active = 0.8 * duration
    alpha = np.pi * 10 / np.sqrt(3) / active**2
    return np.array([np.pi * 1.875 / active, alpha, alpha * 0.18 * (0.06**2 + 0.08**2) / 12])


def b9(theta):
    """Necessary equal-radius interval for centred B9 and a lower bound on offset torque deficit."""
    axial = 9.81 * np.sin(np.deg2rad(theta))
    tangent = 9.81 * np.cos(np.deg2rad(theta))
    lo, hi = 0.52 * (10 + axial) / 2, 0.52 * (10 - axial) / 2
    if axial <= 0 or lo + hi < tangent:
        raise ValueError("insufficient axial component or friction")
    return np.array(
        [
            0.04 * (tangent - 2 * hi) / axial,
            0.04 * min(tangent + 2 * hi, 2 * lo - tangent) / axial,
            0.025 * axial - 0.012716 * 10 - 0.08 * hi,
        ]
    )


def static(offsets=(0.012, 0.014)):
    """Translate H03 target poses along each local base x axis and re-solve on the same branch."""
    model = nero_outfeed.fixture(0.64)
    arm = nero_press.Arm()
    rows = []
    previous = np.zeros(18)
    samples = list(trial.path())
    ready = samples[120][2]
    for k, (_label, _, original, _, center, state) in enumerate(samples):
        joints = original.copy()
        margin = np.inf
        for i, offset in enumerate(offsets):
            sl = slice(9 * i, 9 * i + 7)
            seed = ready[sl] if k < 120 else original[sl]
            tip, turn, *_ = arm.pose(seed)
            goal = tip + [offset - trial.OFFSET, 0, 0]
            q = arm.follow(seed, goal, turn, seed)
            at, axes, *_ = arm.pose(q)
            if np.linalg.norm(at - goal) > 1e-6 or np.linalg.norm(axes - turn) > 1e-6:
                raise ValueError("pose")
            if k < 120:
                q = q * np.clip(k / 60 - i, 0, 1)
            joints[sl] = q
            at, _, jac, bias = arm.pose(q)
            weight = np.array([0, 0, 0 if k < 120 else state[5 + i] * trial.MASS * 9.81])
            lever = np.array([-0.64, 0, center[2] - 0.15]) - at
            command = q + (bias + jac.T @ np.r_[weight, np.cross(lever, weight)]) / arm.gain
            margin = min(margin, *[min((x - arm.low).min(), (arm.high - x).min()) for x in (command, q)])
        gaps = nero_outfeed.clearance(model, joints, center, trial.HALF)
        if 0 < state[8] < 180:
            gaps["parcel"], gaps["finger"] = trial.rotated_gap(model, joints, center, -state[8])
        rows.append([*gaps.values(), margin, -max(abs(previous - joints))])
        previous = joints
    return np.min(rows, axis=0), np.argmin(rows, axis=0)


if __name__ == "__main__":
    audit()
    print(quintic(5), quintic(6), b9(70))
    print(static())
