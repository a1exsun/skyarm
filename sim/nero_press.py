"""Preregistered two-arm box lifts between open stock fingertips, see NERO_PRESS.md. SI units.

Every command of a run is computed from the stock arm model and nominal fixture values before the plant exists.

Usage, from the project root: nice -n 19 sim/.venv/bin/python -IB sim/nero_press.py [--measure] NAME
"""

import hashlib
import json
import math
import sys
from pathlib import Path

import mujoco as m
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from sim import nero, nero_trial  # noqa: E402

OUT = Path(__file__).resolve().parent / "out/nero_press"
LIMIT = 500 * 2**20
DT = 0.002
STOP = 0.30  # box centre along the belt
GAP, RISE = 0.06, 0.13  # sideways standoff and commanded lift
OPEN = 0.05
PRESS = 60.0  # inward newtons per arm
G = 9.81
# Midpoint of the two open fingertips in link7, whose x axis runs along the tool and z along the finger slide.
TIP = np.array([nero.TOOL, 0.0, -0.0235])
# End face frozen in validation/nero/PRESS.md, in the finger body: y = 0 facing +y, x within 10 mm, z from 0 to 7 mm.
FACE = np.array([[-0.01, 0.01], [0, 0], [0, 0.007]])
FACE_SLACK, FACE_TILT = 0.001, 5.0  # metres to the nearest point of that face, degrees from +y
# Joint angles that mirror an arm across its own x-z plane.
MIRROR = np.array([-1, 1, -1, 1, -1, -1, 1.0])
# Joints that bend the arm, as opposed to turning it about its own length.
FOLD = np.array([0, 1, 0, 1, 0, 1, 1], bool)
# Box length, width, height, mass, fingertip height over the belt, arm branch for the left side.
BOXES = {
    "b7": (0.35, 0.25, 0.20, 2.5, 0.120, (1.48, 1.34, -0.49, 1.74, -1.76, 0.0, 1.09)),
    "large": (0.40, 0.29, 0.14, 1.1, 0.084, (1.62, 1.50, -0.58, 1.69, -1.57, 0.03, 0.99)),
}
# Box, effective friction, press force, whether the left arm withdraws during the hold.
RUNS = {
    "b7_mu052": ("b7", 0.52, PRESS, False),
    "b7_mu03": ("b7", 0.30, PRESS, False),
    "b7_mu06": ("b7", 0.60, PRESS, False),
    "b7_withdraw": ("b7", 0.52, PRESS, True),
    "b7_nopress": ("b7", 0.52, 0.0, False),
    "large_mu052": ("large", 0.52, PRESS, False),
}
# Name, seconds, then standoff, rise, press share and carried weight share at the end of the phase.
CYCLE = [
    ("turn", 2, 1, 0, 0, 0),
    ("ready", 3, 1, 0, 0, 0),
    ("near", 2, 0, 0, 0, 0),
    ("press", 1.5, 0, 0, 1, 0),
    ("load", 1, 0, 0, 1, 1),
    ("raise", 3, 0, 1, 1, 1),
    ("hold", 10, 0, 1, 1, 1),
    ("lower", 3, 0, 0, 1, 1),
    ("unload", 1, 0, 0, 1, 0),
    ("release", 1.5, 0, 0, 0, 0),
    ("leave", 1.5, 1, 0, 0, 0),
    ("rest", 1, 1, 0, 0, 0),
]


def phases(name):
    if not RUNS[name][3]:
        return CYCLE
    return [*CYCLE[:6], ("steady", 3, 0, 1, 1, 1), ("withdraw", 0.5, 1, 1, 0, 0), ("after", 2, 1, 1, 0, 0)]


def scene(name):
    """One unbroken resting belt and one free box. Priority makes the declared friction the effective one."""
    kind, friction, _, _ = RUNS[name]
    length, width, height, mass, _, _ = BOXES[kind]
    half = f"{length / 2:.12g} {width / 2:.12g} {height / 2:.12g}"
    return f"""<mujoco model="nero_press">
  <option timestep="{DT}"/>
  <worldbody>
    <geom name="feed_belt" type="box" size="1 .36 .02" pos="0 0 -.02" friction="1 .005 .0001"/>
    <body name="feed_000" pos="{STOP} 0 {height / 2 + 0.0002:.12g}">
      <freejoint name="feed_000_free"/>
      <geom name="feed_000" type="box" size="{half}" mass="{mass}" friction="{friction} .003 .0001"
        solref=".004 1" priority="1"/>
    </body>
  </worldbody>
</mujoco>
"""


class Arm:
    """Kinematics and static torques of one stock arm in its own base frame, on private data."""

    def __init__(self):
        self.model = m.MjModel.from_xml_path(str(nero.stock()))
        self.data = m.MjData(self.model)
        self.palm = self.model.body("link7").id
        self.gain = self.model.actuator_gainprm[:7, 0]
        self.low, self.high = self.model.jnt_range[:7].T

    def pose(self, q):
        """Fingertip midpoint, tool axes, its 6 x 7 Jacobian and the torques that hold the empty arm."""
        self.data.qpos[:] = [*q, OPEN, -OPEN]  # policy: allow B2 private -- planning copy of one stock arm
        m.mj_kinematics(self.model, self.data)
        m.mj_comPos(self.model, self.data)
        turn = self.data.xmat[self.palm].reshape(3, 3).copy()
        tip = self.data.xpos[self.palm] + turn @ TIP
        jac, load = np.zeros((6, self.model.nv)), np.zeros(self.model.nv)
        m.mj_jac(self.model, self.data, jac[:3], jac[3:], tip, self.palm)
        m.mj_rne(self.model, self.data, 0, load)
        return tip, turn, jac[:, :7], load[:7]

    def follow(self, q, tip, turn, branch):
        """Joint angles for a tool pose, continued from q. The spare joint drifts towards the branch posture."""
        for _ in range(60):
            at, now, jac, _ = self.pose(q)
            error = np.append(tip - at, 0.5 * np.cross(now.T, turn.T).sum(axis=0))
            if np.abs(error).max() < 1e-8:
                return q
            inverse = np.linalg.pinv(jac, rcond=1e-4)
            step = inverse @ error + 0.02 * (np.eye(7) - inverse @ jac) @ (branch - q)
            q = np.clip(q + np.clip(step, -0.2, 0.2), self.low, self.high)
        raise ValueError(f"no joint solution near {q} for {tip}")


def local(side, vector):
    """World direction in the base frame of one arm."""
    yaw = nero.MOUNTS[side][1]
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([c * vector[0] + s * vector[1], c * vector[1] - s * vector[0], vector[2]])


def plan(name):
    """Commands, joint goals and planned loads for a whole run, from nominal values only."""
    kind, _, press, withdraw = RUNS[name]
    _, width, _, mass, height, branch = BOXES[kind]
    arm, branch = Arm(), np.array(branch)
    base = np.array(nero.MOUNTS["left"][0])
    turn = np.array([[-1.0, 0, 0], [0, 0, 1], [0, 1, 0]])  # tool level across the belt, finger slide along it
    rows = {k: [] for k in ("ctrl", "goal", "press", "carry", "tip")}

    def solve(q, gap, rise):
        return arm.follow(
            q, local("left", np.array([STOP, width / 2 + gap * GAP, height + rise * RISE]) - base), turn, branch
        )

    stand = solve(branch, 1, 0)
    left = right = np.zeros(7)
    last = (1, 0, 0, 0)
    for phase, seconds, *goal in phases(name):
        steps = round(seconds / DT)
        for k in range(steps):
            u = min(1, (k + 1) / (steps * 0.8))
            u = u * u * (3 - 2 * u)
            gap, rise, push, share = (a + (b - a) * u for a, b in zip(last, goal, strict=True))
            if phase in ("turn", "ready"):
                # Turn the upright arms along the belt first, then fold them. Folding first crosses the centre line.
                left = stand * np.where(FOLD, u * (phase == "ready"), u if phase == "turn" else 1)
                right = MIRROR * left
            elif withdraw and phase in ("withdraw", "after"):
                left = solve(left, gap, rise)  # only the left arm backs off, the right arm keeps its last command
            else:
                left = solve(left, gap, rise)
                right = MIRROR * left
            row, aim = [], []
            for side, q, inward in (("left", left, -1), ("right", right, 1)):
                if side == "right" and phase in ("withdraw", "after"):
                    push, share = 1, 1
                force = local(side, np.array([0, inward * press * push, mass * G / 2 * share]))
                _, _, jac, load = arm.pose(q)
                row += [*(q + (load + jac[:3].T @ force) / arm.gain), OPEN]
                aim += [*q, OPEN]
                rows["press"].append(press * push)
                rows["carry"].append(mass * G / 2 * share)
            rows["ctrl"].append(row)
            rows["goal"].append(aim)
            rows["tip"].append([width / 2 + gap * GAP, height + rise * RISE])
        last = goal
    out = {k: np.array(v) for k, v in rows.items()}
    out["press"], out["carry"] = out["press"].reshape(-1, 2), out["carry"].reshape(-1, 2)
    limits = np.tile(np.vstack([np.column_stack([arm.low, arm.high]), [0, OPEN]]), (2, 1))
    if (out["ctrl"] < limits[:, 0]).any() or (out["ctrl"] > limits[:, 1]).any():
        raise ValueError("a command leaves the stock control range")
    return out


def run(name):
    planned = plan(name)
    OUT.mkdir(parents=True, exist_ok=True)
    if sum(f.stat().st_size for f in OUT.rglob("*") if f.is_file()) > LIMIT - 50 * 2**20:
        raise SystemExit("less than 50 MiB left of the 500 MiB budget")
    folder = OUT / name
    folder.mkdir()  # never overwrite an earlier record
    xml = scene(name)
    station = nero.Station(xml)
    model, data = station.model, station.data
    bodies = ["feed_000", *(f"{s}_{b}" for s in nero.SIDES for b in ("link7", "gripper_link1", "gripper_link2"))]
    ids = [model.body(b).id for b in bodies]
    log = {k: [] for k in ("t", "qpos", "qvel", "actuator_force", "qfrc_constraint", "xpos", "xquat", "niter")}
    hit = {k: [] for k in ("step", "geom", "dist", "pos", "frame", "force", "friction")}
    force = np.zeros(6)
    for step, command in enumerate(planned["ctrl"]):
        data.ctrl[:] = command
        log["t"].append(data.time)
        log["qpos"].append(data.qpos.copy())
        log["qvel"].append(data.qvel.copy())
        station.step()  # forces, poses and contacts below belong to the state saved above
        log["actuator_force"].append(data.actuator_force.copy())
        log["qfrc_constraint"].append(data.qfrc_constraint.copy())
        log["xpos"].append(data.xpos[ids])
        log["xquat"].append(data.xquat[ids])
        log["niter"].append(data.solver_niter.max())
        for i, c in enumerate(data.contact):
            m.mj_contactForce(model, data, i, force)
            for key, value in zip(hit, (step, c.geom, c.dist, c.pos, c.frame, force, c.friction), strict=True):
                hit[key].append(np.array(value))
    arrays = {k: np.array(v) for k, v in log.items()} | {"contact_" + k: np.array(v) for k, v in hit.items()}
    arrays |= planned | {"belt": np.zeros((len(log["t"]), 6))}
    arrays |= {"final_qpos": data.qpos, "final_qvel": data.qvel, "final_t": np.array(data.time)}
    np.savez_compressed(folder / "trace.npz", **arrays)
    np.savez_compressed(
        folder / "model.npz",
        **{"dual_" + k: v for k, v in nero_trial.compiled(model).items()},
        **{"stock_" + k: v for k, v in nero_trial.compiled(station.arm).items()},
    )
    (folder / "scene.xml").write_text(xml)
    rows = phases(name)
    ends = np.cumsum([row[1] for row in rows]).tolist()
    sources = (Path(__file__), Path(nero.__file__), Path(nero_trial.__file__))
    report = {
        "run": name,
        "mujoco": m.__version__,
        "mounts": nero.MOUNTS,
        "box": dict(
            zip(("length", "width", "height", "mass", "contact_height", "branch"), BOXES[RUNS[name][0]], strict=True)
        ),
        "friction": RUNS[name][1],
        "press_N": RUNS[name][2],
        "fingertip_face_m": FACE.tolist(),
        "fingertip_tilt_deg": FACE_TILT,
        "bodies": bodies,
        "geoms": {str(i): model.body(model.geom_bodyid[i]).name for i in range(model.ngeom) if model.geom_contype[i]},
        "phases": [[row[0], end - row[1], end, row[2:]] for row, end in zip(rows, ends, strict=True)],
        "warnings": {m.mjtWarning(i).name: int(w.number) for i, w in enumerate(data.warning) if w.number},
        "stock_manifest_sha256": nero.MANIFEST,
        "sha256": {
            f.name: hashlib.sha256(f.read_bytes()).hexdigest()
            for f in (*(folder / n for n in ("scene.xml", "trace.npz", "model.npz")), *sources)
        },
    }
    (folder / "report.json").write_text(json.dumps(report, indent=1) + "\n")
    print(name, "saved", sum(f.stat().st_size for f in folder.iterdir()), "bytes", report["warnings"])


def on_face(point, outward, finger, turn):
    """Whether a point on the finger surface lies on its end face and pushes the box along the finger's +y."""
    at = turn.T @ (point - finger)
    near = np.linalg.norm(at - np.clip(at, FACE[:, 0], FACE[:, 1])) <= FACE_SLACK
    return bool(near and outward @ turn[:, 1] >= math.cos(math.radians(FACE_TILT)))


def measure(name):
    """Figures quoted in NERO_PRESS.md. Independent grading belongs to validation/."""
    folder = OUT / name
    report = json.loads((folder / "report.json").read_text())
    with np.load(folder / "trace.npz", allow_pickle=False) as f:
        a = {k: f[k] for k in f.files}
    owner = {int(k): v for k, v in report["geoms"].items()}
    span = {p[0]: slice(round(p[1] / DT), round(p[2] / DT)) for p in report["phases"]}
    held = span.get("hold") or span["steady"]
    box, mass = report["box"], report["box"]["mass"]
    half = np.array([box["length"], box["width"], box["height"]]) / 2
    spin = [nero_trial.rotations(a["xquat"][:, i]) for i in range(len(report["bodies"]))]
    piece, total = a["xpos"][:, 0], len(a["t"])
    bottom = piece[:, 2] - (abs(spin[0][:, 2]) * half).sum(axis=1)
    out = {"run": name, "warnings": report["warnings"], "iterations": int(a["niter"].max())}
    out["bottom_mm"] = 1e3 * bottom[held].min(), 1e3 * bottom[held].max()
    out["tilt_deg"] = float(np.degrees(np.arccos(np.clip(spin[0][held][:, 2, 2], -1, 1))).max())
    palms = {s: report["bodies"].index(s + "_link7") for s in nero.SIDES}
    step, frame = a["contact_step"], a["contact_frame"].reshape(-1, 3, 3)
    names = [(owner[int(g)], owner[int(h)]) for g, h in a["contact_geom"]]
    push = {}
    lift = np.zeros((total, 3))
    for s, k in palms.items():
        offset = np.einsum("nji,nj->ni", spin[k], piece - a["xpos"][:, k])
        slip = np.linalg.norm(offset[held] - offset[held.start], axis=1)
        out[s + "_slip_mm"], out[s + "_slip_mm_s"] = (
            1e3 * slip.max(),
            1e3 * (slip[-1] - slip[len(slip) // 2]) / (len(slip) * DT / 2),
        )
        push[s] = np.zeros(total)
    # Split the fall of the box into sinking of the hands and sliding along them, over the last half of the hold.
    late = slice((held.start + held.stop) // 2, held.stop)
    clock = a["t"][late] - a["t"][late].mean()

    def speed(z):
        return 1e3 * float(clock @ (z[late] - z[late].mean()) / (clock @ clock))

    out["box_down_mm_s"] = -speed(piece[:, 2])
    fingers = {b: i for i, b in enumerate(report["bodies"]) if "gripper_link" in b}
    out["fingers"] = {}
    count = {b: np.zeros(total, int) for b in fingers}
    for b, i in fingers.items():
        centre = a["xpos"][:, i] + spin[i] @ FACE.mean(axis=1)
        offset = np.einsum("nji,nj->ni", spin[0], centre - piece)
        slip = np.linalg.norm(offset[held] - offset[held.start], axis=1)
        out["fingers"][b] = {
            "slip_mm": 1e3 * slip.max(),
            "hand_down_mm_s": -speed(centre[:, 2]),
            "slide_down_mm_s": speed(centre[:, 2] - piece[:, 2]),
        }
    kinds, depth, touch, rates = {}, {}, {}, set()
    for i, pair in enumerate(names):
        if "feed_000" not in pair:
            kinds["robot:" + "/".join(sorted(pair))] = kinds.get("robot:" + "/".join(sorted(pair)), 0) + 1
            continue
        other = pair[0] if pair[1] == "feed_000" else pair[1]
        sign = 1 if pair[1] == "feed_000" else -1
        n = int(step[i])
        if other != "world":
            s = other.split("_")[0]
            world = sign * (frame[i].T @ a["contact_force"][i, :3])
            lift[n] += world
            f = report["bodies"].index(other) if "gripper_link" in other else None
            outward = sign * frame[i, 0]  # from the robot into the box
            surface = a["contact_pos"][i] - outward * a["contact_dist"][i] / 2
            tip = f and on_face(surface, outward, a["xpos"][n, f], spin[f][n])
            if f:
                count[other][n] += bool(tip)
            push[s][n] += a["contact_force"][i, 0] if tip else 0
            rates.add(float(a["contact_friction"][i, 0]))
            other += (":tip" if tip else ":side") if f else ""
        touch.setdefault(other, set()).add(n)
        depth[other] = max(depth.get(other, 0), -1e3 * float(a["contact_dist"][i]))
    window = set(range(held.start, held.stop))
    out["hold_contact_steps"] = {k: len(v & window) for k, v in sorted(touch.items())}
    out["contact_steps"] = {k: len(v) for k, v in sorted(touch.items())}
    out["penetration_mm"], out["robot_contacts"], out["finger_friction"] = depth, kinds, sorted(rates)
    out["press_N"] = {s: (p[held].min(), p[held].mean(), p[held].max()) for s, p in push.items()}
    tail = slice(held.stop - 250, held.stop)
    out["weight_error"] = float(abs(lift[tail, 2] / (mass * G) - 1).max())
    for b, n in count.items():
        out["fingers"][b]["hold_tip_contacts"] = int(n[held].min()), int(n[held].max())
    load = abs(a["actuator_force"]).reshape(-1, 2, 8)
    out["steps_at_force_limit"] = {
        "hold": {
            "joints": int((load[held][:, :, :7] >= 99.99).sum()),
            "grips": int((load[held][:, :, 7] >= 9.999).sum()),
        },
        "run": {"joints": int((load[:, :, :7] >= 99.99).sum()), "grips": int((load[:, :, 7] >= 9.999).sum())},
    }
    with np.load(folder / "model.npz", allow_pickle=False) as f:
        joints, start = f["dual_name_joint"].tolist(), f["dual_jnt_qposadr"]
    slides = [start[joints.index(f"{s}_gripper_joint{i}")] for s in nero.SIDES for i in (1, 2)]
    out["slide_overrun_mm"] = 1e3 * float(abs(a["qpos"][held][:, slides]).max() - OPEN)
    out["hold_grip_N"] = float(load[held][:, :, 7].max())
    out["joint_torque_Nm"], out["grip_N"] = load[:, :, :7].max(axis=(0, 1)), float(load[:, :, 7].max())
    robot = [n for k, v in touch.items() if k != "world" for n in v]
    out["last_robot_contact_s"] = max(robot) * DT if robot else None
    out["release_drop_mm"] = 1e3 * float(bottom[max(robot)]) if robot else None
    out["end_bottom_mm"] = 1e3 * float(bottom[-1])
    out["return_mm"] = 1e3 * float(np.linalg.norm(piece[-250:, :2] - piece[0, :2], axis=1).max())
    out["end_belt_steps"] = len(touch.get("world", set()) & set(range(total - 250, total)))
    return out


if __name__ == "__main__":
    if sys.argv[1:2] == ["--measure"] and sys.argv[2:] in ([n] for n in RUNS):
        print(json.dumps(measure(sys.argv[2]), indent=1, default=lambda x: np.asarray(x).tolist()))
    elif sys.argv[1:] in ([n] for n in RUNS):
        run(sys.argv[1])
    else:
        sys.exit(__doc__ + "NAME is one of " + ", ".join(RUNS))
