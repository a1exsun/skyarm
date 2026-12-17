"""Preregistered NERO bench runs, see NERO.md. Commands are planned before the run and never read the plant.

Usage, from the project root: nice -n 19 sim/.venv/bin/python -IB sim/nero_trial.py [--measure] NAME
NAME is base, left, right, left_mu03 or left_parcel. --measure summarises a saved run without stepping.
"""

import hashlib
import json
import sys
from pathlib import Path

import mujoco as m
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from sim import nero  # noqa: E402

OUT = Path(__file__).resolve().parent / "out/nero"
LIMIT = 256 * 2**20
DT = 0.002
# One unbroken level belt 720 mm wide, at rest. The 700 mm reference only bounds where parcels may lie.
SCENE = """<mujoco model="nero_bench">
  <option timestep="0.002"/>
  <worldbody>
    <geom name="feed_belt" type="box" size="1 .36 .02" pos="0 0 -.02" friction="1 .005 .0001"/>
    <body name="feed_000" pos="0 0 .0302">
      <freejoint name="feed_000_free"/>
      <geom name="feed_000" type="box" size=".03 .03 .03" mass=".18" friction="1 .005 .0001"/>
    </body>
    <camera name="feed_top" pos="0 0 1.4" fovy="40"/>
  </worldbody>
</mujoco>
"""
# Equal priority takes the larger friction, so the bench piece meets stock fingers at 1.0 whatever it declares below 1.
# The second piece outranks them: its 0.3 and its default softness then apply to every contact it makes.
STOCK_MIX = 'mass=".18" friction="1 .005 .0001"'
SLICK = SCENE.replace(STOCK_MIX, 'mass=".18" friction=".3 .005 .0001" priority="1"')
# Contact values feed_cell.py declares for its parcels, made effective by priority.
PARCEL = SCENE.replace(STOCK_MIX, 'mass=".18" friction=".52 .003 .0001" solref=".004 1" priority="1"')
GRASP, HOVER, CARRY = 0.012, 0.11, 0.092  # fingertip heights over the belt at the nominal stop x = y = 0
OPEN, SHUT = 0.05, 0.0
HOME = "home"


def park(side):
    return (0.0, 0.15 if side == "left" else -0.15, 0.25)


def pick(side):
    """Name, seconds, then (fingertip goal, finger opening) for one arm. The other keeps the stock zero pose."""
    rows = [
        ("ready", 3, park(side), OPEN),
        ("hover", 2, (0, 0, HOVER), OPEN),
        ("reach", 1.5, (0, 0, GRASP), OPEN),
        ("close", 1.5, (0, 0, GRASP), SHUT),
        ("raise", 2, (0, 0, CARRY), SHUT),
        ("hold", 10, (0, 0, CARRY), SHUT),
        ("lower", 2, (0, 0, GRASP), SHUT),
        ("release", 1.5, (0, 0, GRASP), OPEN),
        ("retreat", 1.5, (0, 0, HOVER), OPEN),
        ("rest", 0.5, (0, 0, HOVER), OPEN),
    ]
    other = "right" if side == "left" else "left"
    return [(name, t, {side: (tip, grip), other: (HOME, SHUT)}) for name, t, tip, grip in rows]


def idle():
    """The arms park one after the other: their joint sweeps from the stock zero pose both cross the centre line."""

    def both(left, right):
        return {"left": (park("left"), left), "right": (park("right"), right)}

    return [
        ("zero", 2, {"left": (HOME, SHUT), "right": (HOME, SHUT)}),
        ("left_ready", 3, {"left": (park("left"), SHUT), "right": (HOME, SHUT)}),
        ("right_ready", 3, both(SHUT, SHUT)),
        ("hold", 3, both(SHUT, SHUT)),
        ("left_open", 1, both(OPEN, SHUT)),
        ("left_shut", 1, both(SHUT, SHUT)),
        ("right_open", 1, both(SHUT, OPEN)),
        ("right_shut", 1, both(SHUT, SHUT)),
        ("both_open", 1, both(OPEN, OPEN)),
        ("both_shut", 1, both(SHUT, SHUT)),
    ]


PLANS = {
    "base": idle(),
    "left": pick("left"),
    "right": pick("right"),
    "left_mu03": pick("left"),
    "left_parcel": pick("left"),
}
SCENES = {"left_mu03": SLICK, "left_parcel": PARCEL}


def targets(plan, every=1):
    """Yield {side: (joint angles, opening)} per control step. Each phase eases in over its first 80%.

    Moves between two world points are straight lines, moves from the stock zero pose are joint lines.
    """
    last = {s: (HOME, SHUT) for s in nero.SIDES}
    for _, seconds, goal in plan:
        steps = round(seconds / DT)
        for k in range(0, steps, every):
            u = min(1, (k + 1) / (steps * 0.8))
            u = u * u * (3 - 2 * u)
            pose = {}
            for s in nero.SIDES:
                (a, shut), (b, opening) = last[s], goal[s]
                if HOME in (a, b):
                    ends = [np.zeros(7) if p == HOME else nero.reach(s, p) for p in (a, b)]
                    q = ends[0] + (ends[1] - ends[0]) * u
                else:
                    q = nero.reach(s, np.array(a) + (np.array(b) - a) * u)
                pose[s] = q, shut + (opening - shut) * u
            yield pose
        last = goal


def compiled(model):
    """Physical fields, names and addresses of one compiled model, for comparison outside this project."""
    kinds = ("body_", "jnt_", "dof_", "actuator_", "eq_", "geom_", "exclude_")
    skip = ("rgba", "user", "plugin")
    out = {
        f: getattr(model, f)
        for f in dir(model)
        if f.startswith(kinds) and not f.endswith(skip) and isinstance(getattr(model, f), np.ndarray)
    }
    for kind, n in (("body", model.nbody), ("joint", model.njnt), ("actuator", model.nu), ("equality", model.neq)):
        out["name_" + kind] = np.array([getattr(model, kind)(i).name for i in range(n)])
    return out


def run(name):
    plan = PLANS[name]
    OUT.mkdir(parents=True, exist_ok=True)
    if sum(f.stat().st_size for f in OUT.rglob("*") if f.is_file()) > LIMIT - 40 * 2**20:
        raise SystemExit("less than 40 MiB left of the 256 MiB budget")
    folder = OUT / name
    folder.mkdir()  # never overwrite an earlier record
    scene = SCENES.get(name, SCENE)
    station = nero.Station(scene)
    model, data = station.model, station.data
    bodies = ["feed_000", *(f"{s}_{b}" for s in nero.SIDES for b in ("link7", "gripper_link1", "gripper_link2"))]
    ids = [model.body(b).id for b in bodies]
    log = {k: [] for k in ("t", "qpos", "qvel", "ctrl", "goal", "actuator_force", "xpos", "xquat", "niter", "belt")}
    hit = {k: [] for k in ("step", "geom", "dist", "pos", "frame", "force", "friction")}
    force = np.zeros(6)
    for step, pose in enumerate(targets(plan)):
        for side, (q, opening) in pose.items():
            station.command(side, q, opening)
        log["goal"].append(np.concatenate([np.append(*pose[s]) for s in nero.SIDES]))
        log["t"].append(data.time)
        log["belt"].append(model.geom_surfacevel[model.geom("feed_belt").id].copy())
        for key in ("qpos", "qvel", "ctrl"):
            log[key].append(getattr(data, key).copy())
        station.step()  # forces, poses and contacts below belong to the state saved above
        log["actuator_force"].append(data.actuator_force.copy())
        log["xpos"].append(data.xpos[ids])
        log["xquat"].append(data.xquat[ids])
        log["niter"].append(data.solver_niter.max())
        for i, c in enumerate(data.contact):
            m.mj_contactForce(model, data, i, force)
            for key, value in zip(hit, (step, c.geom, c.dist, c.pos, c.frame, force, c.friction), strict=True):
                hit[key].append(np.array(value))
    arrays = {k: np.array(v) for k, v in log.items()} | {"contact_" + k: np.array(v) for k, v in hit.items()}
    arrays |= {"final_qpos": data.qpos, "final_qvel": data.qvel, "final_t": np.array(data.time)}
    np.savez_compressed(folder / "trace.npz", **arrays)
    single = compiled(station.arm)
    np.savez_compressed(
        folder / "model.npz",
        **{"dual_" + k: v for k, v in compiled(model).items()},
        **{"stock_" + k: v for k, v in single.items()},
    )
    (folder / "scene.xml").write_text(scene)
    ends = np.cumsum([row[1] for row in plan]).tolist()
    report = {
        "run": name,
        "mujoco": m.__version__,
        "mounts": nero.MOUNTS,
        "bodies": bodies,
        "geoms": {str(i): model.body(model.geom_bodyid[i]).name for i in range(model.ngeom) if model.geom_contype[i]},
        "phases": [[row[0], end - row[1], end, row[2]] for row, end in zip(plan, ends, strict=True)],
        "warnings": {m.mjtWarning(i).name: int(w.number) for i, w in enumerate(data.warning) if w.number},
        "stock_manifest_sha256": nero.MANIFEST,
        "sha256": {
            f.name: hashlib.sha256(f.read_bytes()).hexdigest()
            for f in (
                folder / "scene.xml",
                folder / "trace.npz",
                folder / "model.npz",
                Path(__file__),
                Path(nero.__file__),
            )
        },
    }
    (folder / "report.json").write_text(json.dumps(report, indent=1) + "\n")
    print(name, "saved", sum(f.stat().st_size for f in folder.iterdir()), "bytes", report["warnings"])


def rotations(quat):
    out = np.zeros((len(quat), 9))
    for row, q in zip(out, quat, strict=True):
        m.mju_quat2Mat(row, q)
    return out.reshape(-1, 3, 3)


def measure(name):
    """Print the figures quoted in NERO.md. Independent grading belongs to validation/nero.py."""
    folder = OUT / name
    report = json.loads((folder / "report.json").read_text())
    with np.load(folder / "trace.npz", allow_pickle=False) as f:
        a = {k: f[k] for k in f.files}
    with np.load(folder / "model.npz", allow_pickle=False) as f:
        joints, start = f["dual_name_joint"].tolist(), f["dual_jnt_qposadr"]
    owner = {int(k): v for k, v in report["geoms"].items()}
    touching = [{owner[int(i)] for i in pair} for pair in a["contact_geom"]]
    cols = {s: [start[joints.index(f"{s}_joint{i}")] for i in range(1, 8)] for s in nero.SIDES}
    grip = {s: [start[joints.index(f"{s}_gripper_joint{i}")] for i in (1, 2)] for s in nero.SIDES}
    out = {"run": name, "warnings": report["warnings"], "iterations": int(a["niter"].max())}
    if name == "base":
        out["pairs"] = sorted({tuple(sorted(t)) for t in touching})
        for phase, begin, end, _ in report["phases"]:
            w = slice(round(begin / DT), round(end / DT))
            for s, k in (("left", 0), ("right", 8)):
                arm = a["qpos"][w][:, cols[s]]
                out[f"{phase}_{s}"] = {
                    "error_mrad": 1e3 * float(abs(arm[-1] - a["goal"][w][-1, k : k + 7]).max()),
                    "moved_mrad": 1e3 * float(np.ptp(arm, axis=0).max()),
                    "finger_moved_um": 1e6 * float(np.ptp(a["qpos"][w][:, grip[s]], axis=0).max()),
                }
        return out
    side = name.split("_")[0]
    span = {p[0]: slice(round(p[1] / DT), round(p[2] / DT)) for p in report["phases"]}
    hold = span["hold"]
    turn = rotations(a["xquat"][:, 0])
    piece = a["xpos"][:, 0]
    k = report["bodies"].index(side + "_link7")
    offset = np.einsum("nji,nj->ni", rotations(a["xquat"][:, k]), piece - a["xpos"][:, k])
    slip = np.linalg.norm(offset[hold] - offset[hold.start], axis=1)
    bottom = piece[:, 2] - 0.03 * abs(turn[:, 2]).sum(axis=1)
    steps = a["contact_step"]
    inside = (steps >= hold.start) & (steps < hold.stop)
    out["bottom_mm"] = (1e3 * bottom[hold].min(), 1e3 * bottom[hold].max())
    out["slip_mm"], out["slip_mm_s"] = 1e3 * slip.max(), 1e3 * (slip[-1] - slip[len(slip) // 2]) / 5
    out["tilt_deg"] = float(np.degrees(np.arccos(turn[hold][:, 2, 2].min())))
    out["coupling_mm"] = 1e3 * float(abs(a["qpos"][hold][:, grip[side]].sum(axis=1)).max())
    out["joint_torque_Nm"] = float(abs(a["actuator_force"]).reshape(-1, 2, 8)[:, :, :7].max())
    out["grip_N"] = float(abs(a["actuator_force"]).reshape(-1, 2, 8)[:, :, 7].max())
    for label in sorted({next(iter(t - {"feed_000"})) for t in touching}):
        mine = np.array([label in t for t in touching])
        normal = np.zeros(len(piece))
        np.add.at(normal, steps[mine], a["contact_force"][mine, 0])
        out[label] = {
            "penetration_mm": -1e3 * a["contact_dist"][mine].min(),
            "hold_steps": len(np.unique(steps[mine & inside])),
            "hold_normal_N": normal[hold].mean(),
            "friction": np.unique(a["contact_friction"][mine, 0]).tolist(),
            "last_half_second_steps": len(np.unique(steps[mine & (steps >= len(piece) - 250)])),
        }
    out["return_mm"] = 1e3 * float(np.linalg.norm(piece[-250:, :2] - piece[0, :2], axis=1).max())
    return out


if __name__ == "__main__":
    if sys.argv[1:2] == ["--measure"] and sys.argv[2:] in ([n] for n in PLANS):
        sys.exit(print(json.dumps(measure(sys.argv[2]), indent=1, default=float)))
    if sys.argv[1:] not in ([n] for n in PLANS):
        sys.exit(__doc__)
    run(sys.argv[1])
