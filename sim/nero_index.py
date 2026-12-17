"""Five physical short receivers on one limited external servo. No automatic route selection."""

import json
import sys
from pathlib import Path

import mujoco as m
import numpy as np

from sim import nero
from sim import nero_transfer as tr

LANES = tuple("ABCDQ")
PITCH = 0.60
RANGE = 1.22
DT = tr.DT
OUT = Path(__file__).resolve().parent / "out/nero_index/i01"
X = np.arange(48) * 0.025 + 0.1225
OFFSETS = (np.arange(5) - 2) * PITCH
DRIVE = "rack_drive"


def scene():
    """Only fixed t02 center support is replaced. The factory arm screen is unchanged."""
    blocks = []
    for name, y in zip(LANES, OFFSETS, strict=True):
        blocks.append(
            f'<geom name="receive_{name}" type="box" pos=".71 {y} -.02" size=".6 .27 .02" '
            'mass="12" friction="1 .005 .0001"/>'
        )
        blocks.append(
            f'<geom name="reflect_{name}" type="box" pos=".71 {y + 0.282} -.01" size=".6 .002 .03" mass=".5"/>'
        )
    rack = (
        """<body name="receiver_rack">
    <joint name="rack_y" type="slide" axis="0 1 0" range="-1.22 1.22" limited="true"/>
    <geom name="crossbeam" type="box" pos=".71 0 -.075" size=".60 1.50 .035" mass="37.5"/>
    """
        + "\n    ".join(blocks)
        + "\n  </body>"
    )
    xml = tr.scene("left")
    line = next(row for row in xml.splitlines() if 'name="receive_C"' in row)
    return xml.replace(line, rack)


def spec():
    assembly = nero.build(scene(), tr.MOUNTS)
    motor = assembly.add_actuator(
        name=DRIVE,
        trntype=m.mjtTrn.mjTRN_JOINT,
        target="rack_y",
        ctrllimited=True,
        ctrlrange=[-1.20, 1.20],
        forcelimited=True,
        forcerange=[-600, 600],
    )
    motor.set_to_position(kp=40000, kv=4000)
    for joint in ["rack_y", *(f"{s}_joint{i}" for s in nero.SIDES for i in range(1, 8))]:
        for kind, suffix in ((m.mjtSensor.mjSENS_JOINTPOS, "pos"), (m.mjtSensor.mjSENS_JOINTVEL, "vel")):
            assembly.add_sensor(name=f"{joint}_{suffix}", type=kind, objtype=m.mjtObj.mjOBJ_JOINT, objname=joint)
    return assembly


def validate(model):
    """Reject any transmission other than the one stock-external axis. Compare with a separate passive compilation."""
    ref = nero.build(scene(), tr.MOUNTS).compile()
    drive = model.actuator(DRIVE)
    joint = model.joint("rack_y")
    rack = model.body("receiver_rack")
    if (
        model.nu != 17
        or drive.id != 16
        or drive.trntype[0] != m.mjtTrn.mjTRN_JOINT
        or tuple(drive.trnid) != (joint.id, -1)
        or joint.bodyid[0] != rack.id
        or not drive.forcelimited[0]
        or not drive.ctrllimited[0]
        or not joint.limited[0]
        or model.neq != 2
        or model.njnt != 20
        or model.nsensordata != 30
    ):
        raise ValueError("unexpected transmission")
    for actual, want in (
        (joint.range, [-RANGE, RANGE]),
        (joint.axis, [0, 1, 0]),
        (drive.ctrlrange, [-1.2, 1.2]),
        (drive.forcerange, [-600, 600]),
        (drive.gear, [1, 0, 0, 0, 0, 0]),
        (drive.gainprm[:3], [40000, 0, 0]),
        (drive.biasprm[:3], [0, -40000, -4000]),
    ):
        np.testing.assert_array_equal(actual, want)
    for attr in dir(ref):
        if attr.startswith(("body_", "geom_", "jnt_", "dof_", "mesh_", "eq_", "exclude_", "actuator_")):
            a = getattr(ref, attr)
            if not isinstance(a, np.ndarray):
                continue
            b = getattr(model, attr)
            if attr.startswith("actuator_"):
                b = b[: len(a)]
            np.testing.assert_array_equal(a, b, err_msg=attr)
    for key in (
        "timestep",
        "integrator",
        "cone",
        "impratio",
        "solver",
        "iterations",
        "tolerance",
        "noslip_iterations",
        "gravity",
    ):
        np.testing.assert_array_equal(getattr(model.opt, key), getattr(ref.opt, key))
    ids = [joint.id, *(model.joint(f"{side}_joint{i}").id for side in nero.SIDES for i in range(1, 8))]
    np.testing.assert_array_equal(model.sensor_objid, np.repeat(ids, 2))
    np.testing.assert_array_equal(
        model.sensor_type, np.tile([m.mjtSensor.mjSENS_JOINTPOS, m.mjtSensor.mjSENS_JOINTVEL], 15)
    )
    for lane in LANES:
        if model.geom("receive_" + lane).bodyid[0] != rack.id:
            raise ValueError("wrong carrier")


def curtain(model, data, y):
    """Across each lane at z=8 mm. Return distances only, including a physical end reflector."""
    direction = np.array([0.0, 1.0, 0.0])
    return np.array(
        [
            [
                m.mj_ray(model, data, np.array([x, y + offset - 0.275, 0.008]), direction, None, True, -1, None)
                for x in X
            ]
            for offset in OFFSETS
        ]
    )


def observation(enc, ranges):
    if enc.shape != (30,) or ranges.shape != (5, 48) or not np.isfinite(enc).all() or not np.isfinite(ranges).all():
        raise ValueError("invalid readings")
    if np.any(ranges < 0) or np.any(ranges > 0.556) or abs(enc[0]) > RANGE:
        raise ValueError("lost reflector or encoder")
    parked = bool(max(abs(enc[2::2])) < 0.015 and max(abs(enc[3::2])) < 0.025)
    return parked, np.min(ranges, axis=1) < 0.554


def target(lane):
    if lane not in LANES:
        raise ValueError("unknown lane")
    return -OFFSETS[LANES.index(lane)]


def aligned(lane, enc):
    return bool(abs(enc[0] - target(lane)) <= 0.001 and abs(enc[1]) <= 0.002)


def inhibit(enc, ranges, busy, belts):
    """Interlock for requesting a new index. No label, expected route or simulated contact inputs."""
    try:
        parked, occupied = observation(enc, ranges)
    except ValueError:
        return "sensor"
    if not parked:
        return "arm"
    if occupied.any():
        return "occupied"
    if busy or np.any(belts) or abs(enc[1]) > 0.002:
        return "busy"
    return ""


def request(current, desired, enc, ranges, busy, belts):
    target(desired)
    refusal = inhibit(enc, ranges, busy, belts)
    return (current if refusal else desired), refusal


def permit(lane, enc, ranges, enabled, locked):
    parked, occupied = observation(enc, ranges)
    return bool(
        enabled and locked and aligned(lane, enc) and parked and occupied.sum() == 1 and occupied[LANES.index(lane)]
    )


def program(lane, enabled):
    """No runtime inputs. The controller may veto actions but cannot substitute another lane."""
    destination = target(lane)
    phases, plan = tr.plan("left", "t02")
    start = 3000
    command = plan["ctrl"].copy()
    command[:, 7] *= 0.92
    home = command[0]
    warm = np.tile(home, (start, 1))
    warm[:, 7] *= tr.smooth(np.minimum(1, np.arange(1, start + 1) / 500))
    drive = destination * tr.smooth(np.clip((np.arange(start + len(command)) + 1 - 500) / 2000, 0, 1))
    speeds = np.zeros((len(drive), 5))
    if enabled:
        speeds[start:, LANES.index(lane)] = plan["speed"]
    stages = {"check": [0, 500], "index": [500, 2500], "lock": [2500, start]}
    stages.update({k: [a + start, b + start] for k, (a, b) in phases.items()})
    return stages, np.column_stack((np.vstack((warm, command)), drive)), speeds


def controls(lane, enabled, k, enc, ranges, stable):
    """Interlock for the next tick, based on the previous tick's public sensors."""
    parked, occupied = observation(enc, ranges)
    ready = aligned(lane, enc)
    stable = stable + 1 if ready else 0
    if k <= 3000 and (not parked or occupied.any()):
        raise ValueError("unsafe sweep")
    if k == 500 and request("C", lane, enc, ranges, False, np.zeros(5))[1]:
        raise ValueError("start inhibited")
    if k >= 3000 and stable < 125:
        raise ValueError("not locked")
    if k >= 17050:
        return stable, permit(lane, enc, ranges, enabled, True)
    return stable, False


def run(lane, enabled):
    phases, commands, requested = program(lane, enabled)
    folder = OUT / (lane if enabled else lane + "_off")
    folder.mkdir(parents=True)
    model = spec().compile()
    validate(model)
    model.flg_surfacevel = 1
    receivers = np.array([model.geom("receive_" + s).id for s in LANES])
    data = m.MjData(model)
    tr.write(folder, "scene.xml", scene().encode())
    tr.save(folder, "model.npz", tr.nero_trial.compiled(model))
    count = len(commands)
    ids = [model.body(b).id for b in tr.BODIES]
    log = {
        key: np.empty((count, *getattr(data, key).shape))
        for key in ("qpos", "qvel", "qacc_warmstart", "actuator_force", "sensordata")
    }
    log.update(
        t=np.empty(count),
        xpos=np.empty((count, len(ids), 3)),
        xquat=np.empty((count, len(ids), 4)),
        niter=np.empty(count, int),
        warnings=np.empty((count, len(data.warning)), int),
        speed=np.zeros((count, 5)),
    )
    hits = []
    scans = []
    refusals = {}
    force = np.empty(6)
    stable = 0
    error = None
    applied = 0
    for k, command in enumerate(commands):
        allow = False
        if k:
            enc = data.sensordata.copy()
            if (k - 1) % 25 == 0:
                ranges = curtain(model, data, enc[0])
                scans.append(ranges)
            try:
                stable, allow = controls(lane, enabled, k, enc, ranges, stable)
            except ValueError as exc:
                error = [k, str(exc)]
                break
            if k in (phases["hold"][0] + 1, phases["convey"][0]):
                desired = LANES[LANES.index(lane) - 1]
                selected, refusal = request(lane, desired, enc, ranges, k < phases["convey"][0], log["speed"][k - 1])
                refusals[str(k)] = [desired, refusal, selected]
                if not refusal or selected != lane:
                    error = [k, "unexpected reindex permission"]
                    break
        speeds = requested[k] if allow else np.zeros(5)
        data.ctrl[:] = command
        model.geom_surfacevel[receivers, 0] = speeds
        log["speed"][k] = speeds
        log["t"][k] = data.time
        for key in ("qpos", "qvel", "qacc_warmstart"):
            log[key][k] = getattr(data, key)
        m.mj_step(model, data)
        for key in ("actuator_force", "sensordata"):
            log[key][k] = getattr(data, key)
        log["xpos"][k] = data.xpos[ids]
        log["xquat"][k] = data.xquat[ids]
        log["niter"][k] = data.solver_niter.max()
        log["warnings"][k] = data.warning.number
        for i, c in enumerate(data.contact):
            m.mj_contactForce(model, data, i, force)
            hits.append(
                np.concatenate(([k, c.dist, c.dim], c.geom, c.pos, c.frame, force, c.friction, c.solref, c.solimp))
            )
        applied = k + 1
    arrays = {key: value[:applied] for key, value in log.items()}
    arrays.update(
        ctrl=commands[:applied],
        requested=requested[:applied],
        ranges=np.array(scans),
        final_t=np.array(data.time),
        final_qpos=data.qpos,
        final_qvel=data.qvel,
        final_qacc_warmstart=data.qacc_warmstart,
    )
    contact = np.array(hits).reshape(-1, 35)
    del hits
    for key, value in zip(
        ("step", "dist", "dim", "geom", "pos", "frame", "force", "friction", "solref", "solimp"),
        np.split(contact, [1, 2, 3, 5, 8, 17, 23, 28, 30], axis=1),
        strict=True,
    ):
        if key in ("step", "geom", "dim"):
            value = value.astype(int)
        arrays["contact_" + key] = value.ravel() if value.shape[1] == 1 else value
    tr.save(folder, "trace.npz", arrays)
    sources = [Path(__file__), Path(tr.__file__), Path(nero.__file__), nero.ROOT / "nero.sha256"]
    report = dict(
        lane=lane,
        enabled=enabled,
        phases=phases,
        steps=applied,
        error=error,
        refusals=refusals,
        mounts=tr.MOUNTS,
        bodies=tr.BODIES,
        mujoco=m.__version__,
        receivers=receivers.tolist(),
        geoms=[model.geom(i).name or model.body(b).name for i, b in enumerate(model.geom_bodyid)],
        sha256={f.name: tr.digest(f) for f in [*sources, *folder.iterdir()]},
    )
    tr.write(folder, "report.json", (json.dumps(report, indent=1) + "\n").encode())
    print(folder.name, applied, error, refusals)


def measure(folder):
    r = json.loads((folder / "report.json").read_text())
    for key in ("scene.xml", "model.npz", "trace.npz"):
        if tr.digest(folder / key) != r["sha256"][key]:
            raise ValueError("changed evidence")
    with np.load(folder / "trace.npz", allow_pickle=False) as data:
        a = dict(data)
    n = r["steps"]
    enc = a["sensordata"]
    info = dict(
        error=r["error"],
        refusals=r["refusals"],
        rack_mm=1000 * enc[-1, 0],
        rack_peak_m_s=max(abs(enc[:, 1])),
        peak_N=max(abs(a["actuator_force"][:, -1])),
        warnings=a["warnings"][-1],
        iterations=int(max(a["niter"])),
    )
    if not r["error"]:
        span = {k: slice(*v) for k, v in r["phases"].items()}
        t = a["contact_step"]
        g = a["contact_geom"]
        names = np.array(r["geoms"])[g]
        mask = names == "feed_000"
        other = np.where(mask[:, 0], g[:, 1], g[:, 0])
        labels = np.array(r["geoms"])[other]
        world = np.einsum("nji,nj->ni", a["contact_frame"].reshape(-1, 3, 3), a["contact_force"][:, :3])
        z = world[:, 2] * np.where(mask[:, 1], 1, -1)
        support = np.array([np.bincount(t[other == i], weights=z[other == i], minlength=n) for i in r["receivers"]])
        hands = np.char.find(labels, "gripper_link") >= 0
        finger = np.bincount(t[hands], weights=a["contact_force"][hands, 0], minlength=n)
        good = (support > 0) & (finger == 0)
        start = span["convey"].start
        spin = tr.nero_trial.rotations(a["xquat"][:, 1])
        rel = np.einsum("nji,nj->ni", spin, a["xpos"][:, 0] - a["xpos"][:, 1])
        slides = {}
        for label, s in (("hold", span["hold"]), ("full", slice(span["raise"].start, span["lower"].stop))):
            slides[label] = 1000 * max(np.linalg.norm(rel[s] - rel[s.start], axis=1))
        fingers = a["qpos"][:, [15, 16, 24, 25]] * [1, -1, 1, -1]
        info.update(
            lock_mm=1000 * max(abs(enc[3000:, 0] - target(r["lane"]))),
            lock_mm_s=1000 * max(abs(enc[3000:, 1])),
            support_steps=(support > 0).sum(1),
            peak_support_N=support.max(1),
            settle=good[:, span["settle"]].sum(1),
            stop=good[:, span["stop"]].sum(1),
            belt_mm=a["speed"].sum(0) * DT * 1000,
            travel_mm=1000 * (a["final_qpos"][1] - a["qpos"][start, 1]),
            slip_mm=slides,
            grip_mm=1000 * fingers.max(0),
            minimum_mm=1000 * fingers.min(0),
            grip_peak_m_s=abs(a["qvel"][:, [14, 15, 23, 24]]).max(),
            unexpected=int((~mask.any(1) | ~(hands | np.isin(other, r["receivers"]) | (labels == "feed_belt"))).sum()),
            depth_mm=-1000 * a["contact_dist"].min(),
        )
    print(folder.name, json.dumps(info, default=lambda v: v.tolist()))


if __name__ == "__main__":
    if (
        len(sys.argv) != 4
        or sys.argv[1] not in ("run", "measure")
        or sys.argv[2] not in LANES
        or sys.argv[3] not in ("go", "off")
    ):
        raise SystemExit("run|measure A|B|C|D|Q go|off")
    lane = sys.argv[2]
    enabled = sys.argv[3] == "go"
    if sys.argv[1] == "run":
        run(lane, enabled)
    else:
        measure(OUT / (lane if enabled else lane + "_off"))
