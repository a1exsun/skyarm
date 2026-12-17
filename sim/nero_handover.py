"""Static inner-face handovers on private models. SI units. Run as python -m sim.nero_handover."""

import math

import mujoco as m
import numpy as np

from sim import nero
from sim.nero_press import Arm, local

SMALL = (0.100, 0.080, 0.060, 0.180)
B9 = (0.220, 0.160, 0.080, 1.0)
TOL = 1e-5


def vertices(model, name):
    """Stock collision vertices in the owning body's coordinates."""
    (geom,) = (
        model.geom(i)
        for i in range(model.ngeom)
        if model.geom_bodyid[i] == model.body(name).id
        and model.geom_contype[i]
        and model.mesh(model.geom_dataid[i]).name.endswith(name.replace("link7", "gripper_base"))
    )
    mesh = model.mesh(geom.dataid[0])
    start = mesh.vertadr[0]
    rot = np.empty(9)
    m.mju_quat2Mat(rot, geom.quat)
    return model.mesh_vert[start : start + mesh.vertnum[0]] @ rot.reshape(3, 3).T + geom.pos


def bounds(model):
    faces = []
    for i in (1, 2):
        v = vertices(model, f"gripper_link{i}")
        faces.append(v[v[:, 2] <= v[:, 2].min() + 1e-6])
    face = np.vstack(faces)
    reach = nero.TOOL - vertices(model, "link7")[:, 0].max()
    return abs(face[:, 0]).max(), -face[:, 1].min(), reach


def loads(angle, mu, mass=1.0, squeeze=10.0):
    """Lower and upper normal force and remaining tangential capacity, ignoring moments."""
    theta = math.radians(angle)
    normal = mass * 9.81 * math.sin(theta)
    return (squeeze + normal) / 2, (squeeze - normal) / 2, mu * squeeze - mass * 9.81 * math.cos(theta)


def balance(box, angle, radius, mu):
    """Equal contact radii on the receiving side. Solve force and pitch equilibrium about the centre."""
    lower, upper, margin = loads(angle, mu, box[3])
    total = 10 * mu - margin
    difference = 2 * radius * (lower - upper) / box[2]
    tangents = np.array([total + difference, total - difference]) / 2
    return tangents, mu * np.array([lower, upper]) - abs(tangents)


def offset_deficit(model, angle, mu):
    """Necessary moment about the closing axis minus a generous friction moment bound, in Nm."""
    width, depth, _ = bounds(model)
    tangent = 9.81 * math.cos(math.radians(angle))
    return 0.025 * tangent - math.hypot(width, depth / 2) * 10 * mu


def vertical_deficit(model, mu):
    """Best-case residual overturning moment for vertical B9, even with independent pressure centres."""
    _, depth, reach = bounds(model)
    _, upper, _ = loads(90, mu)
    return (B9[1] / 2 - reach) * 9.81 - upper * (depth + B9[2] * mu)


def check_hold(model, data, side, height, mass):
    """Test static gravity compensation for a balanced small box wrench at the tool, or an empty arm."""
    load = np.zeros(model.nv)
    m.mj_rne(model, data, 0, load)
    jac = np.zeros((3, model.nv))
    m.mj_jac(model, data, jac, None, np.array([0.0, 0.0, height]), model.body(side + "_link7").id)
    load += mass * 9.81 * jac[2]
    for i in range(1, 8):
        name = f"{side}_joint{i}"
        joint = model.joint(name)
        actuator = model.actuator(name)
        torque = load[joint.dofadr[0]]
        command = data.joint(name).qpos[0] + torque / actuator.gainprm[0]
        if not (
            model.jnt_actfrcrange[joint.id, 0] < torque < model.jnt_actfrcrange[joint.id, 1]
            and actuator.ctrlrange[0] < command < actuator.ctrlrange[1]
        ):
            raise ValueError(f"static hold outside range: {name} {torque} {command}")


def pose(model, joints):
    data = m.MjData(model)
    slots = [
        model.joint(s + "_" + name).qposadr[0]
        for s in nero.SIDES
        for name in [*(f"joint{i}" for i in range(1, 8)), "gripper_joint1", "gripper_joint2"]
    ]
    data.qpos[slots] = joints  # policy: allow B2 private -- arm joints only on a fresh static fixture
    m.mj_fwdPosition(model, data)
    return data


def fixture(span, height, box, roll):
    length, width, thick, mass = box
    half = math.radians(roll) / 2
    scene = f"""<mujoco><worldbody>
    <geom name="belt" type="box" size="1 .36 .02" pos="0 0 -.02"/>
    <body name="parcel" pos="0 0 {height}" quat="{math.cos(half)} {math.sin(half)} 0 0">
    <freejoint/><geom name="box" type="box" size="{length / 2} {width / 2} {thick / 2}" mass="{mass}"/>
    </body></worldbody></mujoco>"""
    mounts = {s: ((0, sign * span, 0.15), nero.MOUNTS[s][1]) for s, sign in zip(nero.SIDES, (1, -1), strict=True)}
    return nero.build(scene, mounts).compile(), mounts


def clearance(model, data, opened):
    """Measure all cross-arm distances and all box gaps, including separated pairs."""
    box = model.geom("box").id
    arms = [
        [
            i
            for i in range(model.ngeom)
            if model.geom_contype[i] and model.body(model.geom_bodyid[i]).name.startswith(side + "_")
        ]
        for side in nero.SIDES
    ]

    def distance(i, j):
        return m.mj_geomDistance(model, data, i, j, 0.5, None)

    gap = min(distance(i, j) for i in arms[0] for j in arms[1])
    expected = set()
    pads = []
    other = []
    for k, arm in enumerate(arms):
        for i in arm:
            name = model.body(model.geom_bodyid[i]).name
            if "gripper_link" in name and (k or not opened):
                pads.append(distance(i, box))
                expected.add(tuple(sorted((i, box))))
            else:
                other.append(distance(i, box))
    unexpected = [tuple(c.geom) for c in data.contact if tuple(sorted(c.geom)) not in expected]
    for contact in data.contact:
        if tuple(sorted(contact.geom)) not in expected:
            continue
        first, second = contact.geom
        body = model.geom_bodyid[second if first == box else first]
        rot = data.xmat[body].reshape(3, 3)
        x, y, z = rot.T @ (contact.pos - data.xpos[body])
        normal = rot.T @ contact.frame[:3] * (1 if first == box else -1)
        if abs(x) > 0.01272 + TOL or not -0.01003 - TOL <= y <= TOL or abs(z) > TOL or normal[2] < 0.99999:
            raise ValueError("contact outside the inner face")
    if gap < 0.010 or max(map(abs, pads)) > TOL or min(other) <= 0 or unexpected:
        raise ValueError(f"gap {gap}, pads {pads}, other {min(other)}, unexpected {unexpected}")
    return gap, min(other), max(map(abs, pads))


def probe(arm, span, height, box, angle):
    roll = 90 - angle
    model, mounts = fixture(span, height, box, roll)
    c, s = math.cos(math.radians(roll)), math.sin(math.radians(roll))
    across = np.array([0, c, s])
    slide = np.array([0, s, -c])
    depth = 0.030 if box == SMALL else 0.060
    branch = np.array([0, 0.55, 0, 1.7, -1.57, 0.67, 0])
    q = [branch, branch]
    rows = []
    for step in range(-1, round(depth * 100) + 2):
        joints = []
        for k, side in enumerate(nero.SIDES):
            sign = 1 - 2 * k
            x = 0.025 if not k and box == B9 else 0.0
            offset = box[1] / 2 - depth + (max(0, step) * 0.01 if not k else 0.0)
            tip = np.array([x, 0, height]) + sign * offset * across
            target = local(side, tip - mounts[side][0])
            axis = local(side, -sign * across)
            z = local(side, slide)
            turn = np.column_stack((axis, np.cross(z, axis), z))
            q[k] = arm.follow(q[k], target, turn, branch)
            at, rot, *_ = arm.pose(q[k])
            if (
                np.linalg.norm(at - target) > 1e-6
                or np.linalg.norm(rot - turn) > 1e-6
                or np.any(q[k] <= arm.low)
                or np.any(q[k] >= arm.high)
            ):
                raise ValueError(f"pose {side} {step}")
            stroke = box[2] / 2 + (0.004 if not k and step >= 0 else 0.0)
            joints.extend([*q[k], stroke, -stroke])
        data = pose(model, joints)
        rows.append(clearance(model, data, step >= 0))
        if box == SMALL:
            for side in nero.SIDES:
                check_hold(model, data, side, height, 0.0)
                if step < 0 or side == "right":
                    check_hold(model, data, side, height, box[3])
    return np.min(rows, axis=0)[:2], np.max(rows, axis=0)[2]


if __name__ == "__main__":
    arm = Arm()
    print("face half width, depth, palm clearance", bounds(arm.model))
    for angle in (0, 45, 90):
        print(
            "angle, normals and tangent margin, offset deficit, centred tangents and margins",
            angle,
            loads(angle, 1),
            offset_deficit(arm.model, angle, 1),
            balance(B9, angle, 0.025, 1),
        )
    print("vertical B9 deficit", vertical_deficit(arm.model, 1))
    print("small tangents and margins", balance(SMALL, 90, 0.015, 0.30))
    for span in (0.45, 0.64):
        for box, height, angle in [(SMALL, 0.30, 90), (SMALL, 0.48, 90), *((B9, 0.48, a) for a in (0, 45, 90))]:
            print(span, box, height, angle)
            try:
                print(probe(arm, span, height, box, angle))
            except ValueError as error:
                print(error)
