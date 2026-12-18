"""SkyArm G1 scene builder (MjSpec): two fixed-base Menagerie UR5e, 4-cup suction tool (left), 140 mm equivalent
parallel gripper (right), 3-zone accumulating surfacevel conveyor with photo-eyes, outlet bins A-D and quarantine Q,
fixed and wrist cameras, rigid labelled parcels.

World frame: z up, conveyor flow +x, belt centreline y=0, belt top z=BELT_Z. Left arm on +y, right arm on -y.
Cameras follow MuJoCo convention (look along camera -z, image up = camera +y).

Label face frames (agreed convention, offset in metres from face centre, +u = print right, +v = print up,
u x v = outward normal):
  +z:(+x,+y)  -z:(+x,-y)  +x:(+y,+z)  -x:(-y,+z)  +y:(-x,+z)  -y:(+x,+z)
"""

import dataclasses
import pathlib

import line as conveyor
import mujoco
import numpy as np

HERE = pathlib.Path(__file__).resolve().parent
UR5E_XML = HERE / "assets" / "cache" / "universal_robots_ur5e" / "ur5e.xml"

DT = 0.002
BELT_Z = 0.75
BELT_HALF_W = 0.21
GUIDE_Y = 0.215  # inner face of side guides
STOP_X = 0.10  # inner face of the end stop
HEIGHT_GAUGE_Z = 0.75  # overhead rangefinder height above the belt
GAUGE_UPSTREAM = 0.06  # height gauge distance upstream of eye_z2
BEAM_Z = BELT_Z + 0.005
BEAM_Y = GUIDE_Y - 0.001  # just inside the inner guide face
EYE_STOP_IN = 0.005  # end-stop rangefinder sits inside the stop plate (world geoms are invisible to world sensors)
ZONES = (("z1", -1.90, -1.20), ("z2", -1.20, -0.50), ("z3", -0.50, STOP_X))
EYES = {"eye_z1": -1.22, "eye_z2": -0.52}  # photo-eyes across the belt at each zone's downstream end
BASES = {"left": (0.0, 0.45, BELT_Z), "right": (0.75, -0.32, BELT_Z)}
# Outlets are powered take-away plates (surfacevel along local +x) with 15 mm side lips and a collection bin past the
# far end. centre x, y and take-away yaw. The left arm places on all five; the right arm (gripped end overhanging the
# plate end) only on RIGHT_OUTLETS: D is out of reach and Q folds the arm onto itself (check_reach.py).
OUTLETS = {
    "A": (-0.62, 0.66, np.pi / 2),
    "B": (-0.05, 0.98, np.pi / 2),
    "C": (0.42, 0.26, 0.0),
    "D": (0.42, 0.62, 0.0),
    "Q": (0.42, -0.10, 0.0),
}
RIGHT_OUTLETS = ("C",)
OUTLET_HALF = (0.22, 0.17)  # plate half length (take-away) and half width
OUTLET_LIP = 0.015
OUTLET_SPEED = 0.15
BIN_HALF_Y = 0.16  # collection bin inner half width across the take-away direction
BIN_WALL = 0.007  # half thickness
SCAN = (-0.30, 0.33)  # scan station: bottom camera looks up from belt height, side camera looks along -y

# Suction tool, flange frame (z out of flange)
CUP_XY = ((0.04, 0.03), (0.04, -0.03), (-0.04, 0.03), (-0.04, -0.03))
CUP_R = 0.02  # lip radius; effective area uses this
CUP_RIM_N = 8
CUP_RIM_R = 0.017
CUP_RIM_SPHERE = 0.003
CUP_LIP_Z = 0.110  # relative to flange when bellows extended
CUP_STROKE = 0.010
CUP_TILT = np.deg2rad(10.0)  # bellows bending range
CUP_BEND_K = 3.0  # N m/rad bellows bending stiffness [assumed]
VACUUM_KPA = 55.0
CUP_FMAX = VACUUM_KPA * 1e3 * np.pi * CUP_R**2  # N per cup at full vacuum
# Gripper, flange frame
FINGER_STROKE = 0.070  # per finger, opening 0..140 mm
GRIP_TCP_Z = 0.200
GRIP_FORCE = 100.0  # N, within the 2F-140 public 10-125 N range


# Render size (width, height) per camera. Scanner sizes follow perception/README.md section 5 (70 mm Code128 needs
# >= 2.5 px per module at 0.4 m: 3840x2880 at 60 deg in one shot).
CAMERA_RES = {
    "top": (1920, 1440),
    "scan_top": (3840, 2880),
    "scan_bottom": (3840, 2880),
    "scan_side": (3840, 2880),
    "left_wrist": (640, 480),
    "right_wrist": (640, 480),
    "overview": (1280, 960),
    "closeup": (1280, 960),
}


@dataclasses.dataclass
class Label:
    face: str  # one of +x -x +y -y +z -z
    png: str  # path to RGB image; row 0 is the printed top
    size: tuple[float, float]  # (width along u, height along v) in metres
    offset: tuple[float, float] = (0.0, 0.0)  # (u, v) of label centre from face centre
    cover: float = 0.0  # fraction of the label height hidden under an opaque tape strip (visual only)


@dataclasses.dataclass
class Parcel:
    name: str
    size: tuple[float, float, float]  # full x, y, z in metres
    mass: float
    pos: tuple[float, float, float]  # initial centre
    yaw: float = 0.0
    labels: list[Label] = dataclasses.field(default_factory=list)
    rgba: tuple[float, float, float, float] = (0.72, 0.56, 0.36, 1.0)
    friction: float = 0.6
    shape: str = "box"  # box, flat (envelope or soft mailer), tube (cylinder lying along x), bag (core with lumps)
    lumps: tuple = ()  # bag only: (x, y, z, rx, ry, rz) ellipsoids in the body frame


FACE_FRAMES = {  # face -> (u, v); n = u x v
    "+z": ((1, 0, 0), (0, 1, 0)),
    "-z": ((1, 0, 0), (0, -1, 0)),
    "+x": ((0, 1, 0), (0, 0, 1)),
    "-x": ((0, -1, 0), (0, 0, 1)),
    "+y": ((-1, 0, 0), (0, 0, 1)),
    "-y": ((1, 0, 0), (0, 0, 1)),
}


def face_frame(face: str) -> np.ndarray:
    """3x3 matrix with columns u, v, n in the parcel body frame."""
    u, v = (np.array(a, float) for a in FACE_FRAMES[face])
    return np.column_stack([u, v, np.cross(u, v)])


def _quat(mat: np.ndarray) -> list[float]:
    q = np.zeros(4)
    mujoco.mju_mat2Quat(q, np.ascontiguousarray(mat).ravel())
    return q.tolist()


def _yaw_quat(yaw: float) -> list[float]:
    return [np.cos(yaw / 2), 0.0, 0.0, np.sin(yaw / 2)]


def add_parcel(spec: mujoco.MjSpec, p: Parcel) -> None:
    hx, hy, hz = (s / 2 for s in p.size)
    body = spec.worldbody.add_body(name=p.name, pos=list(p.pos), quat=_yaw_quat(p.yaw))
    body.add_freejoint(name=p.name)
    if p.shape not in ("box", "flat", "tube", "bag"):
        raise ValueError(f"unknown parcel shape {p.shape}")
    contact = dict(rgba=list(p.rgba), friction=[p.friction, 0.005, 0.0001], **FIRM, condim=4)
    if p.shape == "tube":  # size = (length, diameter, diameter); labels sit on the tangent planes of the bounding box
        # Rolling resistance of a card tube (2 mm), or it rolls on forever once the belt stops.
        rolling = contact | dict(friction=[p.friction, 0.005, 0.002], condim=6)
        body.add_geom(name=p.name, type=mujoco.mjtGeom.mjGEOM_CYLINDER, size=[hz, hx], zaxis=[1, 0, 0], mass=p.mass,
                      **rolling)  # fmt: skip
    else:
        body.add_geom(name=p.name, type=mujoco.mjtGeom.mjGEOM_BOX, size=[hx, hy, hz], mass=p.mass, **contact)
    for i, (x, y, z, rx, ry, rz) in enumerate(p.lumps):
        body.add_geom(name=f"{p.name}_lump{i}", type=mujoco.mjtGeom.mjGEOM_ELLIPSOID, pos=[x, y, z],
                      size=[rx, ry, rz], mass=p.mass * 0.05, **contact)  # fmt: skip
    half = np.array([hx, hy, hz])
    for i, lab in enumerate(p.labels):
        tex = f"{p.name}_label{i}"
        spec.add_texture(name=tex, type=mujoco.mjtTexture.mjTEXTURE_2D, file=str(pathlib.Path(lab.png).resolve()))
        mat = spec.add_material(name=tex)
        mat.textures[mujoco.mjtTextureRole.mjTEXROLE_RGB] = tex
        R = face_frame(lab.face)
        n = R[:, 2]
        centre = n * (half @ np.abs(n)) + R[:, 0] * lab.offset[0] + R[:, 1] * lab.offset[1]
        body.add_geom(
            name=tex,
            type=mujoco.mjtGeom.mjGEOM_BOX,
            size=[lab.size[0] / 2, lab.size[1] / 2, 0.0003],
            pos=(centre + n * 0.0003).tolist(),
            quat=_quat(R),
            material=tex,
            contype=0,
            conaffinity=0,
            mass=0,
            group=1,
        )
        if lab.cover > 0:  # tape across the lower part of the print, 0.5 mm above the paper
            h = lab.size[1] * lab.cover
            body.add_geom(
                name=f"{tex}_tape", type=mujoco.mjtGeom.mjGEOM_BOX, size=[lab.size[0] / 2 + 0.004, h / 2, 0.0003],
                pos=(centre + n * 0.0009 - R[:, 1] * (lab.size[1] - h) / 2).tolist(), quat=_quat(R),
                rgba=[0.62, 0.47, 0.25, 1], contype=0, conaffinity=0, mass=0, group=1,
            )  # fmt: skip


def _box(parent, name, size, pos, rgba=(0.5, 0.5, 0.5, 1), **kw):
    return parent.add_geom(
        name=name, type=mujoco.mjtGeom.mjGEOM_BOX, size=list(size), pos=list(pos), rgba=list(rgba), **kw
    )


def _rangefinder(spec, name, pos, zaxis):
    z = np.array(zaxis, float)
    x = np.cross([0, 0, 1], z) if abs(z[2]) < 0.9 else np.array([1.0, 0, 0])
    R = np.column_stack([x, np.cross(z, x), z])
    spec.worldbody.add_site(name=name, pos=list(pos), quat=_quat(R), size=[0.006, 0, 0], rgba=[1, 0, 0, 1])
    s = spec.add_sensor(
        name=name, type=mujoco.mjtSensor.mjSENS_RANGEFINDER, objtype=mujoco.mjtObj.mjOBJ_SITE, objname=name
    )
    s.intprm[0] = 1  # data="dist"


def _camera(parent, name, pos, forward, up, fovy):
    f = np.array(forward, float) / np.linalg.norm(forward)
    u = np.array(up, float)
    x = np.cross(f, u)
    x /= np.linalg.norm(x)
    y = np.cross(x, f)
    parent.add_camera(name=name, pos=list(pos), quat=_quat(np.column_stack([x, y, -f])), fovy=fovy)


def _suction_tool(spec, arm_prefix: str) -> None:
    site = spec.site(f"{arm_prefix}attachment_site")
    tool = spec.body(f"{arm_prefix}wrist_3_link").add_body(name="left_tool", pos=site.pos, quat=site.quat)
    tool.gravcomp = 1.0  # configured tool payload, compensated through the arm actuators like a UR controller
    tool.add_geom(
        name="left_adapter",
        type=mujoco.mjtGeom.mjGEOM_CYLINDER,
        size=[0.04, 0.02],
        pos=[0, 0, 0.02],
        mass=0.3,
        rgba=[0.3, 0.3, 0.32, 1],
    )
    _box(tool, "left_manifold", (0.075, 0.06, 0.01), (0, 0, 0.05), (0.2, 0.4, 0.7, 1), mass=0.4)
    tool.add_site(name="left_ft", pos=[0, 0, 0])
    tool.add_site(name="left_tcp", pos=[0, 0, CUP_LIP_Z], size=[0.005, 0, 0], rgba=[0, 1, 0, 1])
    spec.add_sensor(
        name="left_force", type=mujoco.mjtSensor.mjSENS_FORCE, objtype=mujoco.mjtObj.mjOBJ_SITE, objname="left_ft"
    )
    spec.add_sensor(
        name="left_torque", type=mujoco.mjtSensor.mjSENS_TORQUE, objtype=mujoco.mjtObj.mjOBJ_SITE, objname="left_ft"
    )
    for c, (x, y) in enumerate(CUP_XY):
        cup = tool.add_body(name=f"left_cup{c}", pos=[x, y, 0.06])
        cup.add_joint(
            name=f"left_cup{c}_bellows",
            type=mujoco.mjtJoint.mjJNT_SLIDE,
            axis=[0, 0, 1],
            range=[-CUP_STROKE, 0.0],
            stiffness=1500.0,
            springref=0.0,
            damping=8.0,
            armature=0.01,
        )
        for ax, axis in (("tx", [1, 0, 0]), ("ty", [0, 1, 0])):  # bellows bending lets the lip conform +-10 deg
            cup.add_joint(
                name=f"left_cup{c}_{ax}",
                type=mujoco.mjtJoint.mjJNT_HINGE,
                axis=axis,
                pos=[0, 0, CUP_LIP_Z - 0.06],
                range=[-CUP_TILT, CUP_TILT],
                stiffness=CUP_BEND_K,
                damping=0.02,
                armature=1e-4,
            )
        cup.add_geom(
            name=f"left_cup{c}_body",
            type=mujoco.mjtGeom.mjGEOM_CYLINDER,
            size=[CUP_R, 0.022],
            pos=[0, 0, 0.026],
            rgba=[0.1, 0.1, 0.1, 1],
            contype=0,
            conaffinity=0,
            mass=0.03,
        )
        for k in range(CUP_RIM_N):
            a = 2 * np.pi * k / CUP_RIM_N
            cup.add_geom(
                name=f"left_cup{c}_rim{k}",
                type=mujoco.mjtGeom.mjGEOM_SPHERE,
                size=[CUP_RIM_SPHERE, 0, 0],
                pos=[CUP_RIM_R * np.cos(a), CUP_RIM_R * np.sin(a), CUP_LIP_Z - 0.06 - CUP_RIM_SPHERE],
                rgba=[0.15, 0.15, 0.15, 1],
                friction=[1.0, 0.01, 0.001],
                condim=4,
                mass=0.001,
                solref=[0.020, 1.0],
                solimp=[0.95, 0.99, 0.001, 0.5, 2],
            )
        cup.add_site(name=f"left_cup{c}", pos=[0, 0, CUP_LIP_Z - 0.06], size=[CUP_R, 0, 0], rgba=[0, 0, 0, 0])
        a = spec.add_actuator(
            name=f"left_cup{c}_vacuum",
            trntype=mujoco.mjtTrn.mjTRN_BODY,
            target=f"left_cup{c}",
            ctrlrange=[0.0, CUP_FMAX],
            ctrllimited=1,
        )
        a.gainprm[0] = 1.0
        spec.add_sensor(
            name=f"left_cup{c}_stroke",
            type=mujoco.mjtSensor.mjSENS_JOINTPOS,
            objtype=mujoco.mjtObj.mjOBJ_JOINT,
            objname=f"left_cup{c}_bellows",
        )
    _camera(tool, "left_wrist", (0.0, -0.085, 0.03), (0, 0.35, 1), (0, 1, 0), 70)


def _gripper(spec, arm_prefix: str) -> None:
    site = spec.site(f"{arm_prefix}attachment_site")
    tool = spec.body(f"{arm_prefix}wrist_3_link").add_body(name="right_tool", pos=site.pos, quat=site.quat)
    tool.gravcomp = 1.0
    tool.add_geom(
        name="right_coupler",
        type=mujoco.mjtGeom.mjGEOM_CYLINDER,
        size=[0.04, 0.02],
        pos=[0, 0, 0.02],
        mass=0.3,
        rgba=[0.3, 0.3, 0.32, 1],
    )
    _box(tool, "right_palm", (0.035, 0.10, 0.04), (0, 0, 0.08), (0.15, 0.15, 0.15, 1), mass=0.8)
    tool.add_site(name="right_ft", pos=[0, 0, 0])
    tool.add_site(name="right_tcp", pos=[0, 0, GRIP_TCP_Z], size=[0.005, 0, 0], rgba=[0, 1, 0, 1])
    spec.add_sensor(
        name="right_force", type=mujoco.mjtSensor.mjSENS_FORCE, objtype=mujoco.mjtObj.mjOBJ_SITE, objname="right_ft"
    )
    spec.add_sensor(
        name="right_torque", type=mujoco.mjtSensor.mjSENS_TORQUE, objtype=mujoco.mjtObj.mjOBJ_SITE, objname="right_ft"
    )
    for side, sgn in (("a", 1.0), ("b", -1.0)):
        f = tool.add_body(name=f"right_finger_{side}", pos=[0, 0, 0])
        f.add_joint(
            name=f"right_finger_{side}",
            type=mujoco.mjtJoint.mjJNT_SLIDE,
            axis=[0, sgn, 0],
            range=[0.0, FINGER_STROKE],
            damping=20.0,
            armature=0.05,
            frictionloss=1.0,
        )
        # finger link outside the pad; pad inner face sits at |y| = q (joint position) so opening = 2q
        _box(f, f"right_finger_{side}_link", (0.02, 0.005, 0.06), (0, sgn * 0.011, 0.17), (0.2, 0.2, 0.2, 1), mass=0.1)
        _box(
            f,
            f"right_pad_{side}",
            (0.018, 0.003, 0.03),
            (0, sgn * 0.003, GRIP_TCP_Z),
            (0.9, 0.5, 0.1, 1),
            mass=0.01,
            friction=[1.2, 0.02, 0.001],
            condim=4,
            **FIRM,
        )
        f.add_site(
            name=f"right_pad_{side}",
            pos=[0, sgn * 0.003, GRIP_TCP_Z],
            size=[0.018, 0.004, 0.03],
            type=mujoco.mjtGeom.mjGEOM_BOX,
            rgba=[0, 0, 0, 0],
        )
        spec.add_sensor(
            name=f"right_pad_{side}_touch",
            type=mujoco.mjtSensor.mjSENS_TOUCH,
            objtype=mujoco.mjtObj.mjOBJ_SITE,
            objname=f"right_pad_{side}",
        )
    eq = spec.add_equality(
        type=mujoco.mjtEq.mjEQ_JOINT,
        name1="right_finger_b",
        name2="right_finger_a",
        objtype=mujoco.mjtObj.mjOBJ_JOINT,
    )
    eq.data[:5] = [0, 1, 0, 0, 0]
    act = spec.add_actuator(
        name="right_grip",
        trntype=mujoco.mjtTrn.mjTRN_JOINT,
        target="right_finger_a",
        ctrlrange=[0.0, FINGER_STROKE],
        ctrllimited=1,
        forcerange=[-GRIP_FORCE, GRIP_FORCE],
        forcelimited=1,
        gaintype=mujoco.mjtGain.mjGAIN_FIXED,
        biastype=mujoco.mjtBias.mjBIAS_AFFINE,
    )
    act.gainprm[0] = 3000.0
    act.biasprm[:3] = [0.0, -3000.0, -60.0]
    for j in ("a", "b"):
        spec.add_sensor(
            name=f"right_finger_{j}_pos",
            type=mujoco.mjtSensor.mjSENS_JOINTPOS,
            objtype=mujoco.mjtObj.mjOBJ_JOINT,
            objname=f"right_finger_{j}",
        )
    spec.add_sensor(
        name="right_grip_force",
        type=mujoco.mjtSensor.mjSENS_ACTUATORFRC,
        objtype=mujoco.mjtObj.mjOBJ_ACTUATOR,
        objname="right_grip",
    )
    _camera(tool, "right_wrist", (0.0, -0.075, 0.03), (0, 0.3, 1), (0, 1, 0), 70)


def arm_spec(side: str) -> mujoco.MjSpec:
    """One UR5e with its base at BASES[side] facing the belt; used for the scene and for per-arm IK models."""
    ur = mujoco.MjSpec.from_file(str(UR5E_XML))
    for b in ur.bodies:  # arm links compensate their own weight through the joint actuators (within forcerange)
        if b.name != "world":
            b.gravcomp = 1.0
    for j in ur.joints:
        j.actgravcomp = 1
    return ur


# Keep min friction mixing. Default parcel solref would average a 4 ms contact to 12 ms.
FIRM = dict(solref=[0.004, 1.0], solimp=[0.98, 0.995, 0.001, 0.5, 2])


def line_positions(sizes, yaws):
    return conveyor.positions(sizes, yaws, BELT_Z)


def check_line_layout(parcels, line):
    if line != conveyor.LINE:
        raise ValueError("unknown continuous line")
    positions = line_positions([p.size for p in parcels], [p.yaw for p in parcels])
    for p, expected in zip(parcels, positions, strict=True):
        if np.shape(p.pos) != (3,) or not np.allclose(p.pos, expected, atol=1e-8, rtol=0.0):
            raise ValueError("incorrect continuous infeed position")


def _lane(spec, ob, k, x, y, yaw, col):
    """Synchronous transfer across a coplanar seam. Keep the pedestal and lower jaw clear."""

    def belt(name, lo, hi, side, half):
        _box(
            ob,
            name,
            ((hi - lo) / 2, half, 0.01),
            ((hi + lo) / 2, side, BELT_Z - 0.01),
            col,
            friction=[0.8, 0.005, 0.0001],
            surfacevel=[0.0] * 6,
            **FIRM,
        )

    start = OUTLET_HALF[0]
    if k == "C":
        for side, sign in (("a", -1), ("b", 1)):
            belt("bin_C_bridge_" + side, start, 0.65, 0.052 * sign, 0.011)
        start = 0.65
    elif k == "Q":
        belt("bin_Q_bridge", start, 0.56, 0.0, 0.095)
        start = 0.56
    end = start + conveyor.LENGTH
    belt(f"bin_{k}_floor", start, end, 0.0, 0.17)
    for sign in (-1, 1):
        _box(
            ob,
            f"bin_{k}_wy{sign:+d}",
            (conveyor.LENGTH / 2, 0.004, 0.008),
            (start + conveyor.LENGTH / 2, sign * 0.174, BELT_Z + 0.008),
            col,
            **FIRM,
        )
    _box(ob, f"bin_{k}_wx", (0.005, 0.178, 0.008), (end + 0.005, 0, BELT_Z + 0.008), col, **FIRM)
    c, s = np.cos(yaw), np.sin(yaw)
    for suffix, dx in (("near", 0.0), ("far", 0.16), ("end", end - 0.20)):
        _rangefinder(spec, f"take_{k}_{suffix}", (x + c * dx - s * 0.166, y + s * dx + c * 0.166, BEAM_Z), (s, -c, 0))


def build(parcels: list[Parcel], dt: float = DT, line=None) -> mujoco.MjSpec:
    if line is not None and line != conveyor.LINE:
        raise ValueError("unknown continuous line")
    spec = mujoco.MjSpec()
    spec.modelname = "skyarm_g1"
    spec.option.timestep = dt
    spec.option.integrator = mujoco.mjtIntegrator.mjINT_IMPLICITFAST
    spec.option.cone = mujoco.mjtCone.mjCONE_ELLIPTIC
    spec.option.impratio = 10
    spec.option.fricmix = mujoco.mjtFricMix.mjFRICMIX_MIN  # contact friction = min of the pair, declared per geom
    spec.compiler.degree = False
    spec.visual.global_.offwidth = max(w for w, _ in CAMERA_RES.values())
    spec.visual.global_.offheight = max(h for _, h in CAMERA_RES.values())
    spec.stat.center = [0.3, 0.0, 0.9]
    spec.stat.extent = 1.6
    wb = spec.worldbody
    wb.add_light(
        name="sun",
        pos=[0, 0, 3.0],
        dir=[0, 0, -1],
        type=mujoco.mjtLightType.mjLIGHT_DIRECTIONAL,
        diffuse=[0.45, 0.45, 0.45],
        specular=[0.05, 0.05, 0.05],
    )
    wb.add_light(name="fill", pos=[1.5, -1.5, 2.5], dir=[-0.5, 0.5, -1], diffuse=[0.25, 0.25, 0.25],
                 specular=[0, 0, 0])  # fmt: skip
    # Sun + fill + headlight used to sum to ~1.5 on up-facing surfaces and clipped the top view (cockpit report);
    # the scanners now carry their own illumination. Values from perception/station_check.proposed_lighting.
    spec.visual.headlight.diffuse = [0.15, 0.15, 0.15]
    spec.visual.headlight.ambient = [0.15, 0.15, 0.15]
    spec.visual.headlight.specular = [0, 0, 0]
    wb.add_geom(name="floor", type=mujoco.mjtGeom.mjGEOM_PLANE, size=[4, 4, 0.1], rgba=[0.82, 0.82, 0.8, 1])

    # conveyor: frame below, one geom per accumulation zone, side guides and the end stop
    gray = (0.25, 0.25, 0.27, 1)
    lo = conveyor.START if line else ZONES[0][1]
    middle = (lo + STOP_X) / 2 if line else -0.90
    half = (STOP_X - lo) / 2
    _box(
        wb, "belt_frame", (half + 0.05, BELT_HALF_W + 0.03, (BELT_Z - 0.04) / 2), (middle, 0, (BELT_Z - 0.04) / 2), gray
    )
    for name, x0, x1 in ZONES:
        if name == "z1":
            x0 = lo
        _box(
            wb,
            f"belt_{name}",
            ((x1 - x0) / 2 - 0.001, BELT_HALF_W, 0.02),
            ((x0 + x1) / 2, 0, BELT_Z - 0.02),
            (0.12, 0.12, 0.12, 1),
            friction=[0.9, 0.005, 0.0001],
        )
    for s in (1, -1):
        _box(
            wb,
            f"guide_{'l' if s > 0 else 'r'}",
            (half, 0.01, 0.025),
            (middle, s * (GUIDE_Y + 0.01), BELT_Z + 0.025),
            (0.7, 0.7, 0.1, 1),
            friction=[0.05, 0.005, 0.0001],
        )
    _box(
        wb,
        "end_stop",
        (0.01, BELT_HALF_W, 0.03),
        (STOP_X + 0.01, 0, BELT_Z + 0.03),
        (0.8, 0.2, 0.2, 1),
        **FIRM,
        friction=[0.1, 0.005, 0.0001],
    )
    # sensors: photo-eyes across the belt (y), end-stop distance (-x), side gaps (+-y), overhead height (-z)
    for name, x in EYES.items():
        _rangefinder(spec, name, (x, BEAM_Y, BEAM_Z), (0, -1, 0))
    _rangefinder(spec, "eye_stop", (STOP_X + EYE_STOP_IN, 0, BEAM_Z), (-1, 0, 0))
    _rangefinder(spec, "gap_l", (STOP_X - 0.05, BEAM_Y, BEAM_Z), (0, -1, 0))
    _rangefinder(spec, "gap_r", (STOP_X - 0.05, -BEAM_Y, BEAM_Z), (0, 1, 0))
    hx_ = EYES["eye_z2"] - GAUGE_UPSTREAM  # overhead height gauge upstream of eye_z2, aligned by belt travel
    _rangefinder(spec, "height", (hx_, 0, BELT_Z + HEIGHT_GAUGE_Z), (0, 0, -1))
    _box(wb, "height_post", (0.02, 0.02, 0.4), (hx_, -0.32, BELT_Z + 0.4), gray)
    _box(wb, "height_arm", (0.03, 0.17, 0.01), (hx_, -0.15, BELT_Z + HEIGHT_GAUGE_Z + 0.02), gray)

    # outlets: take-away plate, side lips, frame and collection bin past the far end
    for k, (x, y, yaw) in OUTLETS.items():
        col = (0.2, 0.55, 0.25, 1) if k != "Q" else (0.75, 0.15, 0.15, 1)
        hx, hy = OUTLET_HALF
        ob = wb.add_body(name=f"outlet_{k}", pos=[x, y, 0.0], quat=_yaw_quat(yaw))
        _box(
            ob,
            f"outlet_{k}",
            (hx, hy, 0.01),
            (0, 0, BELT_Z - 0.01),
            (0.15, 0.15, 0.15, 1),
            friction=[0.8, 0.005, 0.0001],
            **FIRM,
            surfacevel=[0.0 if line else OUTLET_SPEED, 0, 0, 0, 0, 0],
        )
        _box(ob, f"outlet_{k}_frame", (hx, hy, (BELT_Z - 0.02) / 2), (0, 0, (BELT_Z - 0.02) / 2), gray)
        for sgn in (1, -1):
            _box(
                ob,
                f"outlet_{k}_lip{sgn:+d}",
                (hx, 0.005, OUTLET_LIP / 2 + 0.005),
                (0, sgn * (hy + 0.005), BELT_Z + OUTLET_LIP / 2 - 0.005),
                col,
                friction=[0.1, 0.005, 0.0001],
            )
        if line:
            _lane(spec, ob, k, x, y, yaw, col)
            continue
        # bins stay inside the 0.36 m outlet pitch (audit: C/D/Q bins used to overlap by 60 mm)
        bx, t, bz, by = hx + 0.26, BIN_WALL, BELT_Z, (0.135 if k == "Q" else BIN_HALF_Y)
        if k == "C":
            # Split receiver leaves an open channel for the lower jaw and palm.
            for sign, suffix in ((1, "floor"), (-1, "rail")):
                _box(
                    ob,
                    f"bin_C_{suffix}",
                    (0.048, 0.011, 0.01),
                    (hx + 0.138, sign * 0.066, bz - 0.01),
                    col,
                    friction=[0.13, 0.005, 0.0001],
                    **FIRM,
                )
            continue
        _box(
            ob,
            f"bin_{k}_floor",
            (0.24, by + 2 * t, 0.01),
            (bx, 0, bz - 0.01),
            col,
            friction=[0.01, 0.005, 0.0001],
            **FIRM,
        )
        for sgn in (1, -1):
            _box(ob, f"bin_{k}_wy{sgn:+d}", (0.24, t, 0.008), (bx, sgn * (by + t), bz + 0.008), col, **FIRM)
        _box(ob, f"bin_{k}_wx", (t, by + 2 * t, 0.008), (bx + 0.24 + t, 0, bz + 0.008), col, **FIRM)

    # fixed cameras: top view over the pick zone, triggered bottom and side scanners
    _camera(wb, "top", (STOP_X - 0.2, 0.0, BELT_Z + 1.05), (0, 0, -1), (1, 0, 0), 45)
    # Independent trigger. Keep the wide positioning camera and its calibrated axes unchanged.
    _camera(wb, "scan_top", (STOP_X - 0.175, 0, BELT_Z + 1.05), (0, 0, -1), (0, 1, 0), 20)
    _camera(wb, "scan_bottom", (SCAN[0], SCAN[1], BELT_Z + 0.001), (0, 0, 1), (1, 0, 0), 49)
    _box(wb, "scan_bottom_housing", (0.05, 0.05, BELT_Z / 2), (SCAN[0], SCAN[1], BELT_Z / 2), gray)
    # 55 deg keeps a 70 mm Code128 at >= 2.5 px/module at the side scan depth (perception README section 6)
    _camera(wb, "scan_side", (SCAN[0], SCAN[1] + 0.55, BELT_Z + 0.50), (0, -1, 0), (0, 0, 1), 43)
    for name, pos, d in (("scan_bottom_light", (SCAN[0], SCAN[1], BELT_Z + 0.02), (0, 0, 1)),
                         ("scan_side_light", (SCAN[0], SCAN[1] + 0.5, BELT_Z + 0.40), (0, -1, 0))):  # fmt: skip
        wb.add_light(name=name, pos=list(pos), dir=list(d), diffuse=[0.6, 0.6, 0.6], specular=[0, 0, 0],
                     cutoff=60, exponent=2, attenuation=[1, 0, 0])  # fmt: skip
    _box(wb, "scan_side_post", (0.03, 0.03, (BELT_Z + 0.40) / 2), (SCAN[0], SCAN[1] + 0.6, (BELT_Z + 0.4) / 2), gray)
    _camera(wb, "overview", (1.7, -1.7, 2.1), (-1.6, 1.9, -1.3), (0, 0, 1), 55)
    _camera(wb, "closeup", (1.25, -0.95, 1.65), (-1.0, 1.05, -0.65), (0, 0, 1), 50)

    # arms on pedestals; Menagerie base is rotated 180 deg about z, we add yaw to face the belt
    for side, yaw in (("left", -np.pi / 2), ("right", np.pi / 2)):
        x, y, z = BASES[side]
        _box(wb, f"{side}_pedestal", (0.1, 0.1, z / 2 - 0.0005), (x, y, z / 2), gray)
        frame = wb.add_frame(pos=[x, y, z], quat=_yaw_quat(yaw))
        frame.attach_body(arm_spec(side).body("base"), f"{side}/", "")
    _suction_tool(spec, "left/")
    _gripper(spec, "right/")
    for side in ("left", "right"):
        for jn in ("shoulder_pan", "shoulder_lift", "elbow", "wrist_1", "wrist_2", "wrist_3"):
            spec.add_sensor(
                name=f"{side}/{jn}_pos",
                type=mujoco.mjtSensor.mjSENS_JOINTPOS,
                objtype=mujoco.mjtObj.mjOBJ_JOINT,
                objname=f"{side}/{jn}_joint",
            )
    # the tool flange cannot collide with its own wrist link
    spec.add_exclude(bodyname1="left/wrist_3_link", bodyname2="left_tool")
    spec.add_exclude(bodyname1="right/wrist_3_link", bodyname2="right_tool")
    for side in ("a", "b"):
        spec.add_exclude(bodyname1="right_tool", bodyname2=f"right_finger_{side}")
        spec.add_exclude(bodyname1="right/wrist_3_link", bodyname2=f"right_finger_{side}")
    for c in range(len(CUP_XY)):
        spec.add_exclude(bodyname1="left_tool", bodyname2=f"left_cup{c}")
    for p in parcels:
        add_parcel(spec, p)
    return spec


HOME = {  # ready poses, tool down: left over the pick zone (0, 0.15, 1.15), right parked at (0.55, -0.55, 1.15)
    "left": [2.6785, -2.1019, 1.895, -1.3639, -1.5708, 2.6785],
    "right": [-1.1709, -2.0246, 1.6181, -1.1643, -1.5708, 1.9707],
}


def arm_qpos_adr(m: mujoco.MjModel, side: str) -> np.ndarray:
    return np.array([m.jnt_qposadr[m.joint(f"{side}/{j}_joint").id] for j in _JOINTS])


_JOINTS = ("shoulder_pan", "shoulder_lift", "elbow", "wrist_1", "wrist_2", "wrist_3")
