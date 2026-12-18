"""Varied parcels and their own physics, without any arm: four shapes x three sizes, any yaw, QR label on any face
(up, sideways or down), at the centre, a corner or an offset, a third partly taped.

The check covers only the parcel: geometry, mass and inertia, friction, the soft bag (MuJoCo FEM flex), settling and
conveying on a physically moving belt plate, and whether fixed scan cameras see and decode the label. Whether a
parcel can be grasped is left to Skydive trials.

Usage from the repository root (the root on PYTHONPATH for the perception package, sim/ for the flat sim modules):
    PYTHONPATH=. sim/.venv/bin/python sim/parcel_mix.py validate [--per N] [--fast]   # mixed lines, 1x clock
    PYTHONPATH=. sim/.venv/bin/python sim/parcel_mix.py review                         # out/parcel_mix/review.png
    PYTHONPATH=. sim/.venv/bin/python sim/parcel_mix.py overview                       # out/parcel_mix/overview.png
"""

import dataclasses
import hashlib
import json
import os
import pathlib
import subprocess
import sys
import time
from concurrent.futures import ThreadPoolExecutor

import mujoco
import numpy as np
import scene
from PIL import Image, ImageDraw

from perception import decoder, labels

HERE = pathlib.Path(__file__).resolve().parent

OUT = HERE / "out" / "parcel_mix"
SHAPES = ("box", "flat", "tube", "bag")
SIZES = ("S", "M", "L")
# Full (x, y, z) ranges in metres and mass ranges in kg (tube: length, diameter).
DIMS = {
    ("box", "S"): ((0.10, 0.15), (0.08, 0.12), (0.05, 0.09), (0.2, 0.6)),
    ("box", "M"): ((0.20, 0.28), (0.14, 0.20), (0.08, 0.14), (0.6, 1.5)),
    ("box", "L"): ((0.30, 0.38), (0.22, 0.28), (0.14, 0.20), (1.5, 2.5)),  # 2.5 kg cap from the heavy box runs
    ("flat", "S"): ((0.16, 0.22), (0.11, 0.15), (0.021, 0.026), (0.05, 0.2)),
    ("flat", "M"): ((0.24, 0.30), (0.16, 0.22), (0.022, 0.035), (0.1, 0.4)),
    ("flat", "L"): ((0.32, 0.38), (0.24, 0.30), (0.025, 0.045), (0.2, 0.7)),
    ("tube", "S"): ((0.15, 0.22), (0.05, 0.06), None, (0.1, 0.3)),
    ("tube", "M"): ((0.25, 0.32), (0.07, 0.09), None, (0.3, 0.8)),
    ("tube", "L"): ((0.34, 0.40), (0.10, 0.12), None, (0.6, 1.5)),
    ("bag", "S"): ((0.14, 0.20), (0.10, 0.14), (0.04, 0.07), (0.1, 0.4)),
    ("bag", "M"): ((0.22, 0.30), (0.16, 0.22), (0.06, 0.10), (0.3, 1.0)),
    ("bag", "L"): ((0.32, 0.38), (0.22, 0.28), (0.08, 0.13), (0.8, 2.0)),
}
FRICTION = {"box": (0.45, 0.65), "flat": (0.30, 0.50), "tube": (0.40, 0.60), "bag": (0.35, 0.55)}  # assumed ranges
BELT_FRICTION = 0.9  # MuJoCo takes the larger of the pair by default, so the parcel value is used only if larger
# Bag softness: time constant (s) of the soft equality constraint on every flex edge. Under the NERO station options
# (implicitfast, 2 ms) FEM elasticity is not available, and edge constraints alone let a tetrahedron flip inside out.
# Measured on 12 bags (4 per size) after 4 s with 2.5 s of conveying: 0.05 to 0.06 s keeps 92 to 99 % of the drawn
# height with no inverted element; at 0.065 s an L bag inverts 34 elements and from 0.07 s L bags collapse. The range
# keeps a margin below that. A constraint softness, not a measured material modulus.
SOFT = (0.048, 0.058)
COLOURS = {"box": (0.72, 0.56, 0.36, 1), "flat": (0.92, 0.90, 0.84, 1), "tube": (0.55, 0.62, 0.70, 1),
           "bag": (0.30, 0.42, 0.62, 1)}  # fmt: skip
CODES = ("SA20481733", "SA77310429", "SA51902866", "SA30657714")
FACES = ("+z", "+x", "-x", "+y", "-y", "-z")
DT = 0.002  # same solver options as the NERO station (sim/NERO.md): implicitfast, elliptic, impratio 10, <= 2 ms
ROLL = 0.002  # m, rolling friction of a tube on the belt, assumed
BELT_HALF = 0.36  # m, NERO flat belt is 720 mm wide (sim/NERO.md)
SPEED = 0.25  # m/s belt
GAP = 0.15  # m between neighbouring footprints on the belt
SCAN_X = 0.0  # fixed cameras look at this belt station; the bottom one sees through a window in the belt cover
CAMERAS = {  # name: pos, xyaxes, fovy, (width, height); 3840 x 2880 like the G1 scan cameras (sim/scene.py)
    "top": ((0, 0, 1.1), (1, 0, 0, 0, 1, 0), 40, (3840, 2880)),
    "bottom": ((0, 0, -0.9), (1, 0, 0, 0, -1, 0), 40, (3840, 2880)),
    "left": ((0, 0.80, 0.10), (-1, 0, 0, 0, -0.15, 0.99), 34, (3840, 2880)),
    "right": ((0, -0.80, 0.10), (1, 0, 0, 0, 0.15, 0.99), 34, (3840, 2880)),
    "front": ((0.55, 0, 0.42), (0, 1, 0, -0.6, 0, 0.8), 40, (3840, 2880)),
    "back": ((-0.55, 0, 0.42), (0, -1, 0, 0.6, 0, 0.8), 40, (3840, 2880)),
}


@dataclasses.dataclass
class Item:
    shape: str
    size_class: str
    size: tuple
    mass: float
    yaw: float
    code: str
    face: str  # parcel face that carries the QR label; +z up, -z down, the rest sideways
    spot: str  # centre, corner or offset
    offset: tuple
    label: float  # label edge in metres
    cover: float
    lumps: tuple = ()  # rigid stand-in for the bag in sim/live_mix.py only
    friction: float = 0.6
    soft: float = 0.0  # bag only, edge constraint time constant in s

    @property
    def facing(self):
        return {"+z": "up", "-z": "down"}.get(self.face, "side")


def draw(rng, shape, size_class, top_only=False):
    """One random item of the class. Yaw is unrestricted; the label face, spot and tape are drawn independently.
    top_only puts the label on the top face (+z), as label-up induction does; the face is still drawn, so every other
    field of a seed is the same either way."""
    a, b, c, (m0, m1) = DIMS[shape, size_class]
    if shape == "tube":
        d = rng.uniform(*b)
        size = (rng.uniform(*a), d, d)
    else:
        size = (rng.uniform(*a), rng.uniform(*b), rng.uniform(*c))

    def fit(face):  # the face's half extents, whether it is a tube's end cap, and the label it can carry
        u, v, n = (np.abs(col) for col in scene.face_frame(face).T)
        fu, fv = u @ size / 2, v @ size / 2
        cap = shape == "tube" and n[0] > 0.5
        room = size[1] / np.sqrt(2) - 0.004 if cap else min(fu, fv) * 2 - 0.008
        return fu, fv, cap, float(min(room, 0.09))

    while True:  # faces that cannot carry a 40 mm label (a small bag's rim, a thin tube's end cap) are redrawn
        face = FACES[rng.integers(len(FACES))]
        if shape == "flat":  # an envelope has no printable rim: up or down only
            face = ("+z", "-z")[rng.integers(2)]
        fu, fv, cap, label = fit(face)
        if label >= 0.04:
            break
    if top_only:  # every top face carries 40 mm or more
        face = "+z"
        fu, fv, cap, label = fit(face)
    mu, mv = (0.0, 0.0) if cap else (max(fu - label / 2 - 0.004, 0.0), max(fv - label / 2 - 0.004, 0.0))
    spot = ("centre", "corner", "offset")[rng.integers(3)]
    if spot == "centre":
        offset = (0.0, 0.0)
    elif spot == "corner":
        offset = (mu * rng.choice([-1, 1]), mv * rng.choice([-1, 1]))
    else:
        offset = (rng.uniform(-mu, mu), rng.uniform(-mv, mv))
    cover = float(rng.choice([0.0, 0.0, rng.uniform(0.08, 0.2)]))  # one in three partly taped
    lumps = ()
    if shape == "bag":
        lumps = tuple(
            (sx * size[0] * rng.uniform(0.2, 0.4), sy * size[1] * rng.uniform(0.3, 0.45), -size[2] * 0.2,
             size[0] * 0.15, size[1] * 0.12, size[2] * 0.3)
            for sx, sy in ((-1, -1), (1, 1), (rng.choice([-1, 1]), -1))
        )  # fmt: skip
    return Item(shape, size_class, tuple(float(s) for s in size), float(rng.uniform(m0, m1)),
                float(rng.uniform(-np.pi, np.pi)), CODES[rng.integers(len(CODES))], face, spot,
                tuple(float(o) for o in offset), label, cover, lumps, float(rng.uniform(*FRICTION[shape])),
                float(rng.uniform(*SOFT)) if shape == "bag" else 0.0)  # fmt: skip


def label_png(text):
    # None: blank label. "big": the number printed large across the top, readable in the desk's camera views
    path = OUT / "labels" / f"label_{hashlib.sha256(str(text).encode()).hexdigest()[:16]}_big.png"
    if not path.exists():
        path.parent.mkdir(parents=True, exist_ok=True)
        labels.make_label(path, text, "qr", headline=True)
    return str(path)


def parcel(item, name="p", pos=None):
    """Rigid scene.Parcel for the G1 station preview (sim/live_mix.py); the bag is its rigid stand-in there."""
    lab = scene.Label(item.face, label_png(item.code), (item.label, item.label), item.offset, item.cover)
    pos = pos if pos is not None else (-1.75, 0.0, scene.BELT_Z + item.size[2] / 2 + 0.002)
    return scene.Parcel(name, item.size, item.mass, pos, item.yaw, [lab], COLOURS[item.shape], item.friction,
                        item.shape, item.lumps)  # fmt: skip


# --- physics scene ------------------------------------------------------------------------------------------------


def _Rz(yaw):
    return np.array([[np.cos(yaw), -np.sin(yaw), 0], [np.sin(yaw), np.cos(yaw), 0], [0, 0, 1]])


def _quat(mat):
    q = np.zeros(4)
    mujoco.mju_mat2Quat(q, np.ascontiguousarray(mat, float).ravel())
    return q


def _label_mesh(item, half, radius=None, n=12):
    """Vertices (parcel frame), texcoords and faces of the label. On a tube's round side it wraps around the axis."""
    u, v, nrm = scene.face_frame(item.face).T
    s = item.label / 2
    a = np.linspace(-s, s, n + 1)
    verts, tex = [], []
    for j, bv in enumerate(a[::-1]):  # texture row 0 is the printed top (+v)
        for i, au in enumerate(a):
            pu, pv = au + item.offset[0], bv + item.offset[1]
            if radius is None or abs(nrm[0]) > 0.5:  # flat face or tube end cap
                p = nrm * (np.abs(nrm) @ half + 0.0004) + u * pu + v * pv
            else:  # round side: the coordinate across the axis becomes an arc
                axial, around = (u, v) if abs(u[0]) > 0.5 else (v, u)
                w_axial, w_around = (pu, pv) if abs(u[0]) > 0.5 else (pv, pu)
                phi = w_around / (radius + 0.0004)
                p = axial * w_axial + (radius + 0.0004) * (np.cos(phi) * nrm + np.sin(phi) * around)
            verts.append(p)
            tex.append((i / n, j / n))
    faces = []
    for j in range(n):
        for i in range(n):
            k = j * (n + 1) + i
            faces += [k, k + n + 1, k + n + 2, k, k + n + 2, k + 1]
    return np.array(verts), np.array(tex), faces


def _label_parts(item, half, radius=None, conform=None, n=12):
    """[(suffix, vertices in the parcel frame, texcoords or None, faces)] for the label and, if taped, the tape: opaque,
    over the lower rows of the print, 0.4 mm above the paper and 4 mm past each side. conform, if given, moves the
    flat label points onto a curved outline."""
    verts, tex, faces = _label_mesh(item, half, radius, n)
    if conform is not None:
        verts = conform(verts)
    parts = [("", verts, tex, faces)]
    k = int(round(item.cover * n))
    if k:
        R = scene.face_frame(item.face)
        grid = verts.reshape(n + 1, n + 1, 3)[n - k :] + R[:, 2] * 0.0004
        grid[:, 0] -= R[:, 0] * 0.004
        grid[:, -1] += R[:, 0] * 0.004
        w = n + 1
        quads = [(j * w + i, j * w + i + w, j * w + i + w + 1, j * w + i, j * w + i + w + 1, j * w + i + 1)
                 for j in range(k) for i in range(n)]  # fmt: skip
        parts.append(("_tape", grid.reshape(-1, 3), None, [f for q in quads for f in q]))
    return parts


def _label_material(spec, item, name):
    spec.add_texture(name=name, type=mujoco.mjtTexture.mjTEXTURE_2D, file=label_png(item.code))
    mat = spec.add_material(name=name, specular=0.1)
    mat.textures[mujoco.mjtTextureRole.mjTEXROLE_RGB] = name


TAPE = [0.62, 0.47, 0.25, 1]


def _add_label(spec, body, item, name, half, radius=None):
    """Label and tape as visual-only meshes fixed to a rigid parcel body."""
    _label_material(spec, item, name)
    visual = dict(contype=0, conaffinity=0, density=0, mass=0, group=1)
    for suffix, verts, tex, faces in _label_parts(item, half, radius):
        mesh = spec.add_mesh(name=name + suffix)
        mesh.uservert = verts.ravel()
        if tex is not None:
            mesh.usertexcoord = tex.ravel()
        mesh.userface = faces
        mesh.inertia = mujoco.mjtMeshInertia.mjMESH_INERTIA_SHELL
        look = dict(material=name) if tex is not None else dict(rgba=TAPE)
        body.add_geom(name=name + suffix, type=mujoco.mjtGeom.mjGEOM_MESH, meshname=name + suffix, **look, **visual)


RIM = 0.6  # |u| or |v| beyond which a filled mailer rounds off; inside it the top is a flat plateau
PINCH = 0.0


def _rim(a):
    """0 on the plateau, rising smoothly to 1 at the edge."""
    t = np.clip((np.abs(a) - RIM) / (1 - RIM), 0, 1)
    return t * t * (3 - 2 * t)


def _pillow(local, half, rng=None):
    """Filled poly mailer outline in the parcel frame: a flat top over the middle (where the contents fill it and
    the label goes), rounding off to 75 % of the height at the rim, sides pulled in 10 % towards the top and bottom,
    and with rng up to 2 mm random wrinkles that grow from zero on the plateau to full size at the rim. A wrinkle
    moves a surface node only along the normal of the face it lies on (shear jitter of interior nodes made sliver
    elements that turned inside out under load) and never the floor layer."""
    unit = np.clip(local / half, -1, 1)
    u, v, w = unit.T
    edge = np.maximum(_rim(u), _rim(v))
    dome = np.where(w > 0, 1 - 0.25 * edge, 1.0)
    pinch = 1 - PINCH * w**2
    out = np.stack([local[:, 0] * pinch, local[:, 1] * pinch, w * half[2] * dome], 1)
    if rng is not None:
        on_face = np.abs(unit) > 1 - 1e-6
        on_face[:, 2] &= w > 0
        # On each face, wrinkles grow towards that face's own edges; its middle stays smooth.
        near_edge = np.stack([np.maximum(*(_rim(unit[:, j]) for j in range(3) if j != k)) for k in range(3)], 1)
        out += rng.uniform(-0.002, 0.002, out.shape) * on_face * near_edge
    return out


def _bag(item, pos, pitch=0.04):
    """Soft bag as a child MjSpec: a 3D flex grid of point-mass nodes (item.mass shared equally) moved into the
    _pillow outline, held by soft equality constraints on every edge (time constant item.soft), so the outline is
    its rest shape and it slumps a little further under its own weight. Nodes lie about pitch m apart. The label is
    a skin on the nodes of its own face, shaped to the same outline."""
    half = np.array(item.size) / 2
    count = [max(3, int(round(s / pitch)) + 1) for s in item.size]
    spacing = [s / (c - 1) for s, c in zip(item.size, count, strict=True)]
    child = mujoco.MjSpec.from_string(
        f'<mujoco><worldbody><flexcomp name="bag" type="grid" dim="3" count="{" ".join(map(str, count))}" '
        f'spacing="{" ".join(f"{s:.5f}" for s in spacing)}" radius="0.003" mass="{item.mass:.6f}" '
        f'rgba="{" ".join(map(str, COLOURS["bag"]))}"><edge equality="true" solref="{item.soft:.4f} 1"/>'
        f'<contact condim="3" solref="0.004 1" friction="{item.friction:.3f} 0.005 0.0001" selfcollide="none"/>'
        "</flexcomp></worldbody></mujoco>"
    )
    nodes = [b for b in child.bodies if b.name.startswith("bag_")]
    local = np.array([b.pos for b in nodes])
    local -= (local.max(0) + local.min(0)) / 2
    seed = int.from_bytes(hashlib.sha256(repr((item.code, item.size, item.yaw)).encode()).digest()[:8], "little")
    shaped = _pillow(local, half, np.random.default_rng(seed))  # same item, same wrinkles in every process
    R = _Rz(item.yaw)
    for body, q in zip(nodes, shaped, strict=True):
        body.pos = np.asarray(pos) + R @ q
    n = scene.face_frame(item.face)[:, 2]
    # Label points lie 4 mm outside the outline: the 3 mm node radius plus 1 mm. The plateau under a label is flat;
    # a label placed near the rim bends over the rounded edge with the skin.
    conform = lambda v: _pillow(v - n * 0.0004, half) + n * 0.004  # noqa: E731
    parts = _label_parts(item, half, conform=conform)
    # A skin glued to the bag: every label point follows the boundary triangle of the flex under it (barycentric
    # weights on its three nodes), so the label stays the same height above the skin and creases where it creases.
    model = child.compile()
    adr, num = model.flex_shelldataadr[0], model.flex_shellnum[0]
    first = model.flex_vertadr[0]
    index = {b.name: k for k, b in enumerate(nodes)}
    node_of = np.array(
        [index[model.body(b).name] for b in model.flex_vertbodyid[first : first + model.flex_vertnum[0]]]
    )
    tris = node_of[model.flex_shell[adr : adr + 3 * num].reshape(num, 3)]
    tris = tris[(local[tris] @ n >= (local @ n).max() - 1e-6).all(1)]  # the boundary triangles of the label's face
    plane = scene.face_frame(item.face)[:, :2]
    _label_material(child, item, "label")
    for suffix, verts, tex, faces in parts:
        q, (ta, tb, tc) = verts @ plane, (shaped[tris[:, i]] @ plane for i in range(3))
        det = (tb[:, 0] - ta[:, 0]) * (tc[:, 1] - ta[:, 1]) - (tc[:, 0] - ta[:, 0]) * (tb[:, 1] - ta[:, 1])
        lb = (
            (q[:, None, 0] - ta[:, 0]) * (tc[:, 1] - ta[:, 1]) - (tc[:, 0] - ta[:, 0]) * (q[:, None, 1] - ta[:, 1])
        ) / det
        lc = (
            (tb[:, 0] - ta[:, 0]) * (q[:, None, 1] - ta[:, 1]) - (q[:, None, 0] - ta[:, 0]) * (tb[:, 1] - ta[:, 1])
        ) / det
        lam = np.stack([1 - lb - lc, lb, lc], 2)  # vertex x triangle x corner
        best = lam.min(2).argmax(1)  # the triangle that contains the point, or the nearest one past the rim
        weight = np.clip(lam[np.arange(len(q)), best], 0, None)
        weight /= weight.sum(1, keepdims=True)
        corner = tris[best]
        bones = sorted(set(corner[weight > 0]))
        skin = child.add_skin(name="label" + suffix)
        skin.vert = (np.asarray(pos) + verts @ R.T).ravel()
        if tex is not None:
            skin.texcoord = tex.ravel()
            skin.material = "label"
        else:
            skin.rgba = TAPE
        skin.face = faces
        skin.bodyname = [nodes[k].name for k in bones]
        skin.bindpos = np.concatenate([nodes[k].pos for k in bones])
        skin.bindquat = [1, 0, 0, 0] * len(bones)
        skin.vertid = [np.nonzero(((corner == k) & (weight > 0)).any(1))[0].tolist() for k in bones]
        skin.vertweight = [weight[(corner == k) & (weight > 0)].tolist() for k in bones]
        if not suffix:
            middle = len(q) // 2
            centre_node = int(corner[middle, weight[middle].argmax()])
    # The grader projects this site to tell this label's reads from a neighbour's.
    nodes[centre_node].add_site(name="label", pos=[0, 0, 0], size=[0.0005, 0, 0], group=3)
    return child


def add_parcel(spec, item, name, pos, pitch=0.04):
    """Put one parcel with its label into any MjSpec (the NERO station or the check below) at world pos, yaw
    item.yaw. Rigid shapes become body `name` with a free joint; a bag becomes flex `{name}_bag` with node bodies
    `{name}_bag_<k>`, its nodes about pitch m apart. Every label geom is `{name}_label`."""
    half = np.array(item.size) / 2
    if item.shape == "bag":
        frame = spec.worldbody.add_frame()
        spec.attach(_bag(item, pos, pitch), frame=frame, prefix=f"{name}_")
        return
    body = spec.worldbody.add_body(name=name, pos=list(pos), quat=_quat(_Rz(item.yaw)))
    body.add_freejoint(name=name)
    contact = dict(rgba=list(COLOURS[item.shape]), friction=[item.friction, 0.005, 0.0001], condim=4,
                   solref=[0.004, 1], solimp=[0.98, 0.995, 0.001, 0.5, 2])  # fmt: skip
    if item.shape == "tube":  # condim 6: a cardboard tube on a rubber belt has rolling resistance, ROLL m (assumed)
        contact.update(condim=6, friction=[item.friction, 0.005, ROLL])
        body.add_geom(name=name, type=mujoco.mjtGeom.mjGEOM_CYLINDER, size=[half[1], half[0]], zaxis=[1, 0, 0],
                      mass=item.mass, **contact)  # fmt: skip
    else:
        body.add_geom(name=name, type=mujoco.mjtGeom.mjGEOM_BOX, size=list(half), mass=item.mass, **contact)
    _add_label(spec, body, item, f"{name}_label", half, half[1] if item.shape == "tube" else None)


def build(items, xs):
    """Belt plate on a slider, fixed scan cameras and one parcel per item with its centre at belt x = xs[i]."""
    length = 2 * (max(xs) - min(xs)) + 8.0
    grey = 'contype="0" conaffinity="0" rgba=".12 .12 .13 1"'
    xml = f"""<mujoco><option timestep="{DT}" integrator="implicitfast" cone="elliptic" impratio="10"/>
      <visual><global offwidth="3840" offheight="2880"/><quality shadowsize="4096"/></visual>
      <worldbody>
        <light pos="0 0 3" dir="0 0 -1" directional="true" diffuse=".55 .55 .55" specular="0 0 0"/>
        <light pos="0 0 -2" dir="0 0 1" directional="true" diffuse=".45 .45 .45" specular="0 0 0" castshadow="false"/>
        <light pos="1.5 -1.5 2" dir="-1 1 -1" diffuse=".3 .3 .3" specular="0 0 0"/>
        <body name="belt"><joint name="belt" type="slide" axis="1 0 0"/>
          <geom name="belt" type="box" size="{length / 2} {BELT_HALF} 0.005" pos="{min(xs) + length / 2 - 2} 0 -0.005"
                mass="40" friction="{BELT_FRICTION} 0.005 0.0001" rgba="0 0 0 0"/>
        </body>
        <geom name="cover_in" type="box" size="4 {BELT_HALF} 0.004" pos="-4.16 0 -0.005" {grey}/>
        <geom name="cover_out" type="box" size="4 {BELT_HALF} 0.004" pos="4.16 0 -0.005" {grey}/>
        <geom name="floor" type="plane" size="6 2 .1" pos="0 0 -0.95" contype="0" conaffinity="0" rgba=".25 .25 .27 1"/>
      </worldbody>
      <actuator><velocity name="belt" joint="belt" kv="20000"/></actuator></mujoco>"""
    spec = mujoco.MjSpec.from_string(xml)
    for name, (pos, xy, fovy, _) in CAMERAS.items():
        spec.worldbody.add_camera(name=name, pos=[SCAN_X + pos[0], *pos[1:]], xyaxes=list(xy), fovy=fovy)
    for i, (it, x) in enumerate(zip(items, xs, strict=True)):
        add_parcel(spec, it, f"p{i}", (x, 0, it.size[2] / 2 + (0.003 if it.shape == "bag" else 0.002)))
    return spec.compile()


# --- run ----------------------------------------------------------------------------------------------------------


def _bodies(model, i):
    """Body ids of item i: its rigid body or the nodes of its flex."""
    names = [model.body(b).name for b in range(model.nbody)]
    if f"p{i}" in names:
        return [names.index(f"p{i}")]
    return [b for b, n in enumerate(names) if n.startswith(f"p{i}_")]


def _state(model, data, ids):
    """Mass-weighted centre and linear velocity, and the fastest node speed."""
    m = model.body_mass[ids]
    pos = (data.xipos[ids] * m[:, None]).sum(0) / m.sum()
    vel = np.zeros((len(ids), 6))
    for k, b in enumerate(ids):
        mujoco.mj_objectVelocity(model, data, mujoco.mjtObj.mjOBJ_BODY, b, vel[k], 0)
    return pos, (vel[:, 3:] * m[:, None]).sum(0) / m.sum()


def physics_checks(model, it, ids):
    """Compiled mass and inertia against the item spec."""
    mass = float(model.body_mass[ids].sum())
    out = dict(mass_kg=mass, mass_ok=bool(abs(mass - it.mass) <= 1e-6 * max(1.0, it.mass)))
    if len(ids) == 1:
        inertia = model.body_inertia[ids[0]]
        h = np.array(it.size) / 2
        if it.shape == "tube":
            r, ln = h[1], it.size[0]
            want = it.mass * np.array([r**2 / 2, (3 * r**2 + ln**2) / 12, (3 * r**2 + ln**2) / 12])
        else:
            want = it.mass / 3 * np.array([h[1] ** 2 + h[2] ** 2, h[0] ** 2 + h[2] ** 2, h[0] ** 2 + h[1] ** 2])
        triangle = all(inertia[k] <= inertia[(k + 1) % 3] + inertia[(k + 2) % 3] for k in range(3))
        out.update(inertia=inertia.tolist(), inertia_ok=bool(np.allclose(np.sort(inertia), np.sort(want), rtol=1e-6)
                                                             and triangle))  # fmt: skip
    else:  # flex: equal point masses on the nodes
        share = model.body_mass[ids]
        out.update(inertia=f"{len(ids)} flex nodes", inertia_ok=bool(np.allclose(share, share[0]) and share[0] > 0))
    return out


def _label_up(model, data, it, ids):
    """Where the label points now: up, down or side (world z of the label normal)."""
    R = data.xmat[ids[0]].reshape(3, 3) if len(ids) == 1 else _Rz(it.yaw)  # flex label keeps its initial frame
    z = float((R @ scene.face_frame(it.face)[:, 2])[2])
    return "up" if z > 0.7 else "down" if z < -0.7 else "side"


class Pace:
    """Hold simulated time to the wall clock (1x)."""

    def __init__(self):
        self.t0 = time.perf_counter()

    def __call__(self, t):
        ahead = t - (time.perf_counter() - self.t0)
        if ahead > 0.02:
            time.sleep(ahead)


def run_line(items, out, realtime=True):
    """One continuous mixed line: items in order on one belt, GAP between footprints, conveyed past the fixed scan
    cameras. Returns one report per item."""
    xs, front = [], -0.6
    for it in items:
        dx = abs(it.size[0] * np.cos(it.yaw)) + abs(it.size[1] * np.sin(it.yaw))
        xs.append(front - dx / 2)
        front -= dx + GAP
    model = build(items, xs)
    data = mujoco.MjData(model)
    out.mkdir(parents=True, exist_ok=True)
    renderer = {}
    ids = [_bodies(model, i) for i in range(len(items))]
    belt = model.joint("belt")
    reps = [dict(item=dataclasses.asdict(it), facing=it.facing, **physics_checks(model, it, ids[i]), frames={},
                 captures=[]) for i, it in enumerate(items)]  # fmt: skip
    mujoco.mj_forward(model, data)
    z0 = [_state(model, data, b)[0][2] for b in ids]
    settle = 2.0  # s with the belt still while the parcels drop 2 to 4 mm and settle
    t_end = settle + (SCAN_X - min(xs) + 0.6) / SPEED + 1.0
    pace = Pace() if realtime else None
    pen = np.zeros(len(items))
    owner = {b: i for i, bs in enumerate(ids) for b in bs}
    flex_owner = {
        f: int(mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_FLEX, f).split("_")[0][1:]) for f in range(model.nflex)
    }
    shots = [[-0.08, 0.0, 0.08] for _ in items]  # centre x relative to SCAN_X at which all cameras trigger
    step = 0
    while data.time < t_end:
        data.ctrl[0] = 0.0 if data.time < settle else SPEED * min(1.0, (data.time - settle) / 0.5)
        mujoco.mj_step(model, data)
        step += 1
        if pace:
            pace(data.time)
        if data.warning.number.any() or not np.isfinite(data.qpos).all():
            raise ValueError(f"solver warning at t={data.time:.3f}")
        for c in data.contact[: data.ncon]:
            if c.dist >= 0:
                continue
            for g, f in zip(c.geom, c.flex, strict=True):
                k = flex_owner.get(f) if f >= 0 else owner.get(model.geom_bodyid[g]) if g >= 0 else None
                if k is not None:
                    pen[k] = max(pen[k], -c.dist)
        if step % 10:
            continue
        for i, it in enumerate(items):
            pos, vel = _state(model, data, ids[i])
            r = reps[i]
            if "rest" not in r["frames"] and data.time >= settle - 0.005:
                r["settle"] = dict(z_drop_mm=float((z0[i] - pos[2]) * 1e3), speed_mm_s=float(np.linalg.norm(vel) * 1e3),
                                   height_mm=float((data.xpos[ids[i]][:, 2].max() - 0) * 1e3) if len(ids[i]) > 1
                                   else None)  # fmt: skip
                r["frames"]["rest"] = _snap(model, data, renderer, out, f"{i:02d}_rest", pos)
                r["rest_up"] = _label_up(model, data, it, ids[i])
                r["start"] = [float(data.qpos[belt.qposadr[0]]), float(pos[0])]
            if "slip" not in r and data.time > settle + 1.5:
                r["slip"] = dict(vx_mm_s=float(vel[0] * 1e3), belt_mm_s=float(data.qvel[belt.dofadr[0]] * 1e3),
                                 vy_mm_s=float(vel[1] * 1e3))  # fmt: skip
            if shots[i] and pos[0] >= SCAN_X + shots[i][0]:
                shots[i].pop(0)
                r["captures"].append(_capture(model, data, renderer, out, f"{i:02d}_scan{len(r['captures'])}", i))
                if len(r["captures"]) == 2:
                    r["frames"]["transit"] = _snap(model, data, renderer, out, f"{i:02d}_transit", pos)
                    r["transit_up"] = _label_up(model, data, it, ids[i])
    for i, it in enumerate(items):
        pos, _ = _state(model, data, ids[i])
        r = reps[i]
        r["conveyed_mm"] = float((pos[0] - r["start"][1]) * 1e3)
        r["belt_mm"] = float((data.qpos[belt.qposadr[0]] - r["start"][0]) * 1e3)
        r["final_y_mm"] = float(pos[1] * 1e3)
        r["max_penetration_mm"] = float(pen[i] * 1e3)
        r["read"] = sorted({t for c in r["captures"] for v in c["reads"].values() for t in v["texts"]})
        r["read_by"] = sorted({cam for c in r["captures"] for cam, v in c["reads"].items() if it.code in v["texts"]})
        r["fails"] = _fails(r, it)
        r["physics"] = not [f for f in r["fails"] if not f.startswith("label")]
        r["label"] = r["read"] == [it.code]
        r["pass"] = not r["fails"]
        r["why"] = "; ".join(r["fails"]) or "ok"
    for rr in renderer.values():
        rr.close()
    return reps


def _fails(r, it):
    out = []
    if not (r["mass_ok"] and r["inertia_ok"]):
        out.append("mass or inertia mismatch")
    if r["settle"]["speed_mm_s"] >= 5:
        out.append(f"not settled {r['settle']['speed_mm_s']:.0f} mm/s")
    if r["max_penetration_mm"] >= 3:
        out.append(f"penetration {r['max_penetration_mm']:.1f} mm")
    if "slip" not in r or abs(r["slip"]["vx_mm_s"] - r["slip"]["belt_mm_s"]) >= 0.05 * SPEED * 1e3:
        out.append("slips on the belt")
    if abs(r["conveyed_mm"] - r["belt_mm"]) >= 20:
        out.append(f"lags the belt by {r['belt_mm'] - r['conveyed_mm']:.0f} mm")
    if abs(r["final_y_mm"]) >= 1e3 * BELT_HALF - 60:
        out.append(f"drifted {r['final_y_mm']:.0f} mm across, off the belt")
    if len(r["captures"]) < 3:
        out.append("did not reach the scan station")
    if r["read"] != [it.code]:
        out.append(f"label {r.get('transit_up', '?')}: read {r['read'] or 'nothing'}")
    return out


def _render(model, data, renderer, cam, size):
    if size not in renderer:
        renderer[size] = mujoco.Renderer(model, size[1], size[0])
    r = renderer[size]
    r.update_scene(data, cam)
    return r.render()


def _snap(model, data, renderer, out, tag, at):
    cam = mujoco.MjvCamera()
    cam.lookat[:], cam.distance, cam.azimuth, cam.elevation = at, 0.75, 225.0, -35.0
    Image.fromarray(_render(model, data, renderer, cam, (640, 480))).save(out / f"{tag}.png")
    return f"{tag}.png"


def _project(model, data, cam, size, x):
    """Pixel (column, row) of world point x in a fixed camera."""
    c = model.camera(cam).id
    p = data.cam_xmat[c].reshape(3, 3).T @ (x - data.cam_xpos[c])
    f = size[1] / 2 / np.tan(np.radians(model.cam_fovy[c]) / 2)
    return np.array([size[0] / 2 + f * p[0] / -p[2], size[1] / 2 - f * p[1] / -p[2]])


def _capture(model, data, renderer, out, tag, i):
    """Trigger every fixed scan camera at once and decode each frame. A code counts for item i only if its centre is
    nearer to item i's projected label than to any other label in view (the grader's truth, never a controller's).
    Keep the frames that saw a code and the top one."""
    reads = {}
    # label centres: rigid label geoms and the site on a bag's label skin, keyed by their name "p<i>_label"
    labels_ = [
        (model.geom(g).name, data.geom_xpos[g]) for g in range(model.ngeom) if model.geom(g).name.endswith("_label")
    ]
    labels_ += [
        (model.site(k).name, data.site_xpos[k]) for k in range(model.nsite) if model.site(k).name.endswith("_label")
    ]
    for cam, (*_, size) in CAMERAS.items():
        rgb = _render(model, data, renderer, cam, size)
        read = decoder.decode(rgb, tag, cam)
        own = []
        for code in read["codes"]:
            centre = np.mean(code["corners"], 0)
            near = min(labels_, key=lambda lab: np.linalg.norm(_project(model, data, cam, size, lab[1]) - centre))
            if near[0] == f"p{i}_label":
                own.append(code)
        read["codes"], read["texts"] = own, sorted({c["text"] for c in own})
        reads[cam] = dict(status=read["status"], texts=read["texts"], corners=[c["corners"] for c in read["codes"]])
        if read["codes"] or cam == "top":
            Image.fromarray(rgb).save(out / f"{tag}_{cam}.png")
            reads[cam]["frame"] = f"{tag}_{cam}.png"
    return dict(t=float(data.time), reads=reads)


# --- batches, review ----------------------------------------------------------------------------------------------


def batches(per, seed=20261218):
    """per items of every class, shuffled into mixed lines of 12."""
    rng = np.random.default_rng(seed)
    pool = [draw(rng, s, z) for s in SHAPES for z in SIZES for _ in range(per)]
    pool = [pool[k] for k in rng.permutation(len(pool))]
    return [pool[k : k + 12] for k in range(0, len(pool), 12)]


def validate(per, realtime):
    lines = batches(per)
    cmd = [sys.executable, __file__, "line", str(per)] + ([] if realtime else ["--fast"])
    env = os.environ | {"PYTHONPATH": str(HERE.parent)}
    with ThreadPoolExecutor(len(lines)) as pool:
        run = lambda k: subprocess.run([*cmd, str(k)], capture_output=True, text=True, cwd=HERE.parent, env=env)  # noqa: E731
        done = list(pool.map(run, range(len(lines))))
    reps = []
    for k, d in enumerate(done):
        if d.returncode:
            raise RuntimeError(f"line {k} failed:\n{d.stderr[-3000:]}")
        reps += json.loads((OUT / f"line{k}" / "report.json").read_text())
    table = {}
    for r in reps:
        row = table.setdefault(f"{r['item']['shape']}_{r['item']['size_class']}", dict(n=0, physics=0, label=0, all=0))
        row["n"] += 1
        row["physics"] += r["physics"]
        row["label"] += r["label"]
        row["all"] += r["pass"]
    (OUT / "validate.json").write_text(json.dumps(dict(realtime=realtime, per=per, table=table, runs=reps), indent=1))
    for key, row in table.items():
        print(f"{key:7s} n={row['n']} physics={row['physics']} label={row['label']} both={row['all']}")
    print("\n".join(f"{r['item']['shape']}_{r['item']['size_class']}: {r['why']}" for r in reps if not r["pass"]))
    return table


def review(src=OUT / "validate.json"):
    """One row per class: settled at rest, in transit at the scan station, and the scan camera frame that read the
    code (cropped to it) with the reading. Each row lists the class pass counts and every failure."""
    runs = json.loads(src.read_text())["runs"]
    w, h, text_w = 320, 240, 360
    sheet = Image.new("RGB", (text_w + 3 * w, (h + 4) * 12 + 30), "white")
    d = ImageDraw.Draw(sheet)
    for i, head in enumerate(
        ("class / result", "settled at rest", "in transit at the scanners", "scan camera, decoded")
    ):
        d.text((8 + (0 if i == 0 else text_w + (i - 1) * w), 8), head, fill="black")
    for row, (shape, size) in enumerate((s_, z) for s_ in SHAPES for z in SIZES):
        mine = [r for r in runs if (r["item"]["shape"], r["item"]["size_class"]) == (shape, size)]
        shown = next((r for r in mine if r["pass"]), mine[0])
        it = shown["item"]
        y = 30 + row * (h + 4)
        slip = shown["slip"]["vx_mm_s"] - shown["slip"]["belt_mm_s"] if "slip" in shown else float("nan")
        lines = [
            f"{shape} {size}: physics {sum(r['physics'] for r in mine)}/{len(mine)}, label "
            f"{sum(r['label'] for r in mine)}/{len(mine)}",
            f"{'x'.join(f'{v * 1000:.0f}' for v in it['size'])} mm, {it['mass']:.2f} kg, mu {it['friction']:.2f}"
            + (f", edge tc {it['soft']:.3f} s" if shape == "bag" else ""),
            f"yaw {np.degrees(it['yaw']):.0f} deg, QR {it['face']} -> {shown.get('transit_up')}, {it['spot']}, "
            f"tape {it['cover']:.0%}",
            f"slip {slip:+.1f} mm/s, pen {shown['max_penetration_mm']:.2f} mm, read by {shown['read_by'] or '-'}",
        ]
        lines += [f"{'PASS' if r['pass'] else 'FAIL'} {r['why']}"[:58] for r in mine]
        d.text((8, y + 4), "\n".join(lines), fill="black" if all(r["pass"] for r in mine) else (170, 0, 0))
        folder = OUT / shown["line"]
        for col, key in enumerate(("rest", "transit")):
            img = Image.open(folder / shown["frames"][key]).convert("RGB")
            img.thumbnail((w - 2, h - 2))
            sheet.paste(img, (text_w + col * w, y))
        hit = next(((cam, v) for c in shown["captures"] for cam, v in c["reads"].items() if v["texts"]), None)
        if hit is None:
            img = Image.open(folder / shown["captures"][1]["reads"]["top"]["frame"]).convert("RGB")
            note, colour = "no camera read a code (top view)", (170, 0, 0)
        else:
            cam, v = hit
            img = Image.open(folder / v["frame"]).convert("RGB")
            q = np.array(v["corners"][0])
            (x0, y0), (x1, y1) = q.min(0), q.max(0)
            pad = max(x1 - x0, y1 - y0) * 0.8
            img = img.crop((int(x0 - pad), int(y0 - pad), int(x1 + pad), int(y1 + pad)))
            note, colour = f"{cam}: {v['texts']}", (0, 120, 0)
        img.thumbnail((w - 2, h - 20))
        sheet.paste(img, (text_w + 2 * w, y))
        d.text((text_w + 2 * w + 4, y + h - 16), note, fill=colour)
    sheet.save(OUT / "review.png")
    print(OUT / "review.png")


def overview(seed=7):
    """Every class settled on the belt, one tile each."""
    rng = np.random.default_rng(seed)
    tiles = []
    for it in [draw(rng, s, z) for s in SHAPES for z in SIZES]:
        model = build([it], [0.0])
        data = mujoco.MjData(model)
        for _ in range(1500):
            mujoco.mj_step(model, data)
        renderer = {}
        cam = mujoco.MjvCamera()
        cam.lookat[:], cam.distance, cam.azimuth, cam.elevation = (
            _state(model, data, _bodies(model, 0))[0],
            0.75,
            225,
            -35,
        )
        img = Image.fromarray(_render(model, data, renderer, cam, (480, 360)))
        for rr in renderer.values():
            rr.close()
        ImageDraw.Draw(img).text(
            (8, 8), f"{it.shape} {it.size_class}  {'x'.join(f'{s * 1000:.0f}' for s in it.size)} mm  {it.mass:.2f} kg\n"
            f"QR {it.face} ({it.facing}) {it.spot}  tape {it.cover:.0%}", fill="white")  # fmt: skip
        tiles.append(img)
    sheet = Image.new("RGB", (480 * 3, 360 * 4), "white")
    for i, t in enumerate(tiles):
        sheet.paste(t, ((i % 3) * 480, (i // 3) * 360))
    OUT.mkdir(parents=True, exist_ok=True)
    sheet.save(OUT / "overview.png")
    print(OUT / "overview.png")


if __name__ == "__main__":
    argv = sys.argv[1:]
    flag = {a: argv[i + 1] for i, a in enumerate(argv) if a.startswith("--") and i + 1 < len(argv)}
    realtime = "--fast" not in argv
    if argv[0] == "line":  # one mixed line by index; report.json in out/parcel_mix/line<k>
        k = int(argv[2])
        folder = OUT / f"line{k}"
        reps = run_line(batches(int(argv[1]))[k], folder, realtime)
        for r in reps:
            r["line"] = folder.name
        (folder / "report.json").write_text(json.dumps(reps, indent=1))
    elif argv[0] == "validate":
        validate(int(flag.get("--per", 2)), realtime)
    elif argv[0] == "review":
        review()
    elif argv[0] == "overview":
        overview()
