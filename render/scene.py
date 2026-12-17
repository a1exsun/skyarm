"""Offline Blender re-render of a SkyArm render bundle. Runs inside Blender, headless, with factory settings.

  BLENDER -b --factory-startup -noaudio --python-exit-code 1 --python render/scene.py -- \
      --bundle render/out/bundle/flip_300 --out render/out/shots --shot handover [options]

Poses, compiled meshes, label textures and belt travel come from the bundle only; nothing here starts physics,
reads sim/ or changes Blender's user preferences (they are never saved). Bodies are driven per frame from the
recorded trajectory at t = t0 + n * speed / fps, interpolated between physics steps; motion is never edited.
Every frame is overlaid with: offline re-render of a simulation, scripted control, not Skydive, not a score, sim time
and playback speed, and any contact deeper than 2 mm in that step (shown as recorded, never corrected).
"""

import argparse
import json
import math
import sys
import time
from pathlib import Path

import bpy
import numpy as np
from mathutils import Vector

sys.path.insert(0, str(Path(__file__).resolve().parent))
import bundle as rb  # noqa: E402

GROUPS = (0, 1, 2)  # MuJoCo's default visible geom groups; group 3 holds the arms' collision capsules
PLANE, SPHERE, CAPSULE, ELLIPSOID, CYLINDER, BOX, MESH = 0, 2, 3, 4, 5, 6, 7
DEVICES = ("OPTIX", "CUDA", "HIP", "METAL", "ONEAPI")  # tried in this order by --device auto

# Sim-time windows come from events.jsonl of flip_300 (0012087): decode 14.564 s, grip 24.212 s, pitch_down
# 30.564 s, regrasp 38.528 s, place 60.290 s. Camera paths are world points in metres; `track` blends the
# fixed `aim` point (1 - track) with the smoothed parcel centre (track), so the moving subject stays in frame.
SHOTS = {
    "establish": {"t0": 0.0, "t1": 7.4, "speed": 1.0, "caption": "来件上线", "lens": 33, "top_clock": True,
                  "fstop": 5.6,
                  "p0": (2.5, 3.55, 2.65), "p1": (2.2, 3.25, 2.4), "aim": (-0.25, 0.42, 0.68), "track": 0.1},
    "pick": {"t0": 7.2, "t1": 12.6, "speed": 1.0, "caption": "左臂负压吸取", "lens": 45, "fstop": 5.6,
             "p0": (1.35, -1.55, 1.65), "p1": (1.15, -1.4, 1.55), "track": 1.0},
    "scan": {"t0": 12.6, "t1": 15.6, "speed": 0.5, "caption": "底部扫码", "lens": 40, "fstop": 4.0,
             "p0": (0.45, -0.6, 0.98), "p1": (0.3, -0.5, 0.95), "track": 1.0},
    "scan_pov": {"t0": 14.3, "t1": 14.9, "speed": 0.25, "caption": "底扫视角",
                 "record": "scan_bottom"},
    "handover": {"t0": 18.0, "t1": 25.6, "speed": 0.5, "caption": "双臂交接", "lens": 50, "fstop": 5.6,
                 "p0": (0.1, -1.3, 1.4), "p1": (0.25, -1.2, 1.32), "track": 1.0},
    "flip": {"t0": 26.5, "t1": 39.0, "speed": 1.0, "caption": "翻面", "lens": 45, "fstop": 5.6,
             "p0": (1.95, -1.25, 1.65), "p1": (1.75, -1.5, 1.55), "track": 1.0},
    "place": {"t0": 44.5, "t1": 64.5, "speed": 1.0, "caption": "出料", "lens": 38, "fstop": 5.6,
              "p0": (1.4, -1.6, 2.0), "p1": (0.7, -1.5, 1.8), "aim": (-0.6, 0.6, 0.8), "track": 0.7},
    "full": {"t0": 0.0, "t1": 64.516, "speed": 1.0, "caption": "整段", "lens": 26, "fstop": 8.0,
             "p0": (2.7, -2.5, 2.3), "p1": (2.7, -2.5, 2.3), "aim": (-0.4, 0.3, 0.9), "track": 0.4},
}  # fmt: skip
REEL = ("establish", "pick", "scan", "scan_pov", "handover", "flip", "place")


# ---- primitive meshes (numpy, in the geom frame) ---------------------------------------------------------------------
def outward(v, f):
    """Wind each face of a convex primitive so its normal points away from the centre."""
    c = v.mean(0)
    out = []
    for face in f:
        p = v[list(face)]
        n = np.cross(p[1] - p[0], p[2] - p[0])
        out.append(tuple(face) if np.dot(n, p.mean(0) - c) >= 0 else tuple(reversed(face)))
    return v, out


def box(sx, sy, sz):
    v = rb.box_corners((sx, sy, sz))  # index = 4*ix + 2*iy + iz
    return outward(v, [(0, 2, 3, 1), (4, 5, 7, 6), (0, 1, 5, 4), (2, 6, 7, 3), (0, 4, 6, 2), (1, 3, 7, 5)])


def sphere(r, n=24, half=0.0, scale=(1, 1, 1)):
    """UV sphere; `half` > 0 pulls the two hemispheres apart into a capsule of half-length `half`."""
    th = np.linspace(0, np.pi, n + 1)[1:-1]
    ph = np.linspace(0, 2 * np.pi, 2 * n, endpoint=False)
    st, ct = np.sin(th)[:, None], np.cos(th)[:, None]
    ring = np.stack([st * np.cos(ph), st * np.sin(ph), ct + 0 * ph])
    v = np.concatenate([[[0, 0, 1]], ring.reshape(3, -1).T, [[0, 0, -1]]]) * r
    v[:, 2] += np.where(v[:, 2] >= 0, half, -half)
    v *= scale
    m, last = 2 * n, len(v) - 1
    f = [(0, 1 + j, 1 + (j + 1) % m) for j in range(m)]
    for i in range(len(th) - 1):
        a, b = 1 + i * m, 1 + (i + 1) * m
        f += [(a + j, b + j, b + (j + 1) % m, a + (j + 1) % m) for j in range(m)]
    a = 1 + (len(th) - 1) * m
    f += [(a + j, last, a + (j + 1) % m) for j in range(m)]
    return outward(v, f)


def cylinder(r, h, n=48):
    ph = np.linspace(0, 2 * np.pi, n, endpoint=False)
    c = np.stack([r * np.cos(ph), r * np.sin(ph)], 1)
    v = np.concatenate([np.c_[c, np.full(n, -h)], np.c_[c, np.full(n, h)]])
    f = [(j, (j + 1) % n, n + (j + 1) % n, n + j) for j in range(n)]
    f += [tuple(range(n - 1, -1, -1)), tuple(range(n, 2 * n))]
    return outward(v, f)


def compiled_mesh(st, g):
    """MuJoCo's compiled mesh for geom g, with duplicate vertices merged (positions unchanged) for smooth shading."""
    k = st["geom_dataid"][g]
    va, vn, fa, fn = (int(st[x][k]) for x in ("mesh_vertadr", "mesh_vertnum", "mesh_faceadr", "mesh_facenum"))
    uniq, inv = np.unique(st["mesh_vert"][va : va + vn], axis=0, return_inverse=True)
    return uniq.astype(np.float64), inv.reshape(-1)[st["mesh_face"][fa : fa + fn]]


def geom_shape(st, g, floor_half):
    t, s = int(st["geom_type"][g]), st["geom_size"][g]
    if t == BOX:
        return box(*s)
    if t == PLANE:
        h = floor_half or (s[0] or 50.0)
        return np.array([[-h, -h, 0], [h, -h, 0], [h, h, 0], [-h, h, 0.0]]), [(0, 1, 2, 3)]
    if t == SPHERE:
        return sphere(s[0], 12 if s[0] < 0.01 else 24)
    if t == ELLIPSOID:
        return sphere(1.0, 24, scale=s)
    if t == CAPSULE:
        return sphere(s[0], 16, half=s[1])
    if t == CYLINDER:
        return cylinder(s[0], s[1])
    if t == MESH:
        return compiled_mesh(st, g)
    raise ValueError(f"geom {g}: unsupported type {t}")


def new_mesh(name, v, f, uv_half=None, smooth=False, mirror=False):
    me = bpy.data.meshes.new(name)
    me.from_pydata(np.asarray(v, np.float64).tolist(), [], [tuple(int(i) for i in x) for x in f])
    me.validate()
    if uv_half is not None:
        # Label convention (telemetry/README.md): image columns along local +x, row 0 on the local +y side.
        co = np.array([me.vertices[li.vertex_index].co[:] for li in me.loops])
        uv = np.c_[(co[:, 0] + uv_half[0]) / (2 * uv_half[0]), (co[:, 1] + uv_half[1]) / (2 * uv_half[1])]
        if mirror:  # calibration negative only: a mirrored label that the orientation check must reject
            uv[:, 0] = 1 - uv[:, 0]
        me.uv_layers.new(name="UVMap").data.foreach_set("uv", uv.ravel())
    if smooth:
        me.shade_smooth()
        if hasattr(me, "set_sharp_from_angle"):
            me.set_sharp_from_angle(angle=math.radians(35))
    return me


# ---- materials ------------------------------------------------------------------------------------------------------
class Nodes:
    """Thin helper over a material's node tree; a wrong socket name fails loudly with the available names."""

    def __init__(self, name):
        self.mat = bpy.data.materials.new(name)
        if getattr(self.mat, "node_tree", None) is None:
            self.mat.use_nodes = True
        self.t = self.mat.node_tree
        self.t.nodes.clear()
        self.out = self.new("ShaderNodeOutputMaterial")

    def new(self, kind, inputs=None, **attrs):
        n = self.t.nodes.new(kind)
        for k, v in attrs.items():
            setattr(n, k, v)
        for k, v in (inputs or {}).items():
            self.socket(n.inputs, k).default_value = v
        return n

    @staticmethod
    def socket(sockets, key):
        if isinstance(key, int):
            return sockets[key]
        for s in sockets:
            if s.name == key or s.identifier == key:
                return s
        raise KeyError(f"no socket {key!r}; have {[s.name for s in sockets]}")

    def link(self, a, b, out=0, inp=0):
        self.t.links.new(self.socket(a.outputs, out), self.socket(b.inputs, inp))

    def math(self, op, a, b=None, **kw):
        n = self.new("ShaderNodeMath", operation=op, **kw)
        for i, x in enumerate((a, b)):
            if x is None:
                continue
            if isinstance(x, (int, float)):
                n.inputs[i].default_value = x
            else:
                self.t.links.new(x, n.inputs[i])
        return n.outputs[0]

    def bsdf(self, color, rough, metal=0.0, coat=0.0, **extra):
        inputs = {"Base Color": (*color, 1.0), "Roughness": rough, "Metallic": metal, "Coat Weight": coat}
        return self.new("ShaderNodeBsdfPrincipled", inputs={**inputs, **extra})

    def finish(self, shader, bevel=0.0):
        if bevel:
            b = self.new("ShaderNodeBevel", inputs={"Radius": bevel})
            for s in self.t.nodes:
                if s.bl_idname == "ShaderNodeBsdfPrincipled" and not s.inputs["Normal"].is_linked:
                    self.t.links.new(b.outputs[0], s.inputs["Normal"])
        self.link(shader, self.out, 0, "Surface")
        return self.mat

    def coord(self, kind="Object"):
        return self.socket(self.new("ShaderNodeTexCoord").outputs, kind)

    def noise(self, vec, scale, detail=6.0, rough=0.6):
        n = self.new("ShaderNodeTexNoise", inputs={"Scale": scale, "Detail": detail, "Roughness": rough})
        self.t.links.new(vec, n.inputs["Vector"])
        return n.outputs["Fac"]

    def ramp(self, fac, c0, c1, p0=0.0, p1=1.0):
        n = self.new("ShaderNodeValToRGB")
        e = n.color_ramp.elements
        e[0].position, e[0].color, e[1].position, e[1].color = p0, (*c0, 1), p1, (*c1, 1)
        self.t.links.new(fac, n.inputs["Fac"])
        return n.outputs["Color"]

    def bump(self, height, strength, distance, bsdf):
        b = self.new("ShaderNodeBump", inputs={"Strength": strength, "Distance": distance})
        self.t.links.new(height, b.inputs["Height"])
        self.t.links.new(b.outputs["Normal"], bsdf.inputs["Normal"])


def mat_paint(name, color, rough, metal=0.0, coat=0.0, var=0.08, bevel=0.0, **extra):
    """Painted, anodised or plastic surface with a little roughness variation so highlights are not uniform."""
    nt = Nodes(name)
    b = nt.bsdf(color, rough, metal, coat, **extra)
    r = nt.ramp(nt.noise(nt.coord(), 30.0, 4.0), (rough - var,) * 3, (rough + var,) * 3)
    nt.link(_bw(nt, r), b, 0, "Roughness")
    return nt.finish(b, bevel)


def _bw(nt, color):
    n = nt.new("ShaderNodeRGBToBW")
    nt.t.links.new(color, n.inputs[0])
    return n


def mat_cardboard(name, tape=True):
    """Kraft corrugated board: fibre colour noise, C-flute washboard (8 mm pitch), rounded edges, packing tape."""
    nt = Nodes(name)
    obj = nt.coord()
    kraft = nt.bsdf((0.5, 0.33, 0.18), 0.82, **{"Sheen Weight": 0.15})
    col = nt.ramp(nt.noise(obj, 55.0, 8.0, 0.7), (0.19, 0.115, 0.04), (0.31, 0.2, 0.075), 0.3, 0.7)
    blot = nt.ramp(nt.noise(obj, 4.0, 3.0), (0.85, 0.85, 0.85), (1.05, 1.05, 1.05))
    mix = nt.new("ShaderNodeMix", data_type="RGBA", blend_type="MULTIPLY", inputs={"Factor_Float": 1.0})
    nt.t.links.new(col, nt.socket(mix.inputs, "A_Color"))
    nt.t.links.new(blot, nt.socket(mix.inputs, "B_Color"))
    nt.t.links.new(nt.socket(mix.outputs, "Result_Color"), kraft.inputs["Base Color"])
    wave = nt.new("ShaderNodeTexWave", wave_type="BANDS", bands_direction="X", inputs={"Scale": 39.3})
    nt.t.links.new(obj, wave.inputs["Vector"])
    nt.bump(wave.outputs["Fac"], 0.06, 0.0004, kraft)
    shader = kraft
    if tape:
        tp = nt.bsdf((0.24, 0.13, 0.05), 0.14, coat=0.6, **{"Coat Roughness": 0.08})
        nt.bump(nt.noise(obj, 160.0, 2.0), 0.05, 0.0002, tp)
        xyz = nt.new("ShaderNodeSeparateXYZ")
        nt.t.links.new(obj, xyz.inputs[0])
        nrm = nt.new("ShaderNodeVectorTransform", vector_type="NORMAL", convert_from="WORLD", convert_to="OBJECT")
        nt.t.links.new(nt.socket(nt.new("ShaderNodeNewGeometry").outputs, "Normal"), nrm.inputs[0])
        n_xyz = nt.new("ShaderNodeSeparateXYZ")
        nt.t.links.new(nrm.outputs[0], n_xyz.inputs[0])
        band = nt.math("LESS_THAN", nt.math("ABSOLUTE", xyz.outputs["Y"]), 0.024)
        top = nt.math("GREATER_THAN", n_xyz.outputs["Z"], 0.5)
        ends = nt.math(
            "MULTIPLY",
            nt.math("GREATER_THAN", nt.math("ABSOLUTE", n_xyz.outputs["X"]), 0.5),
            nt.math("GREATER_THAN", xyz.outputs["Z"], -0.005),
        )
        mask = nt.math("MULTIPLY", band, nt.math("MINIMUM", nt.math("ADD", top, ends), 1.0))
        m = nt.new("ShaderNodeMixShader")
        nt.t.links.new(mask, m.inputs[0])
        nt.link(kraft, m, 0, 1)
        nt.link(tp, m, 0, 2)
        shader = m
    return nt.finish(shader, bevel=0.003)


def mat_label(name, image):
    """Shipping label paper; the recorded texture is sampled through the UVs built by new_mesh (no flips)."""
    nt = Nodes(name)
    tex = nt.new("ShaderNodeTexImage", image=image, interpolation="Linear", extension="CLIP")
    nt.t.links.new(nt.coord("UV"), tex.inputs["Vector"])
    b = nt.bsdf((1, 1, 1), 0.45, **{"Specular IOR Level": 0.4})
    nt.link(tex, b, "Color", "Base Color")
    nt.bump(nt.noise(nt.coord(), 300.0, 3.0), 0.03, 0.0001, b)
    return nt.finish(b)


LANES = {
    "A": (0.02, 0.34, 0.27),
    "B": (0.055, 0.19, 0.47),
    "C": (0.72, 0.29, 0.035),
    "D": (0.24, 0.11, 0.4),
    "Q": (0.61, 0.05, 0.035),
}


def mat_belt(name):
    """Rubber belt whose pattern is shifted by the recorded belt travel each frame (input set in `pose`)."""
    nt = Nodes(name)
    shift = nt.new("ShaderNodeVectorMath", operation="ADD")
    nt.t.links.new(nt.coord(), shift.inputs[0])
    b = nt.bsdf((0.022, 0.022, 0.024), 0.78, **{"Sheen Weight": 0.025})
    ribs = nt.new("ShaderNodeTexWave", wave_type="BANDS", bands_direction="X", inputs={"Scale": 58.0})
    nt.t.links.new(shift.outputs[0], ribs.inputs["Vector"])
    x = nt.new("ShaderNodeSeparateXYZ")
    nt.t.links.new(shift.outputs[0], x.inputs[0])
    seam = nt.math("LESS_THAN", nt.math("FLOORED_MODULO", x.outputs["X"], 0.75), 0.012)
    lane = LANES.get(name.split("_")[-1], (0.32, 0.37, 0.4))
    tick = nt.math("LESS_THAN", nt.math("FLOORED_MODULO", x.outputs["X"], 0.15), 0.022)
    edge = nt.math("LESS_THAN", nt.math("ABSOLUTE", x.outputs["Y"]), 0.013)
    marks = nt.math("MAXIMUM", seam, nt.math("MULTIPLY", tick, edge))
    fac = nt.math("ADD", marks, nt.math("MULTIPLY", ribs.outputs["Fac"], 0.16))
    nt.t.links.new(nt.ramp(fac, (0.012, 0.017, 0.024), lane), b.inputs["Base Color"])
    h = nt.math("ADD", nt.math("MULTIPLY", ribs.outputs["Fac"], 0.6), nt.noise(shift.outputs[0], 90.0, 4.0))
    nt.bump(h, 0.12, 0.0006, b)
    mat = nt.finish(b, bevel=0.002)
    mat["shift_node"] = shift.name
    return mat


def mat_floor(name, cell=((-2.5, 1.7), (-1.4, 1.7))):
    """Epoxy floor with worn gloss and a yellow safety line around the cell."""
    nt = Nodes(name)
    obj = nt.coord()
    b = nt.bsdf((0.12, 0.125, 0.13), 0.3, coat=0.25)
    nt.t.links.new(nt.ramp(nt.noise(obj, 1.6, 5.0), (0.09, 0.095, 0.1), (0.15, 0.155, 0.16)), b.inputs["Base Color"])
    rough = _bw(nt, nt.ramp(nt.noise(obj, 3.0, 8.0, 0.7), (0.18,) * 3, (0.55,) * 3, 0.35, 0.75))
    nt.link(rough, b, 0, "Roughness")
    xyz = nt.new("ShaderNodeSeparateXYZ")
    nt.t.links.new(obj, xyz.inputs[0])
    (x0, x1), (y0, y1) = cell
    dx = nt.math("SUBTRACT", nt.math("ABSOLUTE", nt.math("SUBTRACT", xyz.outputs["X"], (x0 + x1) / 2)), (x1 - x0) / 2)
    dy = nt.math("SUBTRACT", nt.math("ABSOLUTE", nt.math("SUBTRACT", xyz.outputs["Y"], (y0 + y1) / 2)), (y1 - y0) / 2)
    line = nt.math("LESS_THAN", nt.math("ABSOLUTE", nt.math("ADD", nt.math("MAXIMUM", dx, dy), 0.05)), 0.05)
    paint = nt.bsdf((0.75, 0.45, 0.01), 0.45)
    m = nt.new("ShaderNodeMixShader")
    nt.t.links.new(line, m.inputs[0])
    nt.link(b, m, 0, 1)
    nt.link(paint, m, 0, 2)
    return nt.finish(m)


def mat_wall(name):
    nt = Nodes(name)
    b = nt.bsdf((0.2, 0.22, 0.24), 0.55, 0.2)
    ribs = nt.new("ShaderNodeTexWave", wave_type="BANDS", bands_direction="X", inputs={"Scale": 1.6})
    nt.t.links.new(nt.coord(), ribs.inputs["Vector"])
    nt.bump(ribs.outputs["Fac"], 0.3, 0.01, b)
    return nt.finish(b)


def mat_emit(name, color, strength):
    nt = Nodes(name)
    return nt.finish(nt.new("ShaderNodeEmission", inputs={"Color": (*color, 1), "Strength": strength}))


def mat_flat(name, color, image=None):
    """Shadeless flat colour or texture (calibration looks): bytes depend only on geometry, not lighting.
    Back faces are see-through, as with MuJoCo's face culling, so a camera inside a geom sees what MuJoCo sees."""
    nt = Nodes(name)
    e = nt.new("ShaderNodeEmission", inputs={"Color": (*color, 1), "Strength": 1.0})
    if image is not None:
        tex = nt.new("ShaderNodeTexImage", image=image, interpolation="Linear", extension="CLIP")
        nt.t.links.new(nt.coord("UV"), tex.inputs["Vector"])
        nt.link(tex, e, "Color", "Color")
    m = nt.new("ShaderNodeMixShader")
    nt.t.links.new(nt.socket(nt.new("ShaderNodeNewGeometry").outputs, "Backfacing"), m.inputs[0])
    nt.link(e, m, 0, 1)
    nt.link(nt.new("ShaderNodeBsdfTransparent"), m, 0, 2)
    return nt.finish(m)


def srgb_to_linear(c):
    c = np.asarray(c, np.float64)
    return np.where(c <= 0.04045, c / 12.92, ((c + 0.055) / 1.055) ** 2.4)


def id_palette(n):
    """n distinct sRGB byte colours on a 6-level grid (black is reserved for background) and their linear values."""
    lv = np.arange(6) * 51
    grid = np.array([(r, g, b) for r in lv for g in lv for b in lv])[1:]
    if n > len(grid):
        raise ValueError(f"{n} ids exceed the palette")
    return grid[:n], srgb_to_linear(grid[:n] / 255.0)


def texture_key(st, g):
    idx = int(st["mat_texid"][st["geom_matid"][g], 1])
    if idx < 0:
        raise ValueError(f"missing RGB texture for geom {g}")
    return str(st["tex_name"][idx])


def material_for(st, g, look, image, cache):
    """Material for geom g in a look: full (product film), grey (clay grey box), flat or id (calibration)."""
    gname, mid = str(st["geom_name"][g]), int(st["geom_matid"][g])
    mname = str(st["mat_name"][mid]) if mid >= 0 else ""
    rgba = st["mat_rgba"][mid] if mid >= 0 else st["geom_rgba"][g]
    if look == "id":
        return mat_flat(f"id{g}", id_palette(len(st["geom_type"]))[1][g])
    is_label = mid >= 0 and st["mat_texid"][mid].max() >= 0
    belt = g in set(int(x) for x in st["belt_geom"])
    if is_label:
        if look == "flat":
            return cache.setdefault(("label_flat", image.name), mat_flat("label_flat", (1, 1, 1), image))
        return cache.setdefault(("label", look, image.name), mat_label("label", image))
    if look == "flat":
        return cache.setdefault(("flat", tuple(rgba[:3])), mat_flat("flat", srgb_to_linear(rgba[:3])))
    if belt:
        return mat_belt(f"belt:{gname}")  # one per belt: each has its own recorded travel
    parcel = gname + "_label0" in st["geom_name"]
    if look == "grey":
        if parcel:
            return cache.setdefault("clay_p", mat_paint("clay_p", (0.55, 0.42, 0.28), 0.6, var=0.0))
        return cache.setdefault("clay", mat_paint("clay", (0.55, 0.55, 0.55), 0.55, var=0.0))
    key = "p" if parcel else (mname.split("/")[-1] if mname else gname)
    table = {
        "linkgray": lambda: mat_paint("ur_link", (0.52, 0.54, 0.56), 0.32, coat=0.15),
        "urblue": lambda: mat_paint("ur_blue", (0.06, 0.25, 0.52), 0.28, coat=0.5),
        "black": lambda: mat_paint("ur_black", (0.018, 0.018, 0.02), 0.42),
        "jointgray": lambda: mat_paint("ur_joint", (0.16, 0.165, 0.17), 0.3, metal=0.7),
        "p": lambda: mat_cardboard("cardboard"),
        "guide": lambda: mat_paint("safety_yellow", (0.8, 0.55, 0.02), 0.38, coat=0.2, bevel=0.002),
        "end_stop": lambda: mat_paint("stop_red", (0.55, 0.03, 0.02), 0.4, coat=0.2, bevel=0.002),
        "left_manifold": lambda: mat_paint("anodised_blue", (0.06, 0.18, 0.42), 0.3, metal=1.0, bevel=0.002),
        "steel": lambda: mat_paint("brushed_steel", (0.62, 0.62, 0.6), 0.22, metal=1.0, **{"Anisotropic": 0.6}),
        "rubber": lambda: mat_paint("nitrile", (0.02, 0.02, 0.02), 0.7, **{"Sheen Weight": 0.25}),
        "palm": lambda: mat_paint("anodised_dark", (0.05, 0.05, 0.055), 0.32, metal=1.0, bevel=0.0015),
        "finger": lambda: mat_paint("machined_al", (0.7, 0.7, 0.7), 0.25, metal=1.0, bevel=0.001),
        "pad": lambda: mat_paint("urethane", (0.85, 0.32, 0.04), 0.6, **{"Subsurface Weight": 0.1}),
        "frame": lambda: mat_paint("powder_graphite", (0.05, 0.055, 0.06), 0.48, bevel=0.004),
    }
    if gname.startswith("guide"):
        key = "guide"
    elif gname in ("left_adapter", "right_coupler"):
        key = "steel"
    elif gname.startswith("left_cup"):
        key = "rubber"
    elif gname == "right_palm":
        key = "palm"
    elif gname.startswith("right_finger"):
        key = "finger"
    elif gname.startswith("right_pad"):
        key = "pad"
    elif gname.startswith(("bin_", "outlet_")) and "_frame" not in gname:
        c = LANES.get(gname.split("_")[1], tuple(float(x) for x in srgb_to_linear(rgba[:3])))
        return cache.setdefault(
            ("tote", c), mat_paint(f"tote{c}", tuple(v * 0.6 for v in c), 0.65, coat=0.03, bevel=0.003)
        )
    elif key not in table:
        key = "frame"
    return cache.setdefault(key, table[key]())


# ---- scene ----------------------------------------------------------------------------------------------------------
class Stage:
    """The bundle's bodies and geoms as Blender objects, plus lights, room and camera for one look."""

    def __init__(self, B, look="full", room=None, label_mirror=False):
        self.B, self.look = B, look
        st = B.static
        bpy.ops.wm.read_factory_settings(use_empty=True)
        self.scene = bpy.context.scene
        self.col = bpy.data.collections.new("skyarm")
        self.scene.collection.children.link(self.col)
        images = {}
        for key, filename in B.info["textures"].items():
            images[key] = bpy.data.images.load(str(B.path / "textures" / filename), check_existing=True)
            images[key].colorspace_settings.name = "sRGB"
        cache, self.bodies, self.geoms, self.belts = {}, [], {}, {}
        for name in st["body_name"]:
            e = bpy.data.objects.new(f"body:{name}", None)
            e.rotation_mode = "QUATERNION"
            self.col.objects.link(e)
            self.bodies.append(e)
        room = look == "full" if room is None else room
        for g in range(len(st["geom_type"])):
            if st["geom_group"][g] not in GROUPS or st["geom_rgba"][g][3] == 0:
                continue
            t = int(st["geom_type"][g])
            v, f = geom_shape(st, g, 25.0 if (room and t == PLANE) else None)
            is_label = st["geom_matid"][g] >= 0 and st["mat_texid"][st["geom_matid"][g]].max() >= 0
            image = images[texture_key(st, g)] if is_label else None
            uv = st["geom_size"][g][:2] if is_label else None
            me = new_mesh(f"g{g}", v, f, uv_half=uv, smooth=t != BOX, mirror=label_mirror)
            me.materials.append(
                mat_floor("epoxy") if (room and t == PLANE) else material_for(st, g, look, image, cache)
            )
            o = bpy.data.objects.new(self.label(g), me)
            o.parent = self.bodies[st["geom_bodyid"][g]]  # parent inverse stays identity: local = geom frame
            o.rotation_mode = "QUATERNION"
            o.location = st["geom_pos"][g]
            o.rotation_quaternion = st["geom_quat"][g]
            o.pass_index = g + 1
            self.col.objects.link(o)
            self.geoms[g] = o
        for i, g in enumerate(st["belt_geom"]):
            mat = self.geoms[int(g)].data.materials[0] if int(g) in self.geoms else None
            if mat is not None and "shift_node" in mat:
                self.belts[i] = mat.node_tree.nodes[mat["shift_node"]]
        cam = bpy.data.cameras.new("cam")
        self.cam = bpy.data.objects.new("cam", cam)
        self.cam.rotation_mode = "QUATERNION"
        self.scene.collection.objects.link(self.cam)
        self.scene.camera = self.cam
        cam.clip_start, cam.clip_end, cam.sensor_width = 0.01, 200.0, 36.0
        self.world(look)
        if room:
            self.build_room()
            self.signage()
        if look in ("full", "grey"):
            self.lights(look)

    def label(self, g):
        st = self.B.static
        return str(st["geom_name"][g]) or f"{st['body_name'][st['geom_bodyid'][g]]}#{g}"

    def world(self, look):
        w = bpy.data.worlds.new("world")
        self.scene.world = w
        if getattr(w, "node_tree", None) is None:
            w.use_nodes = True
        t = w.node_tree
        t.nodes.clear()
        out = t.nodes.new("ShaderNodeOutputWorld")
        bg = t.nodes.new("ShaderNodeBackground")
        t.links.new(bg.outputs[0], out.inputs["Surface"])
        if look in ("id", "flat"):
            bg.inputs["Color"].default_value, bg.inputs["Strength"].default_value = (0, 0, 0, 1), 0.0
            return
        hdri = Path(bpy.utils.system_resource("DATAFILES", path="studiolights/world/interior.exr"))
        if look == "full" and hdri.is_file():  # Blender's own studio light, only for soft reflections
            env = t.nodes.new("ShaderNodeTexEnvironment")
            env.image = bpy.data.images.load(str(hdri), check_existing=True)
            t.links.new(env.outputs["Color"], bg.inputs["Color"])
            bg.inputs["Strength"].default_value = 0.2
        else:
            bg.inputs["Color"].default_value, bg.inputs["Strength"].default_value = (0.5, 0.5, 0.52, 1), 0.6

    def add(self, name, v, f, mat):
        me = new_mesh(name, v, f)
        me.materials.append(mat)
        o = bpy.data.objects.new(name, me)
        self.col.objects.link(o)
        return o

    def signage(self):
        white = mat_paint("enamel", (0.92, 0.92, 0.92), 0.4)
        steel = mat_paint("receiver legs", (0.09, 0.11, 0.14), 0.4, metal=0.55, bevel=0.002)
        st = self.B.static
        for lane, color in LANES.items():
            for part in ("floor", "rail"):
                name = f"bin_{lane}_{part}"
                if name not in st["geom_name"]:
                    continue
                g = self.B.geom(name)
                body = st["geom_bodyid"][g]
                if st["body_name"][body] != f"outlet_{lane}" or np.any(st["jnt_bodyid"] == body):
                    continue
                if not np.allclose(self.B.rows["body_pos"][:, body, 2], 0):
                    continue
                posts = rb.fixture_posts(st["geom_size"][g], float(st["geom_pos"][g, 2]))
                for i, (size, offset) in enumerate(posts):
                    leg = self.add(f"{name}_post{i}", *box(*size), steel)
                    leg.parent = self.geoms[g]
                    leg.location = offset
            # Shallow trays hang their sign below the outside edge. C keeps the slot open.
            name = f"bin_{lane}_wx"
            if name not in st["geom_name"]:
                name = f"outlet_{lane}_frame"
            if name not in st["geom_name"]:
                continue
            g = self.B.geom(name)
            depth, _, height = st["geom_size"][g]
            if height < 0.105:
                g = self.B.geom(f"bin_{lane}_floor")
                depth = st["geom_size"][g, 0]
                dz = -0.105
            else:
                dz = 0
            sign = self.add(
                "sign_" + lane,
                *box(0.002, 0.105, 0.105),
                mat_paint("plate_" + lane, tuple(x * 0.25 for x in color), 0.5),
            )
            sign.parent = self.geoms[g]
            sign.location = (float(depth) + 0.002, 0, dz)
            face = bpy.data.curves.new("lane_" + lane, "FONT")
            face.body, face.align_x, face.align_y, face.size = lane, "CENTER", "CENTER", 0.19
            face.materials.append(white)
            letter = bpy.data.objects.new("letter_" + lane, face)
            self.col.objects.link(letter)
            letter.parent = sign
            letter.location = (0.0022, 0, 0)
            letter.rotation_euler = (math.pi / 2, 0, math.pi / 2)

    def build_room(self):
        """A plain factory hall far behind the cell: walls, columns, racking with cartons, ceiling LED lines."""
        wall, steel = mat_wall("wall"), mat_paint("column", (0.12, 0.13, 0.14), 0.5)
        beam, upright = mat_paint("rack_beam", (0.85, 0.3, 0.02), 0.4), mat_paint("rack_up", (0.05, 0.14, 0.4), 0.4)
        carton, led = mat_cardboard("carton", tape=True), mat_emit("led", (1.0, 0.95, 0.88), 9.0)
        for name, (cx, cy), (hx, hy) in (("wall_n", (0, 8), (12, 0.1)), ("wall_w", (-11, 0), (0.1, 9)),
                                         ("wall_e", (9, 0), (0.1, 9)), ("wall_s", (0, -10), (12, 0.1))):  # fmt: skip
            v, f = box(hx, hy, 4.5)
            self.add(name, v + (cx, cy, 4.5), f, wall)
        v, f = box(12, 10, 0.1)
        self.add("ceiling", v + (0, -1, 9.0), f, steel)
        for x in (-9, -3, 3):
            for y in (-8, 6.5):
                v, f = box(0.18, 0.18, 4.5)
                self.add(f"column{x}{y}", v + (x, y, 4.5), f, steel)
        for y in (-6, -3, 0, 3, 6):
            v, f = box(4.0, 0.06, 0.02)
            self.add(f"led{y}", v + (-1.0, y, 7.6), f, led)
        rng = np.random.default_rng(7)  # fixed seed: the background never changes between renders
        for x in np.arange(-8.5, 7.0, 2.7):
            for dx in (-1.3, 1.3):
                v, f = box(0.04, 0.5, 2.0)
                self.add("up", v + (x + dx, 7.2, 2.0), f, upright)
            for z in (0.15, 1.35, 2.55, 3.75):
                v, f = box(1.3, 0.04, 0.05)
                self.add("beam", v + (x, 6.75, z), f, beam)
                for cx in np.arange(x - 1.0, x + 1.05, 0.62):
                    s = rng.uniform((0.2, 0.2, 0.15), (0.29, 0.38, 0.33))
                    v, f = box(*s)
                    self.add("carton", v + (cx, 7.2, z + 0.05 + s[2]), f, carton)

    def lights(self, look):
        def area(name, loc, aim, size, energy, color):
            li = bpy.data.lights.new(name, "AREA")
            li.shape, li.size, li.size_y, li.energy, li.color = "RECTANGLE", size[0], size[1], energy, color
            o = bpy.data.objects.new(name, li)
            o.location = loc
            o.rotation_mode = "QUATERNION"
            o.rotation_quaternion = (Vector(aim) - Vector(loc)).to_track_quat("-Z", "Y")
            self.scene.collection.objects.link(o)

        k = 1.0 if look == "full" else 0.8
        area("key", (-0.2, 0.0, 3.4), (-0.1, 0.25, 0.9), (2.8, 1.6), 520 * k, (1.0, 0.96, 0.9))
        area("rim", (-2.0, 2.4, 2.4), (0.0, 0.2, 1.0), (1.6, 1.0), 380 * k, (0.82, 0.9, 1.0))
        area("fill", (2.6, -2.6, 1.7), (0.0, 0.2, 1.0), (1.6, 1.6), 110 * k, (1.0, 0.97, 0.93))
        area("scanner", (-0.3, 0.33, 0.70), (-0.3, 0.33, 1.4), (0.12, 0.12), 25 * k, (0.9, 0.95, 1.0))

        self.outlet_lights = [
            (o.data, o.data.energy, o.data.size, o.data.size_y) for o in self.scene.objects if o.type == "LIGHT"
        ]

    def light_outlet(self, active):
        for light, energy, x, y in getattr(self, "outlet_lights", []):
            key = light.name.startswith("key")
            light.energy = energy * ((0.95 if key else 0.20) if active else 1)
            scale = 0.21 if active and key else 1
            light.size, light.size_y = x * scale, y * scale

    # ---- per frame -------------------------------------------------------------------------------------------------
    def pose(self, s):
        for b, e in enumerate(self.bodies):
            e.location = s["body_pos"][b]
            e.rotation_quaternion = s["body_quat"][b]
        for i, node in self.belts.items():
            node.inputs[1].default_value = (-float(s["belt_travel"][i]), 0.0, 0.0)  # pattern rides with the belt

    def view_record(self, s, cam_name, res):
        """Use a recorded camera: same world pose (looks along -z, +y up) and vertical field of view."""
        c = int(np.flatnonzero(self.B.static["cam_name"] == cam_name)[0])
        self.cam.location = s["cam_pos"][c]
        self.cam.rotation_quaternion = s["cam_quat"][c]
        cam = self.cam.data
        cam.dof.use_dof, cam.shift_x, cam.shift_y = False, 0.0, 0.0
        cam.sensor_fit, cam.angle_y = "VERTICAL", math.radians(float(self.B.static["cam_fovy"][c]))
        self.resolution(res)

    def view_look(self, loc, target, lens, fstop, res):
        self.cam.location = loc
        self.cam.rotation_quaternion = (Vector(target) - Vector(loc)).to_track_quat("-Z", "Y")
        cam = self.cam.data
        cam.sensor_fit, cam.lens = "HORIZONTAL", lens
        cam.dof.use_dof, cam.dof.aperture_fstop = fstop > 0, fstop or 8.0
        cam.dof.focus_distance = (Vector(target) - Vector(loc)).length
        self.resolution(res)

    def resolution(self, res):
        r = self.scene.render
        r.resolution_x, r.resolution_y, r.resolution_percentage = int(res[0]), int(res[1]), 100
        r.pixel_aspect_x = r.pixel_aspect_y = 1.0


def setup_render(scene, look, engine, device, samples, threads, exposure):
    """Engine, device and colour settings. Preferences are changed in memory only and never saved."""
    r = scene.render
    r.engine = engine
    r.threads_mode, r.threads = ("FIXED", threads) if threads else ("AUTO", 0)
    r.use_persistent_data = True
    r.dither_intensity = 0.0 if look == "id" else 1.0
    chosen = "CPU"
    if engine == "CYCLES":
        prefs = bpy.context.preferences.addons["cycles"].preferences
        for kind in DEVICES if device == "auto" else ((device,) if device != "CPU" else ()):
            try:
                prefs.compute_device_type = kind
            except TypeError:
                continue
            prefs.get_devices()
            if any(d.type == kind for d in prefs.devices):
                for d in prefs.devices:
                    d.use = d.type == kind
                chosen = kind
                break
        if device not in ("auto", "CPU", chosen):
            raise SystemExit(f"requested device {device} not available; found {[d.type for d in prefs.devices]}")
        c = scene.cycles
        c.device = "CPU" if chosen == "CPU" else "GPU"
        c.samples = samples
        c.use_adaptive_sampling = look != "id"
        c.use_denoising = look in ("full", "grey") and samples > 1
        c.max_bounces, c.glossy_bounces, c.transmission_bounces, c.caustics_reflective = 8, 4, 4, False
        if look in ("id", "flat"):
            c.pixel_filter_type, c.filter_width = "BOX", 0.01  # one ray per pixel centre, no blending of ids
    vs = scene.view_settings
    if look in ("id", "flat"):
        vs.view_transform, vs.look = "Standard", "None"
    else:
        vs.view_transform = "AgX"
        for name in ("AgX - Medium High Contrast", "Medium High Contrast"):
            try:
                vs.look = name
                break
            except TypeError:
                continue
    vs.exposure = exposure
    return chosen


def parcel_name(B):
    names = [str(x).removesuffix("_label0") for x in B.static["geom_name"] if str(x).endswith("_label0")]
    if len(names) == 1:
        return names[0]
    return "p"


def target_track(B, times, shot, sigma=0.6):
    parcel = rb.smooth_track(B, B.body(parcel_name(B)), times, sigma)
    w = float(shot.get("track", 1.0))
    aim = np.asarray(shot.get("aim", (0, 0, 0)), np.float64)
    return (1 - w) * aim + w * parcel


def luminance(path):
    """Mean Rec.709 luminance (display-referred 0..1) and clipped fraction of a written image."""
    img = bpy.data.images.load(str(path))
    img.colorspace_settings.name = "Non-Color"
    px = np.empty(img.size[0] * img.size[1] * 4, np.float32)
    img.pixels.foreach_get(px)
    bpy.data.images.remove(img)
    rgb = px.reshape(-1, 4)[:, :3]
    y = rgb @ np.array([0.2126, 0.7152, 0.0722])
    return float(y.mean()), float((rgb.max(1) > 0.995).mean())


def render_shot(args, B, stage, name, shot, frames_dir):
    """Render the 3D frames of one shot as PNG (resumable: existing frames are kept unless --force)."""
    times = rb.frame_times(shot["t0"], min(shot["t1"], B.t_end), shot["speed"], args.fps)
    if args.limit:
        times = times[: args.limit]
    aims = None if "record" in shot else target_track(B, times, shot)
    stage.light_outlet(shot.get("outlet_light", False))
    stage.resolution(args.res)
    u = np.linspace(0, 1, len(times))
    ease = u * u * (3 - 2 * u)
    p0, p1 = np.asarray(shot.get("p0", (0, 0, 0))), np.asarray(shot.get("p1", (0, 0, 0)))
    frames_dir.mkdir(parents=True, exist_ok=True)
    receipt = frames_dir / f"{name}.json"
    signature = json.dumps(
        {
            "shot": shot,
            "args": {k: v for k, v in vars(args).items() if k != "force"},
            "bundle": rb.sha256(B.path / "bundle.json"),
            "scene": rb.sha256(__file__),
            "reader": rb.sha256(rb.__file__),
            "blender": bpy.app.version_string,
        },
        sort_keys=True,
    )
    resume = receipt.is_file() and receipt.read_text() == signature
    if not resume and any(frames_dir.glob(f"{name}_[0-9][0-9][0-9][0-9][0-9].png")):
        raise ValueError("frame settings changed, choose a fresh output directory")
    if not resume:
        receipt.write_text(signature)
    im = stage.scene.render.image_settings
    im.media_type, im.file_format, im.color_mode = "IMAGE", "PNG", "RGB"
    log = []
    for n, t in enumerate(times):
        if args.proof and n != shot["key"]:
            continue
        path = frames_dir / f"{name}_{n:05d}.png"
        k = int(np.floor(t / B.dt + 1e-9)) - B.first
        deep = float(B.rows["contact_deepest"][min(k + 1, len(B.rows["step"]) - 1)])  # contacts that drive k->k+1
        entry = {
            "frame": n,
            "step": k + B.first,
            "t": round(float(t), 6),
            "file": str(path),
            "audit_mm": round(max(-deep, 0) * 1000, 2),
        }
        if path.exists() and resume and not args.force:
            log.append({**entry, "skipped": True})
            continue
        s = B.sample(float(t))
        stage.pose(s)
        if "record" in shot:
            stage.view_record(s, shot["record"], args.res)
        else:
            stage.view_look(p0 + (p1 - p0) * ease[n], aims[n], shot["lens"], shot["fstop"], args.res)
        stage.scene.render.filepath = str(path)
        t_start = time.perf_counter()
        bpy.ops.render.render(write_still=True)
        entry["seconds"] = round(time.perf_counter() - t_start, 3)
        entry["luminance"], entry["clipped"] = luminance(path)
        log.append(entry)
        print(json.dumps(entry, ensure_ascii=False), flush=True)
    return log


def compose(B, scene, shot, log, fps, out, stills):
    """Overlay provenance, caption and sim time with the sequencer; write one MP4, or one JPG per frame."""
    r, vs = scene.render, scene.view_settings
    saved = (vs.view_transform, vs.look, vs.exposure)
    vs.view_transform, vs.look, vs.exposure = "Standard", "None", 0.0  # frames are already graded
    ed = scene.sequence_editor_create()
    for x in list(ed.strips):
        ed.strips.remove(x)
    files = [Path(e["file"]) for e in log]
    img = ed.strips.new_image("frames", str(files[0]), 1, 1, fit_method="ORIGINAL")
    for f in files[1:]:
        img.elements.append(f.name)
    k = r.resolution_y / 720
    single = (
        list(B.static["body_name"]).count(parcel_name(B)) == 1
        and len(B.info["textures"]) == 1
        and [x for x in B.static["geom_name"] if "_label" in x] == [parcel_name(B) + "_label0"]
        and not any(
            src.get(k) is not None for e in B.events for src in (e, e["data"]) for k in ("item_id", "parcel_id")
        )
    )
    font_file = Path(bpy.utils.system_resource("DATAFILES", path="fonts")) / "Noto Sans CJK Regular.woff2"
    font = bpy.data.fonts.load(str(font_file), check_existing=True) if font_file.is_file() else None

    def text(body, frame, length, loc, anchor, size, channel, color=(1, 1, 1, 1), bold=False):
        t = ed.strips.new_effect(name=f"t{channel}_{frame}", type="TEXT", channel=channel, frame_start=frame,
                                 length=length)  # fmt: skip
        t.text, t.location, t.font_size, t.use_bold = body, loc, size * k, bold
        if font is not None:  # Blender's bundled CJK face; the default UI font is monospaced
            t.font = font
        t.anchor_x, t.anchor_y, t.alignment_x, t.color = anchor[0], anchor[1], anchor[0], color
        t.use_box, t.box_color, t.box_margin, t.box_roundness = True, (0.02, 0.025, 0.03, 0.74), 0.004, 0.3
        t.blend_type = "ALPHA_OVER"

    n = len(log)
    window = B.info["source"]["manifest_sha256"] == "ff13a653b59f196617865e3e2c4650f00ac104a3db02f91548c4fd80dcb0747c"
    title = (
        "单件开发实测  /  仿真离线重渲染  ·  来源未认证"
        if window
        else "开发仿真  /  程序控制  ·  离线重渲染  ·  非正式成绩"
    )
    text(title, 1, n, (0.023, 0.936), ("LEFT", "CENTER"), 19, 2)
    for i, e in enumerate(log):
        shot = e.get("shot", shot)
        route = rb.route_caption(B.events, e["step"], single=single, item_id=None if single else parcel_name(B))
        outlet = shot.get("outlet_light", False)
        text(
            shot["caption"] + route,
            i + 1,
            1,
            (0.977 if outlet else 0.023, 0.064),
            ("RIGHT" if outlet else "LEFT", "CENTER"),
            20 if outlet else 22,
            3,
            bold=True,
        )
        text(
            f"仿真  {e['t']:06.3f} s   ·   {shot['speed']:g}×",
            i + 1,
            1,
            (0.977, 0.936 if shot.get("top_clock") else 0.064),
            ("RIGHT", "CENTER"),
            20,
            4,
        )
        if e["audit_mm"] > rb.DEEP * 1000:
            text(
                f"本步穿透 {e['audit_mm']:.2f} mm  ·  待审计",
                i + 1,
                1,
                (0.977, 0.064 if shot.get("top_clock") else 0.936),
                ("RIGHT", "CENTER"),
                19,
                5,
                color=(1, 0.76, 0.22, 1),
            )
    scene.frame_start, scene.frame_end, r.fps = 1, n, fps
    r.use_sequencer, r.use_compositing = True, False
    im = r.image_settings
    written = []
    if stills:
        im.media_type, im.file_format, im.quality = "IMAGE", "JPEG", 92
        out.mkdir(parents=True, exist_ok=True)
        for i, f in enumerate(files):
            scene.frame_set(i + 1)
            r.filepath = str(out / (f.stem + ".jpg"))
            bpy.ops.render.render(write_still=True)
            written.append(r.filepath)
    else:
        im.media_type = "VIDEO"
        im.file_format = "FFMPEG"
        f = r.ffmpeg
        f.format, f.codec, f.constant_rate_factor, f.ffmpeg_preset, f.gopsize = "MPEG4", "H264", "HIGH", "GOOD", fps
        r.use_file_extension = False
        r.filepath = str(out)
        bpy.ops.render.render(animation=True)
        written.append(str(out))
    for x in list(ed.strips):
        ed.strips.remove(x)
    r.use_sequencer = False
    im.media_type = "IMAGE"
    vs.view_transform, vs.look, vs.exposure = saved
    return written


def parse(argv):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--bundle", required=True)
    ap.add_argument("--edit", help="source-bound shot list at 24 fps")
    ap.add_argument("--proof", action="store_true", help="render the marked frame of each shot")
    ap.add_argument("--out", required=True, help="output directory (frames/, stills/, MP4, render.json)")
    ap.add_argument("--shot", default="handover", help=f"one of {', '.join(SHOTS)}, 'reel', or 'custom'")
    ap.add_argument("--t0", type=float, help="custom shot: start sim time (s)")
    ap.add_argument("--t1", type=float, help="custom shot: end sim time (s)")
    ap.add_argument("--speed", type=float, help="sim seconds per video second (0.5 = half speed)")
    ap.add_argument("--camera", help="custom shot: recorded camera name, or x,y,z camera position tracking the parcel")
    ap.add_argument("--still", help="comma-separated sim times rendered as JPG stills instead of a clip")
    ap.add_argument("--look", default="full", choices=("full", "grey", "flat", "id"))
    ap.add_argument("--engine", default="CYCLES", choices=("CYCLES", "BLENDER_EEVEE", "BLENDER_WORKBENCH"))
    ap.add_argument("--device", default="auto", choices=("auto", "CPU", *DEVICES))
    ap.add_argument("--samples", type=int, default=64)
    ap.add_argument("--res", default="1280x720", type=lambda s: tuple(int(x) for x in s.lower().split("x")))
    ap.add_argument("--fps", type=int, default=30)
    ap.add_argument("--every", type=int, default=1, help="render every Nth frame (previews)")
    ap.add_argument("--limit", type=int, default=0, help="render at most N frames per shot")
    ap.add_argument("--threads", type=int, default=4, help="CPU threads for Blender (0 = all); keep low beside sims")
    ap.add_argument("--exposure", type=float, default=0.0)
    ap.add_argument("--force", action="store_true", help="re-render frames that already exist")
    return ap.parse_args(argv)


def main(argv):
    args = parse(argv)
    B = rb.Bundle(args.bundle)  # refuses a bundle whose files do not match bundle.json
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    if args.proof and not args.edit:
        raise ValueError("proof needs edit")
    if args.edit:
        spec = json.loads(Path(args.edit).read_bytes())
        shots = rb.edit_shots(B, spec, SHOTS)
        if args.fps != 24 or args.limit or args.every != 1 or args.still or args.speed is not None:
            raise ValueError("edit requires 24 fps and no timing overrides")
    elif args.shot == "custom":
        shot = {"t0": args.t0, "t1": args.t1, "speed": args.speed or 1.0, "caption": "自定义片段", "lens": 40,
                "fstop": 5.6, "track": 1.0}  # fmt: skip
        if args.camera and "," in args.camera:
            shot["p0"] = shot["p1"] = tuple(float(x) for x in args.camera.split(","))
        else:
            shot["record"] = args.camera or "overview"
        shots = {"custom": shot}
    elif args.shot == "reel":
        shots = {n: dict(SHOTS[n]) for n in REEL}
    else:
        shots = {args.shot: dict(SHOTS[args.shot])}
    for s in shots.values():
        if args.speed and args.shot != "custom":
            s["speed"] = args.speed
    if args.every < 1 or args.limit < 0 or args.fps < 1 or args.speed is not None and args.speed <= 0:
        raise ValueError("invalid rate, stride or frame limit")
    if args.shot == "custom" and not args.still and (args.t0 is None or args.t1 is None):
        raise ValueError("custom clips require --t0 and --t1")
    if args.shot == "full":
        shots["full"].update(t0=B.first * B.dt, t1=B.t_end)
    for shot in shots.values():
        if not args.still:
            shot["speed"] *= args.every

    stage = Stage(B, args.look)
    device = setup_render(stage.scene, args.look, args.engine, args.device, args.samples, args.threads, args.exposure)
    report = {"bundle": B.info["source"], "args": vars(args) | {"res": list(args.res)}, "device": device}
    report["blender"], report["shots"] = bpy.app.version_string, {}
    t_all = time.perf_counter()
    timeline = []
    for name, shot in shots.items():
        if args.edit:
            log = render_shot(args, B, stage, name, shot, out / "frames")
            timeline.extend([{**e, "shot": shot} for e in log])
            written = []
        elif args.still:
            log = []
            for t in (float(x) for x in args.still.split(",")):
                one = {**shot, "t0": t, "t1": t, "speed": 1.0}
                log += render_shot(args, B, stage, f"{name}_{t:07.3f}", one, out / "frames")
            written = compose(B, stage.scene, {**shot, "speed": 1.0}, log, args.fps, out / "stills", True)
        else:
            log = render_shot(args, B, stage, name, shot, out / "frames")
            written = compose(B, stage.scene, shot, log, args.fps, out / f"{name}.mp4", False)
        report["shots"][name] = {**shot, "frames": log, "written": written}
    if args.edit:
        target = out / "stills" if args.proof else out / "film.mp4"
        report["written"] = compose(B, stage.scene, {}, timeline, args.fps, target, args.proof)
    report["seconds"] = round(time.perf_counter() - t_all, 1)
    lum = [e["luminance"] for v in report["shots"].values() for e in v["frames"] if "luminance" in e]
    if lum and min(lum) < 0.12:
        report["warning"] = f"darkest frame mean luminance {min(lum):.3f} < 0.12: raise --exposure or lights"
    (out / "render.json").write_text(json.dumps(report, indent=1, ensure_ascii=False) + "\n", encoding="utf-8")
    print(json.dumps({k: report[k] for k in ("device", "seconds")} | {"warning": report.get("warning")}))
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[sys.argv.index("--") + 1 :] if "--" in sys.argv else []))
