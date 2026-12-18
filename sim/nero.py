"""Two stock NERO arms with their factory grippers beside one flat belt. SI units, world +x is the feed direction.

Only the name prefix, the rigid base mount and the surrounding scene differ from the sealed single-arm XML.
Station.command writes data.ctrl and Station.belt writes the belt surface speed. Nothing else is driven.
"""

import hashlib
import math
from pathlib import Path
from xml.etree import ElementTree as ET

import mujoco as m
import numpy as np

ROOT = Path(__file__).resolve().parents[1] / "research"
MANIFEST = "127e4032d2743a9cae5b79f5de3b3f25ff024d5eaa429e086d38b2ae4670b979"
ORIGINAL = ROOT / "work/grip8e1/a/mujoco/agilex_arm/agilex_nero"
SIDES = ("left", "right")
# Base position and yaw. The base -x side, where the stock arm bends, faces the belt centre line.
MOUNTS = {"left": ((0.0, 0.45, 0.15), math.pi / 2), "right": ((0.0, -0.45, 0.15), -math.pi / 2)}
# Free bodies, plain geometry, cameras, lights and soft skins. No defaults, contact exclusions or extensions.
SCENE_TAGS = {"option", "worldbody", "asset", "tendon", "deformable", "visual", "statistic", "size"}
# Stock link lengths: shoulder height, upper arm, forearm, wrist axis to fingertip.
SHOULDER, UPPER, FOREARM, TOOL = 0.138, 0.31, 0.27001, 0.1733


def pinned(path, digest):
    if path.resolve() != path or hashlib.sha256(path.read_bytes()).hexdigest() != digest:
        raise ValueError(f"stock file changed or redirected: {path.name}")
    return path


def stock(folder=ORIGINAL):
    """Path of the factory XML after checking the manifest and every file it lists."""
    for line in pinned(ROOT / "nero.sha256", MANIFEST).read_text().splitlines():
        digest, name = line.split()
        pinned(folder / name, digest)
    return folder / "nero_arm.xml"


def screen(scene):
    """Reject anything in the outer scene that could hold a parcel up, change an arm or load another file.

    shortcut: no file-backed assets, so printed labels are out. Pin their digests here when a scene needs them.
    """
    root = ET.fromstring(scene)
    if bad := {n.tag for n in root} - SCENE_TAGS:
        raise ValueError(f"scene section not allowed: {sorted(bad)}")
    if any(set(n.attrib) - {"timestep"} or len(n) for n in root.iter("option")):
        raise ValueError("scene may only set the timestep")
    prefixes = tuple(s + "_" for s in SIDES)
    for node in root.iter():
        if node.tag in ("include", "plugin", "replicate", "attach") or "file" in node.attrib:
            raise ValueError(f"scene may not load outside models: {node.tag}")
        if {"gravcomp", "mocap"} & set(node.attrib):
            raise ValueError("scene bodies must carry their own weight")
        if any(word.startswith(prefixes) for value in node.attrib.values() for word in value.split()):
            raise ValueError("scene may not name or reference an arm")
    # Springs may only join two nodes of the same parcel layer, such as feed_000_outer3 and feed_000_outer7.
    layer = {
        s.get("name"): b.get("name", "").rstrip("0123456789") for b in root.iter("body") for s in b.findall("site")
    }
    for spring in (t for group in root.iter("tendon") for t in group):
        ends = [layer.get(s.get("site")) for s in spring]
        if spring.tag != "spatial" or len(ends) != 2 or not ends[0] or ends[0] != ends[1]:
            raise ValueError("scene springs must stay inside one parcel layer")


def build(scene, mounts=MOUNTS):
    """Attach both arms to an MJCF scene string that passes screen()."""
    screen(scene)
    path = str(stock())
    spec = m.MjSpec.from_string(scene)
    for side in SIDES:
        arm = m.MjSpec.from_file(path)
        if spec.option.timestep > arm.option.timestep:
            raise ValueError("scene timestep exceeds the stock timestep")
        for name in ("integrator", "cone", "impratio"):
            setattr(spec.option, name, getattr(arm.option, name))
        pos, yaw = mounts[side]
        frame = spec.worldbody.add_frame(pos=pos, quat=[math.cos(yaw / 2), 0, 0, math.sin(yaw / 2)])
        spec.attach(arm, prefix=side + "_", frame=frame)
    buffer = spec.visual.global_  # offscreen buffer only, cameras may ask for up to this size
    buffer.offwidth, buffer.offheight = max(1280, buffer.offwidth), max(800, buffer.offheight)
    return spec


def reach(side, tip, mounts=MOUNTS):
    """Seven joint angles that put the closed fingertips at a world point with the tool straight down.

    shortcut: joints 3, 5 and 6 stay zero, so the fingers open square to the arm plane. Add a numeric solver when
    a task needs another tool yaw or tilt.
    """
    (bx, by, bz), yaw = mounts[side]
    dx, dy, z = tip[0] - bx, tip[1] - by, tip[2] + TOOL - bz - SHOULDER
    r = math.hypot(dx, dy)
    bend = (r * r + z * z - UPPER**2 - FOREARM**2) / (2 * UPPER * FOREARM)
    if abs(bend) > 1:
        raise ValueError(f"{side} arm cannot reach {tip}")
    elbow = math.acos(bend)
    rise = math.atan2(z, r) + math.atan2(FOREARM * math.sin(elbow), UPPER + FOREARM * bend)
    pan = math.remainder(math.atan2(-dy, -dx) - yaw, math.tau)
    return np.array([pan, math.pi / 2 - rise, 0, elbow, 0, 0, math.pi / 2 + rise - elbow])


def ray(model, data, point, direction):
    """Distance along a beam to the first surface, geom or flex skin, or -1. Every group and body occludes it.

    mj_ray does not see a flex. A soft bag is a flex, so each one is ray-tested against its skin: the boundary faces
    with the node spheres and edge capsules of its radius, which is what the cameras show to within about 2 mm.
    """
    near = m.mj_ray(model, data, point, direction, None, True, -1, None)
    for flex in range(model.nflex):
        t = m.mj_rayFlex(model, data, 0, False, False, False, True, flex, point, direction, None)
        if t >= 0 and (near < 0 or t < near):
            near = t
    return near


class Station:
    """Steps one plant. Callers see joint encoders and camera frames, never the parcel state."""

    def __init__(self, scene, mounts=MOUNTS):
        self.model = build(scene, mounts).compile()
        self.data = m.MjData(self.model)
        self.joints = {s: np.array([self.model.joint(f"{s}_joint{i}").qposadr[0] for i in range(1, 8)]) for s in SIDES}
        self.drives = {
            s: np.array([self.model.actuator(f"{s}_{n}").id for n in (*(f"joint{i}" for i in range(1, 8)), "gripper")])
            for s in SIDES
        }
        self.arm = m.MjModel.from_xml_path(str(stock()))
        self.scratch = m.MjData(self.arm)
        self.shots = 0

    def gravity(self, q):
        """Joint torques that hold the empty stock arm still, from a private single-arm copy."""
        self.scratch.qpos[:7] = q  # policy: allow B2 private -- gravity of the empty arm, never the plant state
        m.mj_kinematics(self.arm, self.scratch)
        m.mj_comPos(self.arm, self.scratch)
        load = np.zeros(self.arm.nv)
        m.mj_rne(self.arm, self.scratch, 0, load)
        return load[:7]

    def command(self, side, q, opening):
        """Position targets for one arm: seven angles and the travel of one finger (0 to 0.05 m)."""
        ids = self.drives[side]
        target = np.append(q + self.gravity(q) / self.arm.actuator_gainprm[:7, 0], opening)
        if not np.isfinite(target).all():
            raise ValueError("non-finite command")
        self.data.ctrl[ids] = np.clip(target, *self.model.actuator_ctrlrange[ids].T)

    def encoders(self, side):
        return self.data.qpos[self.joints[side]].copy()

    def belt(self, speed):
        """Belt surface speed along +x in m/s."""
        self.model.flg_surfacevel = 1
        self.model.geom_surfacevel[self.model.geom("feed_belt").id, 0] = speed

    def trigger(self, camera, width, height):
        """One offscreen exposure of a named scene camera: native RGB, 8-bit gray and axial depth in metres."""
        with m.Renderer(self.model, height, width) as view:
            view.update_scene(self.data, camera=camera)
            rgb = view.render()
            view.enable_depth_rendering()
            depth = view.render()
        self.shots += 1
        gray = np.rint(rgb @ [0.299, 0.587, 0.114]).astype(np.uint8)
        fovy = float(self.model.camera(camera).fovy[0])
        focal = height / 2 / math.tan(math.radians(fovy) / 2)
        frame = {"rgb": rgb, "gray": gray, "depth": depth, "focal": focal}
        return {"shot": self.shots, "t": self.data.time, "camera": camera, **frame}

    def step(self):
        m.mj_step(self.model, self.data)
