"""Offline MJCF generation for a single unbroken belt. Never import in a controller."""

import math
import random
from xml.etree import ElementTree as ET

from sim.mixed_feed import layer_xml

# Full local dimensions (m), assumed mass (kg). Cylinder axis is local z.
CATALOG = {
    "probe": ((0.060, 0.060, 0.060), 0.18),
    "cylinder": ((0.060, 0.060, 0.060), 0.18),
    "small": ((0.230, 0.170, 0.070), 0.55),
    "medium": ((0.250, 0.200, 0.120), 0.38),
    "large": ((0.400, 0.290, 0.140), 1.10),
    "b7": ((0.350, 0.250, 0.200), 2.50),
    "b8": ((0.300, 0.220, 0.110), 1.50),
    "b9": ((0.220, 0.160, 0.080), 1.00),
    "letter": ((0.230, 0.155, 0.012), 0.09),
    "drum": ((0.060, 0.060, 0.420), 0.30),
    "pb": ((0.315, 0.225, 0.020), 0.18),
}


def _vec(values):
    return " ".join(format(v, ".16g") for v in values)


def _pose(kind, face, yaw):
    """Rotate local face to top first, then yaw in world. Return wxyz and conservative half spans."""
    length, width, height = CATALOG[kind][0]
    a, b = math.cos(yaw / 2), math.sin(yaw / 2)
    c, s = abs(math.cos(yaw)), abs(math.sin(yaw))
    if face in ("+x", "-x"):
        length, height = height, length
        angle = -math.pi / 4 if face == "+x" else math.pi / 4
        u, v = 0, math.sin(angle)
    else:
        if face in ("+y", "-y"):
            width, height = height, width
        angle = {"+z": 0, "-z": math.pi / 2, "+y": math.pi / 4, "-y": -math.pi / 4}[face]
        u, v = math.sin(angle), 0
    w = math.cos(angle)
    return (a * w, a * u - b * v, a * v + b * u, b * w), (
        (length * c + width * s) / 2,
        (length * s + width * c) / 2,
        height / 2,
    )


def _bag(root, prefix, pos, yaw):
    # Copy only the two free layers. Exclude source fixture, ridge, belt and global options.
    source = ET.fromstring(layer_xml("PB", False))
    c, s = math.cos(yaw), math.sin(yaw)
    for body in source.findall("worldbody/body"):
        x, y, z = map(float, body.get("pos").split())
        x += 0.35
        y -= 0.03
        body.set("pos", _vec((pos[0] + x * c - y * s, pos[1] + x * s + y * c, pos[2] + z - 0.011)))
        body.set("name", prefix + body.get("name"))
        site = body.find("site")
        site.set("name", prefix + site.get("name"))
        root.find("worldbody").append(body)
    for spring in source.findall("tendon/spatial"):
        for site in spring:
            site.set("site", prefix + site.get("site"))
        root.find("tendon").append(spring)
    for flex in source.findall("deformable/flex"):
        flex.set("name", prefix + flex.get("name"))
        flex.set("body", " ".join(prefix + n for n in flex.get("body").split()))
        root.find("deformable").append(flex)


BELT_WIDTH = 0.720
REFERENCE_WIDTH = 0.700
STOP_X = 0.0
LEFT = -20.0
RIGHT = 1.0


def layout(seed, kinds, *, belt_z=0.0, staged=False):
    """Private provenance only. Draw once, without retrying or fitting failed samples."""
    if type(seed) is not int or not math.isfinite(belt_z) or type(staged) is not bool:
        raise ValueError("invalid seed, height or mode")
    if not isinstance(kinds, (list, tuple)) or not 1 <= len(kinds) <= 30 or any(k not in CATALOG for k in kinds):
        raise ValueError("expected 1-30 known article kinds")
    if staged and len(kinds) != 1:
        raise ValueError("static fixture requires one item")
    rng = random.Random(seed)
    order = list(kinds)
    rng.shuffle(order)
    speed = 0.0 if staged else rng.uniform(0.18, 0.35)
    front = rng.uniform(-0.62, -0.42)
    rows = []
    for i, kind in enumerate(order):
        face = "+z"
        if kind == "drum":
            face = "+x"
        elif not staged and kind not in ("letter", "pb"):
            face = rng.choice(("+x", "-x", "+y", "-y", "+z", "-z"))
        yaw = 0.0 if staged else rng.uniform(-math.pi, math.pi)
        quat, half = _pose(kind, face, yaw)
        room = REFERENCE_WIDTH / 2 - half[1]
        if room <= 0.005:
            raise ValueError(f"item {i} exceeds lateral envelope")
        if staged:
            x, y = STOP_X, 0.0
        else:
            x = front - half[0]
            y = (
                rng.choice((-1, 1)) * (room - rng.uniform(0.001, 0.005))
                if rng.random() < 0.25
                else rng.uniform(-room, room)
            )
        if x - half[0] < LEFT or x + half[0] > RIGHT or abs(y) + half[1] > BELT_WIDTH / 2:
            raise ValueError(f"item {i} outside belt")
        pos = (x, y, belt_z + half[2] + 0.0002)
        rows.append(dict(name=f"feed_{i:03d}", kind=kind, face=face, yaw=yaw, quat=quat, half=half, pos=pos))
        front = x - half[0] - rng.uniform(0.002, 0.11)
    return speed, rows


def build(seed=0, kinds=("probe",), *, belt_z=0.0, staged=False, material="legacy"):
    """Return a stand-alone plant fragment. No robot defaults, fixtures, policies or callbacks."""
    if material not in ("legacy", "parcel_v2"):
        raise ValueError("unregistered material")
    speed, rows = layout(seed, kinds, belt_z=belt_z, staged=staged)
    root = ET.Element("mujoco", model="feed_cell")
    ET.SubElement(root, "option", timestep=".0005" if "pb" in kinds else ".002")
    world = ET.SubElement(root, "worldbody")
    ET.SubElement(world, "camera", name="feed_top", pos=_vec((STOP_X, 0, belt_z + 1.4)), fovy="45")
    ET.SubElement(
        world,
        "geom",
        name="feed_belt",
        type="box",
        size=_vec(((RIGHT - LEFT) / 2, BELT_WIDTH / 2, 0.02)),
        pos=_vec(((LEFT + RIGHT) / 2, 0, belt_z - 0.02)),
        surfacevel=_vec((speed, 0, 0, 0, 0, 0)),
        solref=".001 1",
    )
    if "pb" in kinds:
        ET.SubElement(root, "tendon")
        ET.SubElement(root, "deformable")
    for row in rows:
        name, kind = row["name"], row["kind"]
        if kind == "pb":
            _bag(root, name + "_", row["pos"], row["yaw"])
            continue
        dims, mass = CATALOG[kind]
        body = ET.SubElement(world, "body", name=name, pos=_vec(row["pos"]), quat=_vec(row["quat"]))
        ET.SubElement(body, "freejoint", name=name + "_free")
        cylinder = kind in ("drum", "cylinder")
        size = (dims[0] / 2, dims[2] / 2) if cylinder else tuple(d / 2 for d in dims)
        ET.SubElement(
            body,
            "geom",
            name=name,
            type="cylinder" if cylinder else "box",
            size=_vec(size),
            mass=str(mass),
            friction="1 .005 .0001" if kind in ("probe", "cylinder") else ".52 .003 .0001",
            solref=".004 1",
        )
    if material == "parcel_v2":
        for g in world.findall("body/geom"):
            g.set("priority", "1")
            g.set("friction", ".52 .003 .0001")
        for contact in root.findall("deformable/flex/contact"):
            contact.set("priority", "1")
    return ET.tostring(root, encoding="unicode")
