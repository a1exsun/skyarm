"""r03: position-only checks of isolated primitives against the r01 film."""

from xml.etree import ElementTree as ET

import mujoco as m
import numpy as np

from sim import nero_soft_grip_roll as roll


def reference(edge, gap):
    """The bottom film edge spans x=±18 mm at y=-13 mm relative to the patch."""
    offset = 0.003 if edge else 0.0
    distance = roll.R + roll.FILM + gap
    height = np.sqrt(distance**2 - offset**2)
    return height, np.array([0, offset, height]) / distance


def failures(gap, rows):
    flags = set()
    if gap < 0 and not rows:
        flags.add("missing")
    if gap > 0 and rows:
        flags.add("extra")
    for row in rows:
        if not np.isfinite(row).all():
            flags.add("invalid")
        if row[1] <= 0:
            flags.add("direction")
        if max(row[2:]) > 0.001:
            flags.add("point")
    return sorted(flags)


def query(kind, edge, gap):
    height, direction = reference(edge, gap)
    x = roll.H / 2
    template = roll.scene((x, height - roll.R - roll.FILM))
    root = ET.fromstring(
        '<mujoco><option timestep=".0005" integrator="implicitfast" cone="elliptic" impratio="10"/>'
        "<worldbody/><tendon/><deformable/></mujoco>"
    )
    world = root.find("worldbody")
    world.extend(template.find("worldbody")[:3])
    root.find("tendon").extend(template.find("tendon")[:3])
    root.find("deformable").append(template.find("deformable")[0])
    center = roll.CENTER + [x, -0.016 if edge else 0, 0]
    body = ET.SubElement(world, "body", pos=roll.vec(center))
    ET.SubElement(body, "freejoint")
    half = x if kind == "capsule" else 0.0
    ET.SubElement(
        body,
        "geom",
        type=kind,
        size=roll.vec([roll.R, half]) if half else str(roll.R),
        zaxis="1 0 0",
        mass=".055",
        friction=".38 .002 .0001",
        solref=".001 1",
        priority="1",
    )
    model = m.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))
    if m.__version__ != "4.1.0" or model.nv != 15 or model.ntendon != 3 or model.nflex != 1:
        raise ValueError("fixture")
    data = m.MjData(model)
    m.mj_fwdPosition(model, data)
    if data.time or data.warning.number.any():
        raise ValueError("position")
    rows = []
    for c in data.contact:
        if tuple(c.geom) != (0, -1) or tuple(c.flex) != (-1, 0) or c.elem[1] != 0:
            raise ValueError("contact identity")
        delta = c.pos - center
        delta[0] -= np.clip(delta[0], -half, half)
        core = abs(np.linalg.norm(delta) - abs(roll.R + c.dist / 2))
        film = abs(roll.triangle_distance(data.flexvert_xpos, c.pos) - abs(roll.FILM + c.dist / 2))
        rows.append((c.dist, float(c.frame[:3] @ direction), core, film))
    return rows


if __name__ == "__main__":
    for shape in ("sphere", "capsule"):
        for outside in (False, True):
            for microns in (5, 0, -0.000202, -0.5, -5):
                g = microns * 1e-6
                contacts = query(shape, outside, g)
                print(shape, outside, microns, contacts, failures(g, contacts))
