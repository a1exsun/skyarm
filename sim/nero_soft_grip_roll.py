"""Static r01 garment geometry. No stepping, state overrides or drive commands."""

from xml.etree import ElementTree as ET

import mujoco as m
import numpy as np

from sim import nero

R = 0.030
H = 0.070
FILM = 0.0005
LOAD = 0.220
CENTER = np.array([-0.12, 0, 0.0382])


def vec(x):
    return " ".join(map(str, np.ravel(x)))


def skin():
    dims = (9, 3, 3)
    keys = [p for p in np.ndindex(10, 4, 4) if any(i in (0, n) for i, n in zip(p, dims, strict=True))]
    points = (np.array(keys) / dims - 0.5) * [0.359, 0.083, 0.075]
    faces = []
    for axis, n in enumerate(dims):
        a, b = (axis + 1) % 3, (axis + 2) % 3
        for side, i, j in np.ndindex(2, dims[a], dims[b]):
            q = []
            for u, v in ((0, 0), (1, 0), (1, 1), (0, 1)):
                p = [0] * 3
                p[axis], p[a], p[b] = side * n, i + u, j + v
                q.append(keys.index(tuple(p)))
            if not side:
                q.reverse()
            faces.extend([q[:3], [q[0], *q[2:]]])
    return points, np.array(faces)


def sections():
    """Fit the two moments of a uniform capsule by symmetric section quadrature."""
    length = 4 * H
    f = 4 * R / (3 * length + 4 * R)
    xx = (1 - f) * length**2 / 12 + f * (length**2 / 4 + 3 * length * R / 8 + R**2 / 5)
    yy = (1 - f) * R**2 / 4 + f * R**2 / 5
    end = (xx / H**2 - 0.5) / 8
    masses = LOAD * np.array([end, 0.25, 0.5 - 2 * end, 0.25, end])
    return masses, masses[:, None] * [2 * yy, yy, yy]


def links():
    angle = np.arange(6) * np.pi / 3
    ring = 0.018 * np.column_stack((np.zeros(6), np.cos(angle), np.sin(angle)))
    for i, a in enumerate(ring):
        for offset in (-1, 0, 1):
            j = (i + offset) % 6
            b = ring[j]
            yield i, j, a, b, b - a + [H, 0, 0]


def stiffness():
    rows = []
    for _, _, _, b, d in links():
        e = d / np.linalg.norm(d)
        rows.append(np.r_[e, np.cross(b, e)])
    j = np.array(rows)
    return 50 * j.T @ j


def spring(group, one, two, length, k, damping):
    tendon = ET.SubElement(group, "spatial", springlength=str(length), stiffness=str(k), damping=str(damping))
    for name in (one, two):
        ET.SubElement(tendon, "site", site=name)


def scene(patch=None):
    root = ET.fromstring('<mujoco><option timestep=".0005"/><worldbody/><tendon/><deformable/></mujoco>')
    world, group, flexes = list(root)[1:]
    if patch is None:
        points, faces = skin()
    else:
        x, gap = patch
        points = np.array([[-0.018, -0.013, 0], [0.018, -0.013, 0], [0, 0.017, 0]]) + [x, 0, R + FILM + gap]
        faces = np.array([[0, 1, 2]])
    for i, p in enumerate(points):
        name = f"film{i}"
        body = ET.SubElement(world, "body", name=name, pos=vec(CENTER + p))
        ET.SubElement(body, "inertial", mass=str(0.020 / len(points)), pos="0 0 0", diaginertia="1e-8 1e-8 1e-8")
        for axis in np.eye(3):
            ET.SubElement(body, "joint", type="slide", axis=vec(axis))
        ET.SubElement(body, "site", name=name, size=".0001")
    edges = {tuple(sorted((a, b))) for f in faces for a, b in zip(f, np.roll(f, 1), strict=True)}
    for i, j in sorted(edges):
        spring(group, f"film{i}", f"film{j}", np.linalg.norm(points[i] - points[j]), 250, 0.16)
    masses, inertia = sections()
    for k in range(5):
        body = ET.SubElement(world, "body", name=f"roll{k}", pos=vec(CENTER + [(k - 2) * H, 0, 0]))
        ET.SubElement(body, "freejoint")
        ET.SubElement(body, "inertial", mass=str(masses[k]), pos="0 0 0", diaginertia=vec(inertia[k]))
        for i, j, a, _, d in links():
            if j == i:
                ET.SubElement(body, "site", pos=vec(a), name=f"s{k}_{i}", size=".0001")
            if k:
                spring(group, f"s{k - 1}_{i}", f"s{k}_{j}", np.linalg.norm(d), 50, 0.01)
    for name, count, radius, dim, elements in (
        ("film", len(points), FILM, 2, faces),
        ("roll", 5, R, 1, [[i, i + 1] for i in range(4)]),
    ):
        flex = ET.SubElement(
            flexes,
            "flex",
            name=name,
            dim=str(dim),
            radius=str(radius),
            body=" ".join(f"{name}{i}" for i in range(count)),
            element=vec(elements),
        )
        ET.SubElement(flex, "edge", damping=".02")
        ET.SubElement(flex, "contact", selfcollide="auto", friction=".38 .002 .0001", priority="1", solref=".001 1")
    return root


def assembly(span):
    root = scene()
    world = root.find("worldbody")
    ET.SubElement(world, "geom", type="box", pos="-9.5 0 -.02", size="10.5 .36 .02", name="feed_belt")
    mounts = {}
    for side, y in zip(nero.SIDES, (span, -span), strict=True):
        mounts[side] = ((0, y, 0.15), nero.MOUNTS[side][1])
        ET.SubElement(world, "geom", type="box", pos=f"0 {y} -.425", size=".065 .065 .575")
    return nero.build(ET.tostring(root, encoding="unicode"), mounts).compile()


def position(model):
    if m.__version__ != "4.1.0":
        raise ValueError("engine version")
    if model.opt.integrator != m.mjtIntegrator.mjINT_IMPLICITFAST or model.opt.timestep != 0.0005:
        raise ValueError("options")
    np.testing.assert_array_equal(model.flex_dim, [2, 1])
    np.testing.assert_allclose(model.flex_radius, [FILM, R])
    data = m.MjData(model)
    m.mj_fwdPosition(model, data)
    return data


def triangle_distance(t, p):
    edges = np.roll(t, -1, axis=0) - t
    delta = p - t
    cross = np.cross(edges, delta)[:, 2]
    if min(cross) >= 0 or max(cross) <= 0:
        return abs(delta[0, 2])
    ratio = np.clip((edges * delta).sum(1) / (edges * edges).sum(1), 0, 1)
    return np.linalg.norm(delta - ratio[:, None] * edges, axis=1).min()


def local(x, gap):
    root = scene((x, gap))
    root.find("option").attrib.update(integrator="implicitfast", cone="elliptic", impratio="10")
    model = m.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))
    data = position(model)
    rows = []
    points = data.flexvert_xpos
    for c in data.contact:
        if set(c.flex) != {0, 1}:
            raise ValueError("unexpected contact")
        side = int(c.flex[0])
        i = int(c.elem[1 - side])
        if i < 0 or c.elem[side] != 0:
            raise ValueError("missing segment")
        a, b = points[3 + i : 5 + i]
        q = a + np.clip((c.pos - a) @ (b - a) / H**2, 0, 1) * (b - a)
        d1 = triangle_distance(points[:3], c.pos)
        d2 = np.linalg.norm(c.pos - q)
        err = max(abs(d1 - abs(FILM + c.dist / 2)), abs(d2 - abs(R + c.dist / 2)))
        rows.append(
            (
                i,
                round(c.dist * 1e6, 6),
                round((2 * side - 1) * c.frame[2], 8),
                round(err * 1000, 8),
                np.round((c.pos - CENTER) * 1000, 6).tolist(),
            )
        )
    return rows


if __name__ == "__main__":
    print(sections(), np.diag(stiffness()), np.linalg.eigvalsh(stiffness()))
    for span in (0.45, 0.64):
        model = assembly(span)
        data = position(model)
        print(
            span,
            model.nv,
            model.ntendon,
            model.flex_vertnum,
            model.flex_elemnum,
            data.ncon,
            data.flexvert_xpos[:, 2].min(),
            np.max(abs(data.ten_length[:450] - model.tendon_lengthspring[:450, 0])),
            [sum(model.body(f"{name}{i}").mass[0] for i in range(n)) for name, n in (("film", 128), ("roll", 5))],
            data.warning.number.sum(),
        )
    for x in (H / 2, 0, 2 * H):
        for gap in (5, 0.5, 0, -0.5, -5, -500):
            print(x, gap, local(x, gap * 1e-6))
