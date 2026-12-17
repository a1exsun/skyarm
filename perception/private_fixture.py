"""Custodian-only static assembly. Never import from an operator or an observation policy."""

import hashlib
import json
import math
import re
from xml.etree import ElementTree as ET

import mujoco as m
import numpy as np
import zxingcpp

from perception import feed_read, labels
from sim import nero_index, nero_transfer, nero_trial


def require(ok):
    if not ok:
        raise ValueError("invalid private fixture")


def digest(value):
    return hashlib.sha256(
        json.dumps(value, sort_keys=True, separators=(",", ":"), allow_nan=False).encode()
    ).hexdigest()


def paper(text):
    """Canonical raw RGB, row-major, no metadata or source paths."""
    pixels = np.full((512, 512, 3), 255, np.uint8)
    pixels[:10, :10] = (160, 30, 30)
    pixels[:10, -10:] = (30, 160, 30)
    pixels[-10:, :10] = (30, 30, 160)
    if text is not None:
        require(type(text) is str and re.fullmatch("SA[0-9]{8}", text))
        symbol = zxingcpp.create_barcode(text, zxingcpp.BarcodeFormat.QRCode)
        pattern = np.asarray(symbol.to_image(scale=16))
        require(pattern.shape == (464, 464))
        pixels[24:-24, 24:-24] = pattern[:, :, None]
    return pixels.tobytes()


def inspect_paper(raw):
    """Decode without expected text. Require canonical upright, unmirrored pixels, including unused slots."""
    require(type(raw) is bytes and len(raw) == 512 * 512 * 3)
    pixels = np.frombuffer(raw, np.uint8).reshape(512, 512, 3)
    codes = zxingcpp.read_barcodes(pixels, return_errors=True)
    require(len(codes) <= 1)
    text = None
    if codes:
        code = codes[0]
        require(code.valid and code.rotation == 0 and code.format == zxingcpp.BarcodeFormat.QRCode)
        text = code.text
    require(raw == paper(text))
    return text


def geometry(layout):
    """Geometry-only input in integer millimetres and degrees. No payload-dependent fitting."""
    require(type(layout) is dict and set(layout) == {"x", "y", "yaw", "up", "turn", "shift", "first"})
    require(all(type(v) is int for k, v in layout.items() if k != "up"))
    face = layout["up"]
    require(type(face) is str and face in labels.FACES)
    x, y, yaw, turn, shift, first = (layout[k] for k in ("x", "y", "yaw", "turn", "shift", "first"))
    require(-800 <= x <= -450 and abs(y) <= 290 and -180 <= yaw < 180)
    require(turn in range(4) and abs(shift) <= 15 and first in (0, 1))
    u, v, n = labels.face_frame(face)
    c, s = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
    rotation = np.stack([c * u - s * v, s * u + c * v, n])
    quat = np.empty(4)
    m.mju_mat2Quat(quat, rotation.ravel())
    for _ in range(turn):
        u, v = v, -u
    quads = []
    for offset in (-0.0145, 0.0145):
        center = 0.0301 * n + offset * u + shift * 0.001 * v
        vertices = center + 0.014 * np.stack([-u + v, u + v, u - v, -u - v])
        world = vertices @ rotation.T
        require(np.max(abs(vertices @ np.stack([u, v]).T)) <= 0.029501 and np.allclose(world[:, 2], 0.0301))
        quads.append(vertices.tolist())
    return dict(position=[x / 1000, y / 1000, 0.0302], quaternion=quat.tolist(), vertices=quads)


def prepare(layout, identity, salt, texts):
    geom = geometry(layout)
    require(type(identity) is str and re.fullmatch("[0-9a-f]{32}", identity))
    require(type(salt) is bytes and len(salt) == 32)
    require(
        type(texts) is list and len(texts) <= 2 and all(type(t) is str for t in texts) and texts == sorted(set(texts))
    )
    slots = texts + [None] * (2 - len(texts))
    if layout["first"]:
        slots.reverse()
    raw = tuple(paper(t) for t in slots)
    require([inspect_paper(b) for b in raw] == slots)
    manifest = dict(
        version="nero-private-v1",
        identity=identity,
        salt=salt.hex(),
        layout=layout.copy(),
        geometry=geom,
        size_mm=[60] * 3,
        mass_g=180,
        friction=[0.52, 0.003, 0.0001],
        solref=[0.004, 1],
        priority=1,
        stock=nero_transfer.nero.MANIFEST,
        scene=hashlib.sha256(nero_index.scene().encode()).hexdigest(),
        mounts=nero_transfer.MOUNTS.copy(),
        cameras=feed_read.CAMERAS.copy(),
        z_mm=1400,
        fovy=[45, 11.5],
        paper_mm=28,
        pixel_format="512x512-RGB8",
        raw_sha256=[hashlib.sha256(b).hexdigest() for b in raw],
    )
    return manifest, raw


def verify(key, manifest, raw):
    require(type(manifest) is dict and digest(manifest) == key and type(raw) is tuple and len(raw) == 2)
    texts = sorted(t for b in raw if (t := inspect_paper(b)) is not None)
    canonical, images = prepare(manifest["layout"], manifest["identity"], bytes.fromhex(manifest["salt"]), texts)
    require(digest(canonical) == key and images == raw)
    return texts


def verify_repeat(pair):
    require(len(pair) == 2)
    first, second = [verify(*item) for item in pair]
    a, b = (item[1] for item in pair)
    require(len(first) == 1 and first == second and a["identity"] != b["identity"] and a["salt"] != b["salt"])
    require(a["geometry"]["position"] != b["geometry"]["position"])
    return first


def mount(spec, body, vertices, raw, index):
    name = f"feed_000_paper_{index}"
    spec.add_texture(
        name=name, type=m.mjtTexture.mjTEXTURE_2D, width=512, height=512, nchannel=3, data=np.frombuffer(raw, np.uint8)
    )
    mat = spec.add_material(name=name, specular=0)
    mat.textures[m.mjtTextureRole.mjTEXROLE_RGB] = name
    mesh = spec.add_mesh(name=name)
    mesh.uservert = np.asarray(vertices).ravel()
    mesh.usertexcoord = [0, 0, 1, 0, 1, 1, 0, 1]
    mesh.userface = [0, 3, 2, 0, 2, 1]
    mesh.inertia = m.mjtMeshInertia.mjMESH_INERTIA_SHELL
    body.add_geom(
        name=name, type=m.mjtGeom.mjGEOM_MESH, meshname=name, material=name, contype=0, conaffinity=0, mass=0, density=0
    )


def build(key, manifest, raw):
    """Private assembly owner only. Return the J02-style plain initial XML and compiled model."""
    verify(key, manifest, raw)
    geom = geometry(manifest["layout"])
    root = ET.fromstring(nero_transfer.scene("left"))
    world = root.find("worldbody")
    source = world.find("body")
    source.set("pos", " ".join(map(str, geom["position"])))
    source.set("quat", " ".join(map(str, geom["quaternion"])))
    ET.SubElement(world, "camera", name="feed_top", pos="0 0 1.4", fovy="45")
    initial = ET.tostring(root, encoding="unicode")
    reference = nero_index.spec().compile()
    nero_index.validate(reference)
    assembly = nero_index.spec()
    parcel = assembly.body("feed_000")
    parcel.pos = np.fromstring(source.get("pos"), sep=" ")
    parcel.quat = np.fromstring(source.get("quat"), sep=" ")
    assembly.worldbody.add_camera(name="feed_top", pos=[0, 0, 1.4], fovy=45)
    model = assembly.compile()
    baseline = nero_transfer.nero.build(initial, nero_transfer.MOUNTS).compile()
    for key, want in nero_trial.compiled(reference).items():
        actual = getattr(model, key, None)
        if key.startswith("name_"):
            continue
        if key in ("body_pos", "body_quat", "body_invweight0"):
            want = want.copy()
            want[reference.body("feed_000").id] = getattr(baseline, key)[baseline.body("feed_000").id]
        if key in ("dof_M0", "dof_invweight0"):
            want = want.copy()
            want[1:7] = getattr(baseline, key)[:6]
        np.testing.assert_array_equal(actual, want, err_msg=key)
    expected = reference.qpos0.copy()
    expected[1:8] = baseline.qpos0[:7]
    np.testing.assert_array_equal(model.qpos0, expected)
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
        np.testing.assert_array_equal(getattr(model.opt, key), getattr(reference.opt, key))
    for key in ("sensor_type", "sensor_objid", "cam_pos", "cam_quat", "cam_fovy"):
        np.testing.assert_array_equal(
            getattr(model, key), getattr(reference if key.startswith("sensor") else baseline, key)
        )
    for camera, (x, y) in feed_read.CAMERAS.items():
        assembly.worldbody.add_camera(name=camera, pos=[x, y, 1.4], fovy=11.5)
    for i, vertices in enumerate(geom["vertices"]):
        mount(assembly, parcel, vertices, raw[i], i)
    actual = assembly.compile()
    paper = [actual.geom(f"feed_000_paper_{i}").id for i in range(2)]
    if (
        actual.ngeom != model.ngeom + 2
        or actual.ncam != 7
        or actual.geom_contype[paper].any()
        or actual.geom_conaffinity[paper].any()
    ):
        raise ValueError("invalid visual layer")
    physical = np.delete(np.arange(actual.ngeom), paper)
    compiled = nero_trial.compiled(actual)
    for key, want in nero_trial.compiled(model).items():
        value = compiled[key]
        if key.startswith("geom_"):
            value = value[physical]
        if key == "dof_length":
            want = want.copy()
            want[4:7] = max(want[4], max(np.linalg.norm(actual.geom_pos[paper], axis=1) + actual.geom_rbound[paper]))
            np.testing.assert_allclose(value[4:7], want[4:7], rtol=0, atol=2e-17)
            value = np.delete(value, [4, 5, 6])
            want = np.delete(want, [4, 5, 6])
        if key == "body_geomadr":
            value = np.where(value < 0, value, np.searchsorted(physical, value))
        if key == "body_geomnum":
            value = np.bincount(actual.geom_bodyid[physical], minlength=model.nbody)
        np.testing.assert_array_equal(value, want, err_msg=key)
    for key in ("sensor_type", "sensor_objid", "qpos0", "mesh_vert"):
        np.testing.assert_array_equal(getattr(actual, key)[: len(getattr(model, key))], getattr(model, key))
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
        np.testing.assert_array_equal(getattr(actual.opt, key), getattr(reference.opt, key))
    for i, p in enumerate(paper):
        texture = actual.tex(f"feed_000_paper_{i}").id
        require(actual.geom_bodyid[p] == actual.body("feed_000").id)
        material = actual.geom_matid[p]
        require(material >= 0 and actual.mat_texid[material, m.mjtTextureRole.mjTEXROLE_RGB] == texture)
        require((actual.tex_width[texture], actual.tex_height[texture], actual.tex_nchannel[texture]) == (512, 512, 3))
        address = actual.tex_adr[texture]
        require(actual.tex_data[address : address + len(raw[i])].tobytes() == raw[i])
        mesh = actual.geom_dataid[p]
        start = actual.mesh_vertadr[mesh]
        verts = actual.mesh_vert[start : start + 4]
        rotation = np.empty(9)
        m.mju_quat2Mat(rotation, actual.geom_quat[p])
        local = verts @ rotation.reshape(3, 3).T + actual.geom_pos[p]
        np.testing.assert_allclose(local, geom["vertices"][i], atol=1e-8, rtol=0)
        start = actual.mesh_texcoordadr[mesh]
        np.testing.assert_array_equal(actual.mesh_texcoord[start : start + 4], [[0, 0], [1, 0], [1, 1], [0, 1]])
    return initial, actual


def verify_domain(candidates, store):
    """Before freeze, require identical layout frequencies for every payload, role and repeat position."""
    require(type(store) is dict and type(candidates) is list and candidates)
    groups = {}
    identities = set()
    salts = set()
    keys = set()
    for item in candidates:
        require(type(item) is dict and set(item) == {"kind", "fixtures", "texts"})
        kind = item["kind"]
        require(kind in ("normal", "wrong", "reject", "unlisted", "conflict", "blank", "repeat"))
        require(type(item["fixtures"]) is list and len(item["fixtures"]) == 1 + (kind == "repeat"))
        pair = []
        for slot, key in enumerate(item["fixtures"]):
            require(key in store and key not in keys)
            keys.add(key)
            manifest, raw = store[key]
            require(manifest["identity"] not in identities and manifest["salt"] not in salts)
            identities.add(manifest["identity"])
            salts.add(manifest["salt"])
            pair.append((key, manifest, raw))
            texts = verify(key, manifest, raw)
            require(item["texts"] == texts and len(texts) == {"blank": 0, "conflict": 2}.get(kind, 1))
            group = groups.setdefault((kind, tuple(texts), slot), {})
            layout = digest(manifest["layout"])
            group[layout] = group.get(layout, 0) + 1
        if kind == "repeat":
            verify_repeat(pair)
    require(keys == set(store))
    base = next(iter(groups.values()))
    total = sum(base.values())
    for group in groups.values():
        require(group.keys() == base.keys())
        count = sum(group.values())
        require(all(group[k] * total == base[k] * count for k in base))
