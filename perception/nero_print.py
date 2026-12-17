"""Fixed artwork and precompile-only visual geometry for an ordinary rigid parcel."""

import hashlib
import io
from pathlib import Path

import mujoco as m
import numpy as np
from PIL import Image

from perception.labels import face_frame

HASHES = (
    "1f47bc1afd84ea544742d11c9cd3b7334c3d453d793528b7824e908e9b37f6c9",
    "e939ffc5dedbf2f5ab6809b2461a72e663adb6c97f5be182d7ca2814f6ac14c9",
    "0ec2128908f50d979d3455dfdfe2c70c02776c610a24f681d7c471aafd9cb4ba",
    "fcfc7ea8d8fe5cdfbb1614c62bfbf9a3681a7ac6ecb6153530bf97ca2c151d4b",
)


def artwork(index, raw):
    if type(index) is not int or not 0 <= index < len(HASHES) or hashlib.sha256(raw).hexdigest() != HASHES[index]:
        raise ValueError("unregistered print")
    with Image.open(io.BytesIO(raw)) as image:
        if image.mode != "RGB" or image.size != (512, 512):
            raise ValueError("invalid paper")
        return np.asarray(image)


def source(index):
    if type(index) is not int or not 0 <= index < len(HASHES):
        raise ValueError("unknown print")
    path = Path(__file__).resolve().parent / "prints" / f"{index}.png"
    if path.resolve() != path:
        raise ValueError("redirected source")
    return artwork(index, path.read_bytes())


def corners(half, face, offset):
    u, v, n = face_frame(face)
    if not np.isfinite(offset) or abs(offset) + 0.035 > abs(u) @ half or 0.035 > abs(v) @ half:
        raise ValueError("paper outside face")
    center = n * (abs(n) @ half + 0.0001) + offset * u
    return center + 0.035 * np.array([-u + v, u + v, u - v, -u - v])


def mount(spec, body, half, prints):
    """prints consists of (source index, local face, horizontal offset in metres)."""
    for i, (index, face, offset) in enumerate(prints):
        name = f"{body.name}_paper_{i}"
        vertices = corners(half, face, offset)
        pixels = source(index)
        spec.add_texture(
            name=name, type=m.mjtTexture.mjTEXTURE_2D, width=512, height=512, nchannel=3, data=pixels.ravel()
        )
        mat = spec.add_material(name=name, specular=0)
        mat.textures[m.mjtTextureRole.mjTEXROLE_RGB] = name
        mesh = spec.add_mesh(name=name)
        mesh.uservert = vertices.ravel()
        mesh.usertexcoord = [0, 0, 1, 0, 1, 1, 0, 1]
        mesh.userface = [0, 3, 2, 0, 2, 1]
        mesh.inertia = m.mjtMeshInertia.mjMESH_INERTIA_SHELL
        body.add_geom(
            name=name,
            type=m.mjtGeom.mjGEOM_MESH,
            meshname=name,
            material=name,
            contype=0,
            conaffinity=0,
            mass=0,
            density=0,
        )
