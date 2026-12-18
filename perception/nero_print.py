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
    "f59e7f9a9f3ad0a5accd8b19fbfd4cd020c330dd50e0a19e59f4d2f531166aa8",
    "e7b42b7af06d4a86f25d07e112b083a6886b606b99e9448a11f8254d51325364",
    "05d2190072a021ac72f5a94ccace54af493d8f72b43502890b796db475079ab2",
    "41bf516c42a4c7fd0d3a3e8f90cfb259063993b457cbd5e0a10042d52f8efb97",
    "ec525dcf6557d6c362ab07570875ff4ecc1c23eecd36e641b9fd7b4b75c97bdd",
    "aa0dd20284b5e56c89797b55cafa2a6348a9e62785c19649059865fe0ad3574e",
    "099797cc9310a872c26549b8783f596e582faeaccc21d60ef68bcc40cd5ac73d",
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
