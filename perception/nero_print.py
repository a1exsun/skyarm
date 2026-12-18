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
    "3824b0f133fd46930c00f9df3cbe2e857c3ad29fea130158e7f5a23830653653",
    "3685d337bc987037cae8b63ef891d357d598151accf928168068498134548bd3",
    "90108da0c547a1f66b92149993b2897b2c3ffa6ee7cbd9b52ed7cc0985915428",
    "e9265692c6177ca5687623eefef77225a877864fde128e67c02695aeebabbebb",
    "f6772a186dd5d4ef607349b9bcfbcb1f48608777c10cebf26bc629769cd8e01b",
    "ecc06eb9d80ccd8a5f65c22c90aa24ccb9b5c33c8139cab54320116438561904",
    "479c69a9ff4b2d8eee8166e8b71ebc4cb08a47143bb7b22ae3f941f1ea98349d",
    "bb4b3f5a9f1d1a02cf34479db00a8d5948f5d07f87b6133e31e5acbc7f768c43",
    "7008cb2be4a7aea8e14659125c102dcabff5adde58064ec6b2c7bdafabb32e0a",
    "a405026c54d253af1421b3b71fef98d0d8333db62b5ce70d250b5f76f0d1a93b",
    "a5395617298e65c0608aa53ef9e29ed3deb8099a107d3c9166e7af1f29759282",
    "1c8a7891b2eda5b4a867c64ae16c89ed87949fd7f26ab92ad390bd822269f904",
    "98ada3a7f1aea00b345cc5198dea2fb146b1f8e000772b1bf02ece49e5a66399",
    "4078d648714e9464e05c047a93a370e5100fb51269d20d109d275bde85c6bf9d",
    "359f0f1acc1b2b8a597960ac4282047fdb160be21c1a3460dfde7b5d4bcd687c",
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
