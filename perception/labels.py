"""Synthetic shipping labels and the MjSpec hook that puts one on a box face.

Numbers carry no destination: routing lives in a separate table (see router.py) that the decoder never sees.
"""

import pathlib

import mujoco
import numpy as np
import zxingcpp
from PIL import Image, ImageDraw, ImageFont

PX = 512  # label texture edge in pixels
FORMATS = {"qr": zxingcpp.BarcodeFormat.QRCode, "code128": zxingcpp.BarcodeFormat.Code128}

# Face frames agreed with sim (coordinator msg_65ad46610bb8): origin at face centre, +u = print right,
# +v = print up, u x v = outward normal. Offsets are metres along (u, v).
FACES = {
    "+z": ((1, 0, 0), (0, 1, 0)),
    "-z": ((1, 0, 0), (0, -1, 0)),
    "+x": ((0, 1, 0), (0, 0, 1)),
    "-x": ((0, -1, 0), (0, 0, 1)),
    "+y": ((-1, 0, 0), (0, 0, 1)),
    "-y": ((1, 0, 0), (0, 0, 1)),
}


def new_id(rng):
    """Synthetic parcel number: SA + 8 random digits, nothing derived from the destination."""
    return f"SA{rng.integers(0, 10**8):08d}"


def face_frame(face):
    u, v = (np.array(a, float) for a in FACES[face])
    return u, v, np.cross(u, v)


def _symbol(text, fmt, width):
    """Black-on-white symbol scaled by an integer factor so every module keeps a crisp edge."""
    sym = np.array(zxingcpp.create_barcode(text, FORMATS[fmt]).to_image(scale=1))
    k = max(1, width // sym.shape[1])
    img = Image.fromarray(sym).resize((sym.shape[1] * k, sym.shape[0] * k), Image.NEAREST)
    if fmt == "code128":  # linear symbol: stretch bars to a readable height
        img = img.resize((img.width, PX * 2 // 5), Image.NEAREST)
    return img


def make_label(path, text=None, fmt="qr", smudge=0.0, rng=None, corner_marks=False, headline=False):
    """Write a PNG label. text=None gives a blank label. smudge is the fraction of symbol area to blot (0..1).
    headline prints the number large across the top, as a carrier label prints its tracking number, in place of the
    small "SKYARM SYNTHETIC" header.

    corner_marks adds red/green/blue squares at the print top-left/top-right/bottom-left for orientation tests.
    """
    img = Image.new("RGB", (PX, PX), "white")
    draw = ImageDraw.Draw(img)
    draw.rectangle((2, 2, PX - 3, PX - 3), outline="black", width=4)
    font = ImageFont.load_default(size=30)
    if headline and text is not None:
        draw.text((PX // 2, 60), text, fill="black", font=ImageFont.load_default(size=78), anchor="mm")
    else:
        draw.text((24, 16), "SKYARM SYNTHETIC", fill="black", font=font)
    if text is not None:
        sym = _symbol(text, fmt, PX - 48 if fmt == "code128" else PX * 3 // 5)
        x0, y0 = (PX - sym.width) // 2, (PX - sym.height) // 2 + 10
        img.paste(sym, (x0, y0))
        draw.text((24, PX - 56), text, fill="black", font=font)
        if smudge > 0:
            rng = rng or np.random.default_rng(0)
            area, done = sym.width * sym.height * smudge, 0.0
            while done < area:
                r = rng.uniform(0.04, 0.12) * sym.width
                cx, cy = x0 + rng.uniform(0, sym.width), y0 + rng.uniform(0, sym.height)
                draw.ellipse((cx - r, cy - r, cx + r, cy + r), fill=(70, 55, 40))
                done += np.pi * r * r
    if corner_marks:
        for box, c in [((0, 0), "red"), ((PX - 64, 0), "green"), ((0, PX - 64), "blue")]:
            draw.rectangle((*box, box[0] + 63, box[1] + 63), fill=c)
    path = pathlib.Path(path)
    img.save(path)
    return path


def add_label(spec, body, half, face, png, side, offset=(0.0, 0.0), name=None, specular=0.3, lift=4e-4):
    """Add a textured quad for one label to `body` (a box with half-sizes `half`) on `face`.

    Visual only: contype/conaffinity 0 and zero density, so physics is unchanged. Texture (0,0) is the print
    top-left, mapped to centre - u*s/2 + v*s/2, so the print reads upright when viewed from outside with +v up.
    """
    name = name or f"{body.name}_label{len(spec.meshes)}"
    u, v, n = face_frame(face)
    c = n * (np.abs(n) @ np.asarray(half, float) + lift) + u * offset[0] + v * offset[1]
    r = side / 2
    corners = [c - r * u + r * v, c + r * u + r * v, c + r * u - r * v, c - r * u - r * v]  # TL TR BR BL
    spec.add_texture(name=name, type=mujoco.mjtTexture.mjTEXTURE_2D, file=str(pathlib.Path(png).resolve()))
    mat = spec.add_material(name=name, specular=specular)
    mat.textures[mujoco.mjtTextureRole.mjTEXROLE_RGB] = name
    mesh = spec.add_mesh(name=name)
    mesh.uservert = np.array(corners).ravel()
    mesh.usertexcoord = [0, 0, 1, 0, 1, 1, 0, 1]
    mesh.userface = [0, 3, 2, 0, 2, 1]
    mesh.inertia = mujoco.mjtMeshInertia.mjMESH_INERTIA_SHELL
    return body.add_geom(
        name=name, type=mujoco.mjtGeom.mjGEOM_MESH, meshname=name, material=name, contype=0, conaffinity=0, density=0
    )
