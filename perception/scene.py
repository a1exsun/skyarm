"""Standalone mini scene for label imaging tests. Not the station: no arms, no physics stepping.

World: right-handed, metres, Z up, belt top at z=0.75. Cameras follow MuJoCo (look along -z, +y is image up).
"""

import mujoco
import numpy as np

from perception.labels import add_label, face_frame

BELT_Z = 0.75
LIFT_Z = BELT_Z + 0.35  # parcel bottom when held over the bottom scanner
W, H = 1920, 1440
# name: (pos, xyaxes, fovy). Placed by the perception.sweep rule: module px = module_m * f_px / depth * cos(tilt)
# >= 2.5 for a 110 mm Code128 (0.64 mm module) on every SIZES box; see README "触发式扫码参数".
CAMERAS = {
    "top": ((0, 0, BELT_Z + 0.65), (1, 0, 0, 0, 1, 0), 32),
    "scan_bottom": ((0, 0, BELT_Z), (1, 0, 0, 0, -1, 0), 45),
    "scan_side": ((0, -0.55, BELT_Z + 0.1), (1, 0, 0, 0, 0, 1), 30),
}


def add_parcel(spec, name, size, mass, labels=(), pos=(0, 0, 0), quat=(1, 0, 0, 0), rgba=(0.76, 0.6, 0.42, 1)):
    """Same call shape as sim/scene.py's planned add_parcel. size = full edge lengths in metres.

    labels: (face, png_path, side_m, (u, v) offset_m[, extra add_label kwargs]). Body is static here; the station
    adds a freejoint.
    """
    half = np.asarray(size, float) / 2
    body = spec.worldbody.add_body(name=name, pos=pos, quat=quat)
    body.add_geom(name=name, type=mujoco.mjtGeom.mjGEOM_BOX, size=half, mass=mass, rgba=rgba)
    for i, (face, png, side, off, *kw) in enumerate(labels):
        add_label(spec, body, half, face, png, side, off, name=f"{name}_l{i}", **(kw[0] if kw else {}))
    return body


def build(size, labels, pos, quat=(1, 0, 0, 0), belt=True, occluders=(), cameras=None):
    """occluders: (face, (u, v), (w, h)[, alpha]) patches 3 mm off that face, in the parcel frame. Without alpha: an
    opaque grey plate (suction cup, finger). With alpha < 1: a white self-lit translucent patch, i.e. the lamp's
    specular reflection on a glossy sleeve (shortcut: MuJoCo's Phong highlight does not lift black ink enough).
    cameras: override of CAMERAS (same shape), e.g. for working-distance sweeps."""
    spec = mujoco.MjSpec()
    spec.visual.global_.offwidth, spec.visual.global_.offheight = W, H
    spec.visual.headlight.ambient = [0.35, 0.35, 0.35]
    spec.visual.headlight.diffuse = [0.4, 0.4, 0.4]
    w = spec.worldbody
    w.add_light(pos=[0.3, -0.3, BELT_Z + 2], dir=[-0.15, 0.15, -1], diffuse=[0.5, 0.5, 0.5])
    w.add_light(pos=[0, -0.3, BELT_Z - 0.3], dir=[0, 0.3, 1], diffuse=[0.4, 0.4, 0.4])  # scanner ring light
    if belt:
        w.add_geom(type=mujoco.mjtGeom.mjGEOM_BOX, size=[1, 0.3, 0.02], pos=[0, 0, BELT_Z - 0.02], rgba=[0.2] * 3 + [1])
    for name, (p, xy, fovy) in (cameras or CAMERAS).items():
        w.add_camera(name=name, pos=p, xyaxes=xy, fovy=fovy)
    body = add_parcel(spec, "parcel", size, 1.0, labels, pos, quat)
    half = np.asarray(size, float) / 2
    for i, (face, (ou, ov), (pw, ph), *alpha) in enumerate(occluders):
        u, v, n = face_frame(face)
        c = n * (np.abs(n) @ half + 0.003) + u * ou + v * ov
        rot = np.column_stack([u, v, n])
        q = np.zeros(4)
        mujoco.mju_mat2Quat(q, rot.ravel())
        rgba = [1, 1, 1, alpha[0]] if alpha else [0.35, 0.37, 0.4, 1]
        spec.add_material(name=f"occ{i}", rgba=rgba, emission=1 if alpha else 0)
        body.add_geom(
            name=f"occ{i}", type=mujoco.mjtGeom.mjGEOM_BOX, size=[pw / 2, ph / 2, 0.002], pos=c, quat=q,
            material=f"occ{i}", contype=0, conaffinity=0, density=0,
        )  # fmt: skip
    model = spec.compile()
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    return model, data


def render(model, data, cameras, noise=0.0, rng=None):
    """RGB frames per camera; noise is the std of additive Gaussian sensor noise in 8-bit counts."""
    out = {}
    with mujoco.Renderer(model, H, W) as r:
        for cam in cameras:
            r.update_scene(data, cam)
            rgb = r.render()
            if noise:
                rgb = np.clip(rgb + (rng or np.random.default_rng(0)).normal(0, noise, rgb.shape), 0, 255)
                rgb = rgb.astype(np.uint8)
            out[cam] = rgb
    return out
