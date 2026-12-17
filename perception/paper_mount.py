"""Static zero-configuration bounds only. Proposed hardware boxes are not plant geometry."""

import math

import mujoco as m
import numpy as np

from perception import paper_coverage
from sim import nero_index, nero_trial

CAMERAS = {"feed_top": (0.0, 0.0, 45.0)}
CAMERAS.update({f"pair_{i}": (0.0, axis, 11.5) for i, axis in enumerate(paper_coverage.OVERLAP)})
CAMERAS.update({f"scan_1_{i}": (-0.30, axis, 11.5) for i, axis in enumerate(paper_coverage.OLD)})


def assembly():
    spec = nero_index.spec()
    ref = spec.compile()
    nero_index.validate(ref)
    for name, (x, y, fovy) in CAMERAS.items():
        spec.worldbody.add_camera(name=name, pos=[x, y, 1.4], fovy=fovy)
    model = spec.compile()
    actual = nero_trial.compiled(model)
    for field, values in nero_trial.compiled(ref).items():
        np.testing.assert_array_equal(actual[field], values)
    for field in ("sensor_objid", "sensor_type", "qpos0", "mesh_vert"):
        np.testing.assert_array_equal(getattr(model, field), getattr(ref, field))
    for name, (x, y, fovy) in CAMERAS.items():
        camera = model.camera(name)
        np.testing.assert_array_equal(camera.pos, [x, y, 1.4])
        np.testing.assert_array_equal(camera.quat, [1, 0, 0, 0])
        np.testing.assert_array_equal(camera.fovy, [fovy])
    return model


def matrix(quat):
    r = np.empty(9)
    m.mju_quat2Mat(r, quat)
    return r.reshape(3, 3)


def boxes(model):
    # Body transforms at joint references, without an MjData or any state updates.
    transforms = [(np.zeros(3), np.eye(3))]
    for i in range(1, model.nbody):
        t, r = transforms[model.body_parentid[i]]
        transforms.append((t + r @ model.body_pos[i], r @ matrix(model.body_quat[i])))
    bounds = []
    for i in range(model.ngeom):
        if model.geom(i).name == "feed_000":
            continue
        t, r = transforms[model.geom_bodyid[i]]
        a = r @ matrix(model.geom_quat[i])
        center = t + r @ model.geom_pos[i] + a @ model.geom_aabb[i, :3]
        half = abs(a) @ model.geom_aabb[i, 3:]
        bounds.append([center - half, center + half])
    return np.asarray(bounds)


def envelope(x, y, z, dx, dy, dz):
    center = np.array([x, y, z])
    half = np.array([dx, dy, dz]) / 2
    return np.array([center - half, center + half])


def gap(a, b):
    return float(np.linalg.norm(np.maximum(0, np.maximum(a[0] - b[1], b[0] - a[1]))))


def bracket():
    # Two overhead rails, two end ties and ceiling hangers, all behind the lens plane.
    return [envelope(x, 0, 1.54, 0.04, 0.90, 0.04) for x in (0.0, -0.30)] + [
        envelope(-0.15, y, z, dx, 0.04, dz)
        for y in (-0.43, 0.43)
        for z, dx, dz in ((1.58, 0.34, 0.04), (1.8, 0.04, 0.40))
    ]


def beam_gap(bounds, x, y, fovy):
    """Lower bound by enclosing each sliced ray bundle in its widest rectangle."""
    gaps = []
    for lo, hi in bounds:
        bottom = max(0.055, lo[2])
        top = min(1.4, hi[2])
        if bottom > top:
            continue
        half = (1.4 - bottom) * math.tan(math.radians(fovy / 2))
        beam = envelope(x, y, (bottom + top) / 2, 3.2 * half, 2 * half, top - bottom)
        gaps.append(gap(beam, [lo, hi]))
    return min(gaps, default=math.inf)


def audit():
    model = assembly()
    plant = boxes(model)
    heads = {key: envelope(x, y, 1.46, 0.08, 0.08, 0.12) for key, (x, y, _) in CAMERAS.items()}
    pairs = {(a, b): gap(u, v) for a, u in heads.items() for b, v in heads.items() if a < b}
    return dict(
        geoms=len(plant),
        cameras=model.ncam,
        sensors=model.nsensor,
        collision=[k for k, v in pairs.items() if v == 0],
        separated=min(v for v in pairs.values() if v > 0),
        plant_gap=min(gap(b, h) for b in plant for h in [*heads.values(), *bracket()]),
        beams={key: beam_gap(plant, *cal) for key, cal in CAMERAS.items()},
    )


if __name__ == "__main__":
    print(audit())
