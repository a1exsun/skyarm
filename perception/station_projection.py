"""C4 pinhole bounds in millimetres. No renderer, station imports or image resampling."""

import itertools
import json

import numpy as np

RES = np.array([3840, 2880])
MODULE = 70 * 3 / 512  # SA + eight digits, three texture pixels per narrow bar
ANGLES = (0, 90, 180, 270)
# Centre translation in world axes, roll/pitch/yaw errors in degrees.
ERRORS = np.array([(0,) * 6, *itertools.product(*[(-d, d) for d in (5, 5, 5, 2, 2, 3)])])
SIGNS = np.array(list(itertools.product((-1, 1), repeat=2)))


def rotation(errors, yaw):
    """Local x, then y, then world z."""
    a, b, c = np.radians(errors[:, 3:] + [0, 0, yaw]).T
    x, y, z = np.cos([a, b, c])
    u, v, w = np.sin([a, b, c])
    return np.array(
        [
            [y * z, u * v * z - x * w, x * v * z + u * w],
            [y * w, u * v * w + x * z, x * v * w - u * z],
            [-v, u * y, x * y],
        ]
    ).transpose(2, 0, 1)


def project(camera, fovy, yaw, *, axis=400, errors=ERRORS):
    """Check a whole face and its 0.6 mm raised print plane, including every legal label offset."""
    rot = rotation(errors, yaw)
    centre = errors[:, :3] + [0, 0, 500]
    if camera == "bottom":
        # Image right, up, forward. The bottom camera is 1 mm above belt datum.
        view = np.array([[0, 1, 0], [1, 0, 0], [0, 0, 1]])
        eye = [0, 0, 1]
        normal = np.array([0, 0, -1])
        half = [175, 125]
        axes = np.eye(3)[:2]
    elif camera == "side":
        view = np.array([[1, 0, 0], [0, 0, 1], [0, -1, 0]])
        eye = [0, 550, axis]
        normal = np.array([[0, 1, 0], [1, 0, 0], [0, -1, 0], [-1, 0, 0]])[ANGLES.index(yaw)]
        half = [175 if normal[1] else 125, 100]
        axes = np.array([[normal[1], -normal[0], 0], [0, 0, 1]])
    else:
        raise ValueError(camera)
    corners = (SIGNS * half) @ axes
    distance = np.abs(normal) @ [175, 125, 100]
    local = np.vstack([corners + normal * (distance + lift) for lift in (0, 0.6)])
    xyz = (local @ rot.transpose(0, 2, 1) + (centre - eye)[:, None]) @ view.T
    depth = xyz[:, :, 2]
    if np.any(depth <= 0):
        raise ValueError("face behind camera")
    slopes = xyz[:, :, :2] / depth[:, :, None]
    focal = RES[1] / (2 * np.tan(np.radians(fovy / 2)))
    margins = (RES / 2 - np.abs(slopes) * focal).min(axis=(1, 2))
    # Projected segment = f / Z_end * (delta_xy - slope_start * delta_z).
    # Bound both terms over the entire convex face, for any in-plane bar direction.
    cosine = -((rot @ normal) @ view[2])
    sine = np.sqrt(np.maximum(0, 1 - cosine**2))
    radius = np.linalg.norm(slopes, axis=2).max(axis=1)
    widths = MODULE * focal * (cosine - radius * sine) / depth.max(axis=1)
    return margins, widths


def report():
    rows = []
    for camera, fovy, axis in [
        ("bottom", 60, 400),
        ("bottom", 49, 400),
        ("bottom", 50, 400),
        ("side", 55, 400),
        ("side", 43, 500),
        ("side", 42, 500),
    ]:
        for yaw in ANGLES:
            m, w = project(camera, fovy, yaw, axis=axis)
            rows.append(
                dict(
                    camera=camera,
                    fovy=fovy,
                    axis_mm=axis if camera == "side" else 1,
                    yaw=yaw,
                    nominal=[float(m[0]), float(w[0])],
                    margin_px=float(m.min()),
                    module_lower_px=float(w.min()),
                    margin_pose=ERRORS[m.argmin()].tolist(),
                    module_pose=ERRORS[w.argmin()].tolist(),
                    passed=bool(m.min() >= 0 and w.min() >= 3),
                )
            )
    return rows


if __name__ == "__main__":
    print(json.dumps(report(), indent=2))
