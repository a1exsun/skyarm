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


def project(camera, fovy, yaw, *, axis=400, errors=ERRORS, resolution=RES):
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
    resolution = np.asarray(resolution)
    focal = resolution[1] / (2 * np.tan(np.radians(fovy / 2)))
    margins = (resolution / 2 - np.abs(slopes) * focal).min(axis=(1, 2))
    # J = focal * M / Z², M = Z A - xy bᵀ for tangent axes (A; bᵀ) in camera coordinates.
    # The spectral norm of affine M is convex, hence bounded by its maximum at a vertex.
    # |det M| = Z * plane_distance. Bound the smaller singular value via det / norm.
    # Only the outer four vertices carry ink. Keep both planes for the framing test.
    xyz, depth = xyz[:, 4:], depth[:, 4:]
    tangent = view @ rot @ axes.T
    matrix = depth[..., None, None] * tangent[:, None, :2] - xyz[..., :2, None] * tangent[:, None, 2:3]
    norm = np.linalg.norm(matrix, ord=2, axis=(-2, -1)).max(axis=1)
    plane_distance = np.sum((eye - centre) * (rot @ normal), axis=1) - distance - 0.6
    if np.any(plane_distance <= 0):
        raise ValueError("back-facing print")
    return margins, MODULE * focal * plane_distance / (depth.max(axis=1) * norm)


def report():
    rows = []
    for camera, fovy, axis, percent in [
        ("bottom", 60, 400, 100),
        ("bottom", 60, 400, 120),
        ("bottom", 60, 400, 125),
        ("bottom", 49, 400, 100),
        ("bottom", 50, 400, 100),
        ("side", 55, 400, 100),
        ("side", 55, 400, 120),
        ("side", 55, 400, 125),
        ("side", 43, 500, 100),
        ("side", 42, 500, 100),
    ]:
        for yaw in ANGLES:
            resolution = RES * percent // 100
            m, w = project(camera, fovy, yaw, axis=axis, resolution=resolution)
            rows.append(
                dict(
                    camera=camera,
                    resolution=resolution.tolist(),
                    rgb_bytes=int(resolution.prod() * 3),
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
