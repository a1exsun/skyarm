"""PB segmented insert screening in SI units. Algebra only, no plant or control."""

import numpy as np

LENGTH, WIDTH, HEIGHT = 0.310, 0.222, 0.017
MASS, GAP = 0.150, 0.00032
REFERENCE = np.array([np.mean(np.linspace(-r, r, n) ** 2) for n, r in ((7, 0.1465), (5, 0.1025))] + [0.0])


def inertia(moment):
    """Principal inertia for a symmetric mass distribution about the common centre."""
    return MASS * (np.sum(moment) - np.asarray(moment))


def cells(length, n, target=None):
    if n < 1 or n % 2 == 0 or length / n <= GAP:
        raise ValueError("odd positive grid required")
    grid = np.linspace(-length / 2, length / 2, n + 1)
    lo, hi = grid[:-1].copy(), grid[1:].copy()
    lo[1:] += GAP / 2
    hi[:-1] -= GAP / 2
    centre = (hi + lo) / 2
    span = hi - lo
    moment = centre**2 + span**2 / 12
    weight = np.full(n, 1 / n)
    if target is not None:
        if n < 3:
            raise ValueError("no internal cells")
        mid = moment[1:-1].mean()
        ends = (target - mid) / (moment[0] - mid)
        if not 0 < ends < 1:
            raise ValueError("unphysical mass split")
        weight[[0, -1]] = ends / 2
        weight[1:-1] = (1 - ends) / (n - 2)
    return centre, span, weight, weight @ moment


def seam(angle, size=HEIGHT):
    """Two facing rectangles symmetrically rotated around the seam midpoint."""
    a = np.deg2rad(angle) / 2
    return GAP * np.cos(a) + np.array([-1, 1]) * size * np.sin(a)


def springs():
    """Tangent stiffness at one seam, for relative translation then rotation about its centre."""
    rows = []
    for y in (-0.008, 0.008):
        for z in (-0.005, 0.005):
            rows.append(([0, y, z], [1, 0, 0]))
    for sign in (-1, 1):
        for side in (-1, 1):
            rows.append(([0, 0, side * 0.005], [1, sign, 0]))
            rows.append(([0, side * 0.008, 0], [1, 0, sign]))
    jac = []
    for point, direction in rows:
        unit = direction / np.linalg.norm(direction)
        jac.append(np.r_[unit, np.cross(point, unit)])
    j = np.array(jac)
    return (900 / 8) * (j.T @ j)


def bend(n, angle):
    """Prescribed circular chord chain. RMS of plate centres, not a load response."""
    turn = (np.arange(n) - (n - 1) / 2) * np.deg2rad(angle)
    edges = np.vstack(([0, 0], np.cumsum(np.column_stack((np.cos(turn), np.sin(turn))) * LENGTH / n, axis=0)))
    centres = (edges[:-1] + edges[1:]) / 2
    return np.std(centres[:, 1]), edges[:, 1].max() - edges[:, 1].min()


def report():
    print("original", REFERENCE, inertia(REFERENCE))
    for nx, ny, match in ((7, 1, False), (7, 5, False), (7, 5, True), (13, 9, True)):
        _, lengths, u, xx = cells(LENGTH, nx, REFERENCE[0] if match else None)
        _, w, v, yy = cells(WIDTH, ny, REFERENCE[1] if match else None)
        mass = MASS * np.outer(u, v)
        tensor = inertia([xx, yy, HEIGHT**2 / 12])
        print(nx, ny, match, "I", tensor, "percent", 100 * (tensor / inertia(REFERENCE) - 1))
        print("masses g", 1000 * mass.min(), 1000 * mass.max(), "edge fractions", u[0], v[0])
        print("density ratio", np.ptp(mass / np.outer(lengths, w)) / np.min(mass / np.outer(lengths, w)) + 1)
        print("yaw 1 mm", seam(1, w.max()) * 1000, "joint closure deg", 2 * np.degrees(np.arctan(GAP / w.max())))
    for angle in (2, 3):
        print("pitch", angle, "mm", seam(angle) * 1000)
        print("RMS and sag mm", np.array(bend(7, angle)) * 1000)
    print("pitch closure", 2 * np.degrees(np.arctan(GAP / HEIGHT)))
    print("stiffness", springs().diagonal(), "rank", np.linalg.matrix_rank(springs()))
    print("corner excess mm", 8.5 * (np.sqrt(3) - 1))


if __name__ == "__main__":
    report()
