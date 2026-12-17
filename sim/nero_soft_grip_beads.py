"""Static PB insert alternatives. Lengths in metres and masses in kg."""

import numpy as np

MASS = 0.15
SKIN = 0.0005
A = (0.004, 37, 26, 2)
B = (0.0025, 60, 48, 3)


def geometry(case):
    r, n, m, layers = case
    return (0.310 - 2 * r) / n, (0.222 - 2 * r) / m, (0.017 - 2 * r) / (layers - 1)


def sheet(case):
    dx, dy, _ = geometry(case)
    _, nx, ny, _ = case
    rows = []
    for i in range(ny + 1):
        offset = i % 2 if case == B else 0
        x = (np.arange(nx + 1 - offset) - (nx - offset) / 2) * dx
        rows.append(np.column_stack((x, np.full_like(x, (i - ny / 2) * dy))))
    return np.vstack(rows)


def inertia(xyz, r):
    moment = np.mean(xyz**2, axis=0)
    return MASS * (moment.sum() - moment + 0.4 * r * r)


def holes(case, stretch=1.0):
    """Clearance for a skin centre point through a planar void; positive means open."""
    r = case[0]
    x, y, z = geometry(case)
    rho = np.hypot(x, y) / 2 if case == A else y / 2 + x * x / (8 * y)
    return np.array([rho * stretch, np.hypot(x * stretch, z) / 2]) - (r + SKIN)


def prism(braced=True):
    x, y, z = geometry(B)
    t = np.array([[0.0, 0.0], [x, 0.0], [x / 2, y]])
    t -= t.mean(0)
    p = np.vstack([np.column_stack((t, np.full(3, h))) for h in (-z, 0, z)])
    i, j = np.triu_indices(9, 1)
    keep = j // 3 - i // 3 <= 1
    if not braced:
        keep &= (i // 3 == j // 3) | (i % 3 == j % 3)
    i, j = i[keep], j[keep]
    u = p[j] - p[i]
    u /= np.linalg.norm(u, axis=1)[:, None]
    jac = np.zeros((len(i), 9, 3))
    jac[np.arange(len(i)), i] = -u
    jac[np.arange(len(i)), j] = u
    return p, jac.reshape(len(i), -1)


def axial():
    """Sum of squared spring extensions per squared unit x strain."""
    a, b = 0.293 / 6, 0.205 / 4
    original = 30 * a * a + 24 * a**4 / (a * a + b * b) + 25 * (2 * a) ** 2
    x, y, z = geometry(B)
    horizontal = 49 * 60 - 24
    slanted = 48 * 120
    spans = [(x, 0, horizontal), (x / 2, y, slanted)]
    candidate = sum(count * dx**4 * (3 / (dx**2 + dy**2) + 4 / (dx**2 + dy**2 + z**2)) for dx, dy, count in spans)
    return original, candidate


def report():
    ref = np.array([[x, y, 0.0] for x in np.linspace(-0.1465, 0.1465, 7) for y in np.linspace(-0.1025, 0.1025, 5)])
    print("original inertia", inertia(ref, 0))
    for case in (A, B):
        r, _, _, layers = case
        x, y, z = geometry(case)
        points = sheet(case)
        p = np.vstack(
            [np.column_stack((points, np.full(len(points), h))) for h in (np.arange(layers) - (layers - 1) / 2) * z]
        )
        print(case, len(p), MASS / len(p), "extents", np.ptp(p, axis=0) + 2 * r)
        print("inertia", inertia(p, r), "percent", 100 * (inertia(p, r) / inertia(ref, 0) - 1))
        print("gap mm", 1000 * (min(x, y if case == A else np.hypot(x / 2, y), z) - 2 * r))
        print("holes mm", holes(case) * 1000, holes(case, 1.01) * 1000)
        print("corner excess mm", (8.5 - r * 1000) * (np.sqrt(3) - 1))
    before, after = axial()
    print("strain sums", before, after, "ratio", after / before)
    p, j = prism()
    print("ranks", np.linalg.matrix_rank(j), np.linalg.matrix_rank(prism(False)[1]))
    x, y, z = p.T
    modes = [np.column_stack((-z * x, 0 * x, x * x / 2)), np.column_stack((-z * y, -z * x, x * y))]
    q = np.zeros_like(p)
    q[-1, 2] = -1
    for k in (900, 900 * before / after):
        omega = np.linalg.norm(j, ord=2) * np.sqrt(k / (MASS / (3 * len(sheet(B)))))
        print("spring", k, "top node N/m", k * np.linalg.norm(j @ q.ravel()) ** 2)
        print("bend/twist J at unit curvature", [0.5 * k * np.linalg.norm(j @ u.ravel()) ** 2 for u in modes])
        print("omega dt", omega * 0.0005, "period ms", 2000 * np.pi / omega)


if __name__ == "__main__":
    report()
