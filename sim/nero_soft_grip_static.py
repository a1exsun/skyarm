"""Static only. Two archived local face pairs, no station, integration or state writes."""

import mujoco as m
import numpy as np

from sim import nero_soft_grip_faces

RADII = (0.0005, 0.0085)
CASES = (
    (
        33,
        [
            [-0.2569886001479558, -1.4422314235486719e-05, 0.01942573070744927],
            [-0.2046677328380727, -4.986554511421647e-06, 0.01850353183911399],
            [-0.2046619720912047, 0.055995004454507794, 0.018488474333879738],
            [-0.2464999987232956, 2.0394184155766705e-08, 0.009490979443568684],
            [-0.1976666688258346, 0.05124999808304513, 0.00948990134927138],
            [-0.24649999605821163, 0.051250003395927016, 0.00949002633773413],
        ],
        [-0.20466210096765874, 0.05599487710699748, 0.01798915255044863],
        [-2.56445034643081e-06, -1.8554940997420954e-05, -0.9999999998245689],
        -1.3563967061064424e-06,
    ),
    (
        43,
        [
            [-0.04766568820682458, 1.3021609571579015e-06, 0.018495655632228346],
            [0.004672928991695639, 0.056005994404381323, 0.01849516916078689],
            [-0.047660153551396134, 0.056000359332707625, 0.018495358865583057],
            [-0.05116666822905183, -0.05124999880645488, 0.009496045187164374],
            [-0.002333331681428652, 1.4692994875132193e-08, 0.009496552580043924],
            [-0.051166666208426866, -9.874355602174765e-10, 0.009496473441502779],
        ],
        [0.0033850119623363498, 0.05600498866042802, 0.017996107288322773],
        [-1.0983695746101658e-06, 1.116576817440296e-05, -0.9999999999370596],
        -1.8682971333195542e-06,
    ),
)
OPTIONS = {
    "ccd_iterations": 35,
    "ccd_tolerance": 1e-06,
    "cone": 1,
    "density": 0.0,
    "disableactuator": 0,
    "disableflags": 0,
    "enableflags": 0,
    "fricmix": 0,
    "gravity": [0.0, 0.0, -9.81],
    "impratio": 10.0,
    "integrator": 3,
    "iterations": 100,
    "jacobian": 2,
    "ls_iterations": 50,
    "ls_tolerance": 0.01,
    "magnetic": [0.0, -0.5, 0.0],
    "noslip_iterations": 0,
    "noslip_tolerance": 1e-06,
    "o_friction": [1.0, 1.0, 0.005, 0.0001, 0.0001],
    "o_margin": 0.0,
    "o_solimp": [0.9, 0.95, 0.001, 0.5, 2.0],
    "o_solref": [0.02, 1.0],
    "sdf_initpoints": 40,
    "sdf_iterations": 10,
    "sleep_tolerance": 0.001,
    "solmix": 0,
    "solver": 2,
    "timestep": 0.0005,
    "tolerance": 1e-08,
    "viscosity": 0.0,
    "wind": [0.0, 0.0, 0.0],
}


def partition(points, split):
    if not split:
        return points, np.array([[0, 1, 2]])
    middle = (points + np.roll(points, -1, axis=0)) / 2
    return np.vstack((points, middle)), np.array([[0, 3, 5], [3, 1, 4], [5, 4, 2], [3, 4, 5]])


def query(case, mode):
    step, points, ref, normal, depth = case
    order = (1, 0) if mode == "swap" else (0, 1)
    parts = [partition(t, mode == "split" and i == 1) for i, t in enumerate(np.array(points).reshape(2, 3, 3))]
    bodies = []
    flexes = []
    for layer in order:
        vertices, triangles = parts[layer]
        names = []
        mass = (0.03 / 70, 0.15 / 35)[layer] * 3 / len(vertices)
        for j, v in enumerate(vertices):
            name = f"v{layer}_{j}"
            names.append(name)
            xyz = " ".join(map(str, v.tolist()))
            bodies.append(
                f'<body name="{name}" pos="{xyz}"><inertial pos="0 0 0" mass="{mass}" diaginertia="1e-8 1e-8 1e-8"/>'
                '<joint type="slide" axis="1 0 0"/><joint type="slide" axis="0 1 0"/>'
                '<joint type="slide" axis="0 0 1" /></body>'
            )
        ids = " ".join(map(str, triangles.ravel()))
        flexes.append(
            f'<flex name="layer{layer}" dim="2" body="{" ".join(names)}" element="{ids}" radius="{RADII[layer]}">'
            '<edge damping=".02"/>'
            '<contact selfcollide="auto" friction=".38 .002 .0001" solref=".001 1" priority="1"/></flex>'
        )
    xml = (
        '<mujoco><option timestep=".0005" integrator="implicitfast" cone="elliptic" impratio="10"/>'
        f"<worldbody>{''.join(bodies)}</worldbody><deformable>{''.join(flexes)}</deformable></mujoco>"
    )
    model = m.MjModel.from_xml_string(xml)
    for key, value in OPTIONS.items():
        if not np.array_equal(np.asarray(getattr(model.opt, key)), value):
            raise ValueError(key)
    data = m.MjData(model)
    m.mj_fwdPosition(model, data)
    np.testing.assert_array_equal(data.flexvert_xpos, np.vstack([parts[i][0] for i in order]))
    np.testing.assert_array_equal(model.flex_elem, np.concatenate([parts[i][1].ravel() for i in order]))
    outer = parts[0][0]
    inner = parts[1][0][parts[1][1]]
    print(
        step,
        mode,
        "rows",
        data.ncon,
        "gap mm",
        [(float(nero_soft_grip_faces.separation(outer, t)[0]) - sum(RADII)) * 1000 for t in inner],
    )
    for c in data.contact:
        if set(c.flex) != {0, 1}:
            print("other", c.flex, c.elem, c.dist)
            continue
        side = order[int(c.flex[0])]
        n = c.frame[:3] * (1 - 2 * side)
        j = c.elem[1 - side]
        errors = []
        excess = []
        for i, t in enumerate((outer, inner[j])):
            surface = c.pos + (2 * i - 1) * n * c.dist / 2
            d = nero_soft_grip_faces.closest(np.stack((t, t)), np.stack((c.pos, surface)))[0]
            errors.append(abs(d[0] - abs(RADII[i] + c.dist / 2)))
            excess.append(d[1] - RADII[i])
        delta = [np.linalg.norm(c.pos - ref) * 1000, np.linalg.norm(n - normal), abs(c.dist - depth) * 1000]
        print(
            "inner",
            j,
            "delta",
            np.array(delta),
            "d mm",
            c.dist * 1000,
            "error",
            np.array(errors) * 1000,
            "excess",
            np.array(excess) * 1000,
        )


if __name__ == "__main__":
    if m.__version__ != "4.1.0":
        raise ValueError("version")
    for pair in CASES:
        for variant in ("original", "swap", "split"):
            query(pair, variant)
