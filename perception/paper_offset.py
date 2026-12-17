"""Static compile and installation envelopes. No physics or camera exposures."""

import numpy as np

from perception import paper_coverage, paper_mount
from sim import nero_index, nero_trial

CAMERAS = {key: cal for key, cal in paper_mount.CAMERAS.items() if not key.startswith("pair_")}
CAMERAS.update({f"offset_{i}": (0.100, axis, 11.5) for i, axis in enumerate(paper_coverage.OVERLAP)})


def assembly():
    spec = nero_index.spec()
    reference = spec.compile()
    nero_index.validate(reference)
    for name, (x, y, fovy) in CAMERAS.items():
        spec.worldbody.add_camera(name=name, pos=[x, y, 1.4], fovy=fovy)
    model = spec.compile()
    compiled = nero_trial.compiled(model)
    for name, original in nero_trial.compiled(reference).items():
        np.testing.assert_array_equal(compiled[name], original)
    for field in ("sensor_objid", "sensor_type", "qpos0", "mesh_vert"):
        np.testing.assert_array_equal(getattr(model, field), getattr(reference, field))
    for name, (x, y, fovy) in CAMERAS.items():
        camera = model.camera(name)
        np.testing.assert_array_equal(camera.pos, [x, y, 1.4])
        np.testing.assert_array_equal(camera.quat, [1, 0, 0, 0])
        np.testing.assert_array_equal(camera.fovy, [fovy])
    return model


def structure():
    box = paper_mount.envelope
    rails = [box(x, 0, 1.54, 0.04, 0.90, 0.04) for x in (-0.30, 0.0, 0.10)]
    ties = [box(-0.10, y, 1.58, 0.44, 0.04, 0.04) for y in (-0.43, 0.43)]
    rods = [box(x, y, 1.80, 0.04, 0.04, 0.40) for x in (-0.30, 0.10) for y in (-0.43, 0.43)]
    return rails + ties + rods


def audit():
    model = assembly()
    plant = paper_mount.boxes(model)
    heads = [paper_mount.envelope(x, y, 1.46, 0.08, 0.08, 0.12) for x, y, _ in CAMERAS.values()]
    rails = structure()
    beams = {k: paper_mount.beam_gap(plant, *v) for k, v in CAMERAS.items()}
    gap = paper_mount.gap
    return dict(
        cameras=model.ncam,
        sensors=model.nsensor,
        geoms=len(plant),
        head_gap=min(gap(a, b) for i, a in enumerate(heads) for b in heads[:i]),
        bracket_gap=min(gap(a, b) for a in rails for b in plant),
        station_gap=min(gap(a, b) for a in heads for b in plant),
        nonmount_gap=min(
            gap(a, b) for a in heads for b in rails if not np.isclose(a[:, 0].mean(), b[:, 0].mean()) or b[0, 2] > 1.52
        ),
        beams=beams,
        screens=[screen(plant, x) for x in (-0.010, 0.019)],
    )


def screen(plant, x):
    """Separate stand outside the belt. Nominal geometry only, not an installed collider."""
    if x not in (-0.010, 0.019):
        raise ValueError("unregistered screen")
    box = paper_mount.envelope
    # A transverse flag from y=-440 to +40 mm, supported by an external pedestal.
    flag = box(x, -0.20, 0.120, 0.012, 0.480, 0.002)
    mast = box(x, -0.44, -0.3655, 0.024, 0.024, 0.969)
    # Use the full occupied belt width and a conservative 65 mm transport height.
    cargo = box(0.0, 0.0, 0.0325, 2.0, 0.72, 0.065)
    return dict(
        plant_gap=min(paper_mount.gap(item, b) for b in plant for item in (flag, mast)),
        cargo_gap=min(paper_mount.gap(item, cargo) for item in (flag, mast)),
        curtain_gap=min(abs(z - 0.12) for z in (0.005, 0.035, 0.090, 0.160, 0.225)) - 0.001,
        shadow_mm=[1000 * (0.1 + (u - 0.1) * 1.34 / 1.28) for u in (x - 0.006, x + 0.006)],
    )


if __name__ == "__main__":
    print(audit())
