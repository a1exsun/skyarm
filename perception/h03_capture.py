"""Sealed H03 integration. The only command stream is the frozen control array."""

import hashlib
import json
from pathlib import Path

import mujoco as m
import numpy as np

from perception import nero_print
from sim import nero

ROOT = Path("sim/out/nero_handover/h03")
OUT = Path("perception/out/h03_read")
XML = "09950d31cd321430a08774bc169edf7252d4456fdba60b31383c9d102b2fe5cb"
TRACE = "6c35cb53d8b28b08941e996a920a1df038c2975b25cf32fd998cca3c2c513018"
MOUNTS = {side: ((0, sign * 0.64, 0.15), nero.MOUNTS[side][1]) for side, sign in zip(nero.SIDES, (1, -1), strict=True)}
LENSES = (("feed_top", 45.0), ("read_top", 11.5))
FIELDS = ("step", "dist", "dim", "geom", "pos", "frame", "force", "friction", "solref", "solimp")


def build(xml, index):
    spec = nero.build(xml, MOUNTS)
    for name, fovy in LENSES:
        spec.worldbody.add_camera(name=name, pos=[0, 0, 1.4], fovy=fovy)
    # Generate the nominal artwork on a 70 mm backing, resize only its local x/y coordinates.
    nero_print.mount(spec, spec.body("feed_000"), [0.035, 0.05, 0.04], [(index, "-z", 0.0)])
    mesh = spec.mesh("feed_000_paper_0")
    xyz = np.array(mesh.uservert).reshape(4, 3)
    xyz[:, :2] *= 55 / 70
    np.testing.assert_allclose(abs(xyz), np.tile([0.0275, 0.0275, 0.0401], (4, 1)))
    mesh.uservert = xyz.ravel()
    model = spec.compile()
    paper = model.geom("feed_000_paper_0")
    if paper.contype[0] or paper.conaffinity[0] or model.geom("feed_belt").rgba[3] != 1:
        raise ValueError("physical artwork or transparent belt")
    return model


def expose(model, d, public, records, k):
    box = model.body("feed_000").id
    with m.Renderer(model, 800, 1280) as renderer:
        for name, fovy in LENSES:
            renderer.disable_depth_rendering()
            renderer.update_scene(d, camera=name)
            rgb = renderer.render()
            renderer.enable_depth_rendering()
            depth = renderer.render()
            path = public / f"{len(records):02}.npz"
            np.savez_compressed(path, rgb=rgb, depth=depth, focal=400 / np.tan(np.radians(fovy / 2)))
            records.append(
                dict(
                    camera=name,
                    step=k,
                    t=d.time,
                    center=d.xpos[box].tolist(),
                    rotation=d.xmat[box].tolist(),
                    sha256=hashlib.sha256(path.read_bytes()).hexdigest(),
                )
            )


def integrate(model, z, public, records):
    d = m.MjData(model)
    flag = m.mjtState.mjSTATE_INTEGRATION
    state = np.empty(m.mj_stateSize(model, flag))
    paper = model.geom("feed_000_paper_0").id
    contacts = np.empty_like(z["contact"])
    force = np.empty(6)
    count = 0
    for k in range(16000):
        m.mj_getState(model, d, state, flag)
        if not np.array_equal(state, z["integration"][k]):
            raise ValueError(f"state at {k}")
        d.ctrl[:] = z["ctrl"][k]
        m.mj_step(model, d)
        if d.warning.number.any() or not np.array_equal(d.actuator_force, z["actuator_force"][k]):
            raise ValueError(f"force or warning at {k}")
        for j, c in enumerate(d.contact):
            m.mj_contactForce(model, d, j, force)
            if paper in c.geom:
                raise ValueError("paper contact")
            original = c.geom - (c.geom > paper)
            contacts[count] = np.concatenate(
                ([k, c.dist, c.dim], original, c.pos, c.frame, force, c.friction, c.solref, c.solimp)
            )
            count += 1
        if k in (0, 15999):
            expose(model, d, public, records, k)
    m.mj_getState(model, d, state, flag)
    np.testing.assert_array_equal(state, z["integration"][-1])
    if count != len(contacts):
        raise ValueError("contact count")
    np.testing.assert_array_equal(contacts, z["contact"])
    return count


def main():
    xml = nero.pinned((ROOT / "scene.xml").absolute(), XML).read_text()
    with np.load(nero.pinned((ROOT / "trace.npz").absolute(), TRACE), allow_pickle=False) as a:
        z = {k: a[k] for k in ("integration", "ctrl", "actuator_force")}
        z["contact"] = np.column_stack([a["contact_" + field] for field in FIELDS])
    public = OUT / "public"
    public.mkdir(parents=True)
    records = []
    counts = [integrate(build(xml, index), z, public, records) for index in (0, 3)]
    (OUT / "sealed.json").write_text(json.dumps(dict(counts=counts, frames=records), allow_nan=False))


if __name__ == "__main__":
    main()
