"""Static checks of the parcel generator: no stepping, no rendering."""

import unittest

import mujoco
import numpy as np
import parcel_mix as pm


class ParcelMixTest(unittest.TestCase):
    def test_labels_stay_on_their_face(self):
        rng = np.random.default_rng(0)
        for shape in pm.SHAPES:
            for size in pm.SIZES:
                for _ in range(50):
                    it = pm.draw(rng, shape, size)
                    u, v, _ = (np.abs(c) for c in pm.scene.face_frame(it.face).T)
                    half = np.array(it.size) / 2
                    self.assertLessEqual(abs(it.offset[0]) + it.label / 2, u @ half + 1e-9)
                    self.assertLessEqual(abs(it.offset[1]) + it.label / 2, v @ half + 1e-9)

    def test_mass_inertia_and_curved_label(self):
        rng = np.random.default_rng(1)
        items = [pm.draw(rng, shape, "M") for shape in pm.SHAPES]
        items[2] = pm.Item(**{**pm.dataclasses.asdict(items[2]), "face": "+z", "offset": (0.0, 0.0)})
        model = pm.build(items, [-1.5, -1.0, -0.5, 0.0])
        for i, it in enumerate(items):
            checked = pm.physics_checks(model, it, pm._bodies(model, i))
            self.assertTrue(checked["mass_ok"] and checked["inertia_ok"], it.shape)
        mesh = model.geom_dataid[model.geom("p2_label").id]
        start, count = model.mesh_vertadr[mesh], model.mesh_vertnum[mesh]
        data = mujoco.MjData(model)
        mujoco.mj_forward(model, data)
        g = model.geom("p2_label").id
        world = data.geom_xpos[g] + model.mesh_vert[start : start + count] @ data.geom_xmat[g].reshape(3, 3).T
        body = model.body("p2").id
        local = (world - data.xpos[body]) @ data.xmat[body].reshape(3, 3)
        radius = np.hypot(local[:, 1], local[:, 2])  # the tube axis is the body x axis
        np.testing.assert_allclose(radius, items[2].size[1] / 2 + 0.0004, atol=1e-6)


if __name__ == "__main__":
    unittest.main()
