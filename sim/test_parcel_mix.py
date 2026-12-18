"""Checks of the parcel generator. The curtain test steps soft bags for 3 s each; nothing is rendered."""

import unittest

import mujoco
import numpy as np
import parcel_mix as pm

from sim import feed_transfer, feed_transfer_trial


def _distance(p, a, b, c):
    """Exact distance from point p to each triangle (a[i], b[i], c[i])."""
    n = np.cross(b - a, c - a)
    n /= np.linalg.norm(n, axis=1, keepdims=True)
    h = ((p - a) * n).sum(1)
    q = p - h[:, None] * n
    inside = np.logical_and.reduce([(np.cross(w - v, q - v) * n).sum(1) >= 0 for v, w in ((a, b), (b, c), (c, a))])

    def segment(u, v):
        t = np.clip(((p - u) * (v - u)).sum(1) / ((v - u) ** 2).sum(1), 0, 1)
        return np.linalg.norm(p - (u + t[:, None] * (v - u)), axis=1)

    return np.where(inside, np.abs(h), np.minimum(np.minimum(segment(a, b), segment(b, c)), segment(c, a)))


def _volumes(model, data):
    adr, num = model.flex_elemdataadr[0], model.flex_elemnum[0]
    a, b, c, d = np.moveaxis(data.flexvert_xpos[model.flex_elem[adr : adr + 4 * num].reshape(num, 4)], 1, 0)
    return np.einsum("ij,ij->i", np.cross(b - a, c - a), d - a)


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

    def test_top_only_labels_sit_on_the_top_face_and_keep_every_other_field(self):
        for shape in pm.SHAPES:
            for size in pm.SIZES:
                for seed in range(20):
                    top = pm.draw(np.random.default_rng(seed), shape, size, top_only=True)
                    anywhere = pm.draw(np.random.default_rng(seed), shape, size)
                    self.assertEqual(top.face, "+z")
                    self.assertGreaterEqual(top.label, 0.04)
                    self.assertEqual((top.size, top.yaw, top.code, top.spot), (anywhere.size, anywhere.yaw,
                                     anywhere.code, anywhere.spot))  # fmt: skip
                    u, v, _ = (np.abs(c) for c in pm.scene.face_frame(top.face).T)
                    half = np.array(top.size) / 2
                    self.assertLessEqual(abs(top.offset[0]) + top.label / 2, u @ half + 1e-9)
                    self.assertLessEqual(abs(top.offset[1]) + top.label / 2, v @ half + 1e-9)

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

    def test_curtain_sees_the_bag_skin(self):
        """The J02 infeed curtain on a soft bag of each size after it lands and rides the belt: every beam that crosses
        the bag's boundary shell stops at it or on the skin just outside it and never passes through, every hit lies
        on the skin (no further from the boundary shell than the node radius plus 2 mm), and no element is inside out.
        """
        for size in pm.SIZES:
            it = pm.draw(np.random.default_rng(7), "bag", size)
            model = pm.build([it], [-0.8])
            data = mujoco.MjData(model)
            mujoco.mj_forward(model, data)
            rest = _volumes(model, data)
            while data.time < 3.0:
                data.ctrl[0] = 0.1 if 1.0 < data.time < 2.5 else 0.0
                mujoco.mj_step(model, data)
            self.assertTrue((_volumes(model, data) * np.sign(rest) > 0).all(), f"{size}: inverted element")
            adr, num = model.flex_shelldataadr[0], model.flex_shellnum[0]
            a, b, c = np.moveaxis(data.flexvert_xpos[model.flex_shell[adr : adr + 3 * num].reshape(num, 3)], 1, 0)
            ranges = feed_transfer_trial.sample(model, data)
            hits = 0
            for i, z in enumerate(feed_transfer.Z):
                for j, sign in enumerate((-1, 1)):
                    ray = np.array([0.0, -sign, 0.0])
                    for k, x in enumerate(feed_transfer.X):
                        start = np.array([x, sign * feed_transfer.Y, z])
                        shell = mujoco.mj_rayFlex(model, data, 0, False, False, True, False, 0, start, ray, None)
                        t = ranges[i, j, k]
                        if shell >= 0:
                            self.assertTrue(0 <= t <= shell + 1e-9, f"{size}: beam passed the bag at {x:.3f}, {z}")
                        if t >= 0:
                            hits += 1
                            far = _distance(start + t * ray, a, b, c).min()
                            self.assertLessEqual(far, model.flex_radius[0] + 0.002, f"{size}: hit off the skin")
            self.assertGreater(hits, 10, size)


if __name__ == "__main__":
    unittest.main()
