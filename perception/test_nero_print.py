"""No compiled plant, renderer or physics."""

import unittest

import numpy as np

from perception import nero_bottom, nero_print


class ArtworkTest(unittest.TestCase):
    def test_pinned(self):
        for i in range(4):
            self.assertEqual(nero_print.source(i).shape, (512, 512, 3))
        with self.assertRaises(ValueError):
            nero_print.artwork(0, b"tampered")
        with self.assertRaises(ValueError):
            nero_print.source(-1)

    def test_surface(self):
        for face, sign in (("+z", 1), ("-z", -1)):
            c = nero_print.corners([0.175, 0.125, 0.1], face, 0.0)
            np.testing.assert_allclose(c[:, 2], 0.1001 * sign)
            np.testing.assert_allclose(np.cross(c[3] - c[0], c[2] - c[0]), [0, 0, sign * 0.07**2])
        with self.assertRaises(ValueError):
            nero_print.corners([0.175, 0.125, 0.1], "+z", 0.15)

    def test_sight(self):
        turn = nero_bottom.rotations(np.array([[1.0, 0, 0, 0]]))
        p = nero_bottom.paper(np.array([[0.3, 0, 0.225]]), turn)
        self.assertGreater(p["margin_px"], 0)
        self.assertGreater(p["low_mm"], 120)
        self.assertLess(p["min_px_mm"], p["x_px_mm"])
        with self.assertRaises(ValueError):
            nero_bottom.paper(np.array([[0.3, 0, 0.10]]), turn)

    def test_visual_only(self):
        spec = nero_print.m.MjSpec()
        body = spec.worldbody.add_body(name="parcel")
        nero_print.mount(spec, body, [0.175, 0.125, 0.1], [(0, "+z", 0), (1, "-z", 0)])
        self.assertEqual(len(spec.textures), 2)
        for index, texture in enumerate(spec.textures):
            self.assertEqual(texture.file, "")
            self.assertTrue(texture.data == nero_print.source(index).tobytes())
        for geom in body.geoms:
            self.assertEqual((geom.mass, geom.density, geom.contype, geom.conaffinity), (0, 0, 0, 0))
