"""Static counterexamples and nominal support checks for the proposed dock."""

import unittest

from sim import nero_outfeed as out


class Outfeed(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.model = out.fixture()

    def test_dock(self):
        for index, lane in enumerate(out.LANES):
            ys = out.centers(lane)
            self.assertAlmostEqual(ys[index], 0)
            self.assertTrue(all(b - a > out.WIDTH for a, b in zip(ys[:-1], ys[1:], strict=True)))
        with self.assertRaises(ValueError):
            out.centers("AB")
        self.assertGreater(out.NOSE - out.POST, 0.01)
        self.assertGreater(0.45 - out.POST - 0.36, 0.01)
        self.assertGreater(out.NOSE, out.END)
        # Maximum planar spans over yaw, including the drum and nominal bag.
        for length, width in ((0.40, 0.29), (0.42, 0.06), (0.315, 0.225)):
            self.assertLess((length**2 + width**2) ** 0.5, out.WIDTH)
        _, outer = out.bounds(self.model)
        for y in out.centers("C"):
            if y:
                self.assertGreater(abs(y) + 0.45 - 0.145 - 0.174, outer)

    def clear(self, samples):
        gaps = out.check(self.model, samples)
        for key in ("fixture", "arms", "parcel"):
            self.assertGreater(gaps[key], 10.0, gaps)
        self.assertAlmostEqual(gaps["finger"], 0.0, delta=0.002)

    def test_press(self):
        inner, outer = out.bounds(self.model)
        for kind in ("large", "b7"):
            self.assertGreater(out.wrist_radius(kind, 1.0, 0), outer)
            self.assertLess(out.wrist_radius(kind, 0, 0.13), inner)
            for sign in (-1, 1):
                rows = list(out.press(kind, sign))
                _, center, half = rows[0]
                self.assertLess(half[1], out.WIDTH / 2)
                if sign < 0:
                    self.assertLess(center[0] + half[0], out.END)
                else:
                    self.assertGreater(center[0] - half[0], out.NOSE)
                self.assertAlmostEqual(center[2], half[2])
                self.assertAlmostEqual(rows[-1][1][2] - half[2], 0.13)
                self.clear(rows)

    def test_probe(self):
        for side in ("left", "right"):
            rows = list(out.probe(side))
            self.assertLess(rows[0][1][0] + 0.03, out.END)
            self.assertGreater(rows[-1][1][0] - 0.03, out.NOSE)
            for _, (x, y, z), _ in rows:
                self.assertAlmostEqual(y, 0, places=6)
                if x + 0.03 > out.END and x - 0.03 < out.NOSE:
                    self.assertAlmostEqual(z, 0.11, places=6)
            self.clear(rows)


if __name__ == "__main__":
    unittest.main()
