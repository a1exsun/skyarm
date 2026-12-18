"""The desk overview frames the three lanes, and the desk rules route three ways. No physics."""

import unittest

import numpy as np

from runner import desk


class Frame(unittest.TestCase):
    def test_every_lane_outline_is_inside_the_overview(self):
        self.assertEqual(sorted(desk.lanes()), ["A", "B", "Q"])
        for lane, r in desk.lanes().items():
            for x in r["x"]:
                for y in r["y"]:
                    u, v = desk.pixel(x / 1000, y / 1000, 0.0)
                    self.assertTrue(0 <= u < 1280 and 0 <= v < 800, (lane, x, y, u, v))

    def test_a_click_back_projects_to_the_point_it_shows(self):
        for point in ([0.4, 0.22, 0.0], [-0.2, -0.3, 0.05], [0.6, -0.44, 0.0]):
            u, v = (round(c) for c in desk.pixel(*point))
            depth = np.full((800, 1280), 1.4 - point[2], np.float32)
            np.testing.assert_allclose(desk.back_project(depth, u, v), point, atol=0.003)

    def test_rules_route_listed_codes_to_a_or_b_and_the_rest_to_q(self):
        table = dict(r.split() for r in desk.mixed.DESK_TABLE.read_text().splitlines() if r.startswith("SA"))
        self.assertEqual(set(table.values()), {"A", "B"})
        code = next(iter(table))
        self.assertEqual(desk.expected(code), table[code])
        self.assertEqual(desk.expected(code, {code}), "Q")  # a repeat
        self.assertEqual(desk.expected(None), "Q")  # blank
        self.assertEqual(desk.expected("SA00000001"), "Q")  # unlisted


if __name__ == "__main__":
    unittest.main()
