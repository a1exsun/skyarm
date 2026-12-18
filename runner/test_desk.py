"""The desk overview frames the three lanes, its overlays point the way the world does, and the desk rules route
three ways. No physics steps; the wrist check compiles the desk model and poses it once."""

import unittest

import mujoco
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

    def test_each_tool_point_is_marked_where_the_overview_shows_it(self):
        tip = np.array([0.0, 0.15, 0.30])
        image = desk.overlay(np.zeros((800, 1280, 3), np.uint8), {"left": tip})
        u, v = (round(c) for c in desk.pixel(*tip))
        self.assertGreater(image[v, u + 8].sum(), 200)  # the marker's cross arm, in the left arm's blue
        self.assertGreater(image[750, 120].sum(), 600)  # the +X arrow of the axes legend, white

    def test_wrist_arrows_show_world_x_right_and_y_up_at_standby(self):
        d = desk.desk.Desk(30)
        data = mujoco.MjData(d.model)
        data.qpos[:] = d.data.qpos  # policy: allow B2 private -- a posed copy, never stepped
        mujoco.mj_forward(d.model, data)
        for side, tip in desk.tips(d.model, data).items():
            image = desk.wrist(np.zeros((400, 640, 3), np.uint8), d.model, data, f"{side}_wrist", tip)
            white = (image == 255).all(axis=2)
            self.assertTrue(white[88:93, 550:570].any(), side)  # +X: right of the legend's origin at (530, 90)
            self.assertTrue(white[60:80, 528:533].any(), side)  # +Y: above it
            ys, xs = np.nonzero((image[..., 0] > 200) & (image[..., 2] < 50))  # the yellow tool marker
            self.assertTrue(250 < xs.mean() < 390 and ys.mean() > 200, (side, xs.mean(), ys.mean()))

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
