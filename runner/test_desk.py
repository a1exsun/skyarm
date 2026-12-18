"""The desk overview frames the three lanes, its overlays point the way the world does, and the desk rules route
three ways. The wrist check compiles the desk model and poses it once; the close view check runs the belt."""

import tempfile
import unittest
from pathlib import Path
from unittest import mock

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

    def test_a_kept_reach_grid_is_used_without_solving(self):
        with tempfile.TemporaryDirectory() as tmp, mock.patch.object(desk, "OUT", Path(tmp)):
            masks = {side: np.eye(*(len(g) for g in desk.GRID), dtype=bool) for side in ("left", "right")}
            np.savez(desk.reach_cache(), **masks)
            with mock.patch.object(desk.desk, "Desk", side_effect=AssertionError("solved")):
                desk.survey(0)
        np.testing.assert_array_equal(desk.REACH["right"], masks["right"])

    def test_the_close_view_frames_the_parcel_on_the_belt(self):
        for seed in (11, 5006):  # a small box, a large envelope
            d = desk.desk.Desk(seed)
            cam = desk.zoom(d.model, d.data)
            a, b = d.item["size"][:2]
            c, s = abs(np.cos(d.item["yaw"])), abs(np.sin(d.item["yaw"]))
            along, across = a * c + b * s, a * s + b * c  # its footprint along and across the belt
            tall = 2 * cam.distance * np.tan(np.radians(d.model.vis.global_.fovy / 2))
            wide = tall * 640 / 400
            self.assertTrue(wide >= along and tall >= across, seed)  # the whole parcel in frame
            self.assertLess(min(wide - along, tall - across), 0.2, seed)  # and not much more on one side
            np.testing.assert_allclose(cam.lookat[:2], d.parcel()[:2], atol=0.03)

    @mock.patch.object(desk.desk.Desk, "at_end", return_value=False)  # past the end-of-belt eye
    def test_the_close_view_keeps_a_parcel_crossing_the_belt_end_in_frame(self, _):
        d = desk.desk.Desk(5006)
        d.command("belt", "run")
        while d.parcel()[0] < 0.12:  # the envelope's centre just past the belt end, most of it on the pads
            d.step()
        cam = desk.zoom(d.model, d.data)
        half = cam.distance * np.tan(np.radians(d.model.vis.global_.fovy / 2))
        self.assertLess(abs(cam.lookat[0] - d.parcel()[0]), half / 2)

    def test_the_close_view_follows_a_parcel_pushed_off_the_belt_onto_the_pads(self):
        d = desk.desk.Desk(11)  # a small box
        d.command("belt", "run")
        while d.speed:  # to the end-of-belt eye
            d.step()
        p, (lo, _) = d.parcel(), desk.footprint(d.model, d.data)
        d.command("grip", "close")
        push = [("point", np.array([lo[0] - 0.06, p[1], 0.0])), ("jog", ("z", -40))] + [("jog", ("x", 50))] * 7
        for op, value in push:
            d.command(op, value)
            for _ in range(3000):
                d.step()
        lo, _ = desk.footprint(d.model, d.data)
        self.assertGreater(lo[0], 0.11)  # wholly on the pads, the left arm's fingers still over the belt
        np.testing.assert_allclose(desk.zoom(d.model, d.data).lookat[:2], d.parcel()[:2], atol=0.03)

    def test_the_close_view_marks_the_lane_edges(self):
        cam = desk.mujoco.MjvCamera()
        cam.lookat[:], cam.distance = (0.4, 0.19, 0.0), 0.4  # over the Q/B gap
        model = desk.desk.mixed.mujoco.MjModel.from_xml_string("<mujoco/>")  # default 45 degree field of view
        image = desk.close(np.zeros((400, 640, 3), np.uint8), cam, model)
        f = 200 / np.tan(np.radians(model.vis.global_.fovy / 2)) / cam.distance
        for y in (0.185, 0.2):  # the top of Q and the bottom of B, white lines either side of the gap
            v = round(200 - (y - 0.19) * f)
            self.assertGreater(image[v - 1 : v + 2, 100:540].min(axis=2).max(axis=0).mean(), 150, y)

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

    def test_the_fingertips_sit_either_side_of_the_tool_point_across_the_open_gap(self):
        d = desk.desk.Desk(30)  # posed at standby and forwarded, never stepped
        tools, pads = desk.tips(d.model, d.data), desk.fingers(d.model, d.data)
        for side, (a, b) in pads.items():
            np.testing.assert_allclose((a + b) / 2, tools[side], atol=1e-9)
            self.assertAlmostEqual(np.linalg.norm(a - b), d.gripper(side)[0] / 1000, delta=1e-6)
            yaw = np.degrees(np.arctan2(*(a - b)[1::-1]))
            self.assertAlmostEqual((yaw + 90) % 180 - 90, d.tool(side)[1], delta=0.5)  # the yaw readout's line
        image = desk.overlay(np.zeros((800, 1280, 3), np.uint8), tools, pads)
        u, v = (round(c) for c in desk.pixel(*pads["right"][0]))
        self.assertGreater(image[v, u].sum(), 300)  # a fingertip dot in the right arm's orange

    def test_wrist_arrows_show_world_x_right_and_y_up_at_standby(self):
        d = desk.desk.Desk(30)  # posed at standby and forwarded, never stepped
        for side, tip in desk.tips(d.model, d.data).items():
            image = desk.wrist(np.zeros((400, 640, 3), np.uint8), d.model, d.data, f"{side}_wrist", tip)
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
        self.assertEqual(desk.expected(None), "Q")  # blank
        self.assertEqual(desk.expected("SA00000001"), "Q")  # unlisted


if __name__ == "__main__":
    unittest.main()
