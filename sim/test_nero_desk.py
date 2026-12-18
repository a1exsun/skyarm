"""Physics checks of the J02 desk's atomic commands, its refusals and stops, and the grade of a real landing.

Commands here are typed by the test, as a panel click would send them. Nothing here is a station entry point.
SKYARM_RUN_SIM=1 sim/.venv/bin/python -m unittest sim.test_nero_desk
"""

import json
import os
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path
from unittest import mock

import numpy as np

from sim import nero_desk as nd
from sim import nero_mixed as mixed

GRADER = Path(__file__).resolve().parents[1] / "evaluation/j02_landing.py"
BOX = 11  # a small box (seed 11)
NARROW = 30  # a 121 x 84 x 74 mm box lying across the belt: its 84 mm side fits the stock 100 mm opening
WIDE = 5006  # a 347 x 270 x 34 mm envelope, yawed: no side fits the opening
TALL = 5038  # a 144 mm tall box
BAG = 5025  # a 361 x 277 x 108 mm soft bag, on the bag plate


def run(d, seconds):
    for _ in range(round(seconds / 0.002)):
        d.step()


@unittest.skipUnless(os.environ.get("SKYARM_RUN_SIM"), "physics; set SKYARM_RUN_SIM=1")
class Atomic(unittest.TestCase):
    def setUp(self):
        self.d = nd.Desk(BOX)

    def test_jog_moves_the_tool_by_the_step(self):
        d = self.d
        before = d.tool("left")[0]
        self.assertEqual(d.command("jog", ("z", -20)), "left arm moving")
        run(d, 2)
        np.testing.assert_allclose(d.tool("left")[0] - before, [0, 0, -0.02], atol=0.002)
        self.assertEqual(d.command("jog", ("x", 7)), "refused: unknown jog")

    def test_a_jog_sent_while_moving_follows_on(self):
        d = self.d
        before = d.tool("left")[0]
        d.command("jog", ("z", -20))
        run(d, 0.3)
        self.assertEqual(d.command("jog", ("x", 20)), "left arm moving")
        run(d, 4)
        np.testing.assert_allclose(d.tool("left")[0] - before, [0.02, 0, -0.02], atol=0.002)

    def test_turn_changes_only_the_heading(self):
        d = self.d
        tip, yaw, _ = d.tool("right")
        d.command("arm", "right")
        d.command("turn", 15)
        run(d, 2)
        tip2, yaw2, _ = d.tool("right")
        self.assertAlmostEqual(yaw2 - yaw, 15, delta=1)
        np.testing.assert_allclose(tip2, tip, atol=0.003)

    def test_point_moves_above_the_surface(self):
        d = self.d
        d.command("point", np.array([-0.1, 0.05, 0.0]))
        run(d, 5)
        np.testing.assert_allclose(d.tool("left")[0], [-0.1, 0.05, nd.HOVER], atol=0.003)
        self.assertEqual(d.log[-1][1:], ["left", "point", [-100, 50, 0], "left arm moving"])
        json.dumps(d.log)  # sealed as commands.json

    def test_gripper_closes_and_opens(self):
        d = self.d
        d.command("grip", "close")
        run(d, 1.5)
        self.assertLess(d.gripper("left")[0], 5)
        d.command("grip", "open")
        run(d, 1.5)
        self.assertGreater(d.gripper("left")[0], 95)

    def test_home_returns_to_standby(self):
        d = self.d
        start = d.tool("left")[0]
        d.command("jog", ("y", -50))
        run(d, 2)
        d.command("home")
        run(d, 3)
        np.testing.assert_allclose(d.tool("left")[0], start, atol=0.003)

    def test_belt_runs_and_stops(self):
        d = self.d
        x0 = d.parcel()[0]
        d.command("belt", "run")
        run(d, 1.5)
        d.command("belt", "stop")
        run(d, 1)
        x1 = d.parcel()[0]
        run(d, 1)
        self.assertGreater(x1 - x0, 0.1)
        self.assertAlmostEqual(d.parcel()[0], x1, delta=0.002)

    def test_the_belt_stops_by_itself_when_a_parcel_reaches_its_end(self):
        d = self.d
        d.command("belt", "run")
        run(d, 10)
        self.assertEqual((d.speed, d.history[-1]), (0.0, "belt stopped: a parcel reached the belt end"))
        x = d.parcel()[0]
        self.assertTrue(-0.25 < x < nd.EYE_X, x)  # resting in front of both arms, on the belt
        self.assertEqual(d.command("belt", "run"), "refused: a parcel is at the belt end")

    def test_unreachable_point_is_refused_and_nothing_moves(self):
        d = self.d
        q = d.q("left")
        self.assertEqual(d.command("point", np.array([1.5, 0.0, 0.0])), "refused: outside both arms' reach")
        run(d, 1)
        np.testing.assert_allclose(d.q("left"), q, atol=1e-3)
        self.assertIsNone(d.motion["left"])

    @mock.patch.object(nd.Desk, "at_end", return_value=False)  # the belt carries it onto the pads, the quick way
    def test_a_point_move_passes_over_a_tall_parcel_on_its_way(self, _):
        d = nd.Desk(TALL)
        d.command("belt", "run")
        while d.parcel()[0] < 0.30:
            d.step()
        d.command("belt", "stop")
        run(d, 1)
        p = d.parcel()
        d.command("arm", "right")
        self.assertEqual(d.command("point", np.array([0.512, -0.314, 0.0])), "right arm moving")
        run(d, 10)
        np.testing.assert_allclose(d.tool("right")[0], [0.512, -0.314, nd.HOVER], atol=0.005)
        np.testing.assert_allclose(d.parcel(), p, atol=0.005)  # the straight line from standby shoved it 85 mm

    def test_a_point_only_the_other_arm_reaches_names_that_arm(self):
        d = self.d
        q = d.q("left")
        said = d.command("point", np.array([-0.2, -0.3, 0.0]))
        self.assertEqual(said, "refused: outside left arm reach, the right arm reaches it")
        self.assertIsNone(d.motion["left"])
        d.command("arm", "right")
        self.assertEqual(d.command("point", np.array([-0.2, -0.3, 0.0])), "right arm moving")
        np.testing.assert_allclose(d.q("left"), q, atol=1e-6)

    def test_standby_is_a_tool_down_ready_pose_tucked_upstream(self):
        for side, y in (("left", 0.25), ("right", -0.25)):
            tip, yaw, tilt = self.d.tool(side)
            np.testing.assert_allclose(tip, [-0.2, y, 0.35], atol=0.002)
            self.assertLess(tilt, 1)
            self.assertLess(abs(yaw), 1)

    def test_path_into_the_other_arm_is_refused(self):
        d = self.d
        d.command("arm", "right")
        d.command("point", np.array([0.0, 0.0, 0.10 - nd.HOVER]))
        run(d, 3)
        d.command("arm", "left")
        q = d.q("left")
        self.assertTrue(d.command("point", np.array([0.0, 0.0, 0.10 - nd.HOVER])).startswith("refused: would hit"))
        run(d, 1)
        np.testing.assert_allclose(d.q("left"), q, atol=1e-3)

    def test_crossing_arms_stop_on_contact_and_can_back_away(self):
        d = self.d
        d.command("arm", "right")
        d.command("point", np.array([0.0, 0.05, 0.12 - nd.HOVER]))
        d.command("arm", "left")
        d.command("point", np.array([0.0, -0.05, 0.12 - nd.HOVER]))
        run(d, 4)
        self.assertTrue(d.message.startswith("stopped:"), d.message)
        self.assertEqual(d.motion, {"left": None, "right": None})
        for side in nd.SIDES:
            d.command("arm", side)
            d.command("home")
            run(d, 4)
        self.assertEqual(d._forbidden(d.data), {})

    def test_an_arm_stopped_just_past_a_joint_limit_can_still_go_home(self):
        d = self.d
        past = nd.STANDBY["left"].copy()
        past[1] = d.kin.low[1] - 0.004  # a contact pressed joint 2 past its limit when the stop came
        with mock.patch.object(d, "q", return_value=past):
            d.command("stop")
        self.assertEqual(d.command("home"), "left arm moving")

    def test_stop_holds_both_arms_and_the_belt(self):
        d = self.d
        d.command("belt", "run")
        d.command("jog", ("y", -50))
        run(d, 0.3)
        self.assertEqual(d.command("stop"), "stopped: arms held, belt off")
        q, x = d.q("left"), d.parcel()[0]
        run(d, 1)
        np.testing.assert_allclose(d.q("left"), q, atol=0.01)
        self.assertAlmostEqual(d.parcel()[0], x, delta=0.01)


@unittest.skipUnless(os.environ.get("SKYARM_RUN_SIM"), "physics; set SKYARM_RUN_SIM=1")
class Reach(unittest.TestCase):
    """The working range Skydive sees: where parcels stop, where lanes are, and the outline drawn on the overview."""

    @classmethod
    def setUpClass(cls):
        cls.d = nd.Desk(BOX)

    def test_the_stop_zone_of_the_belt_is_within_some_arm(self):
        xs, ys = np.arange(-0.25, 0.09, 0.05), np.arange(-0.30, 0.31, 0.05)
        both = self.d.reach_grid("left", xs, ys, nd.HOVER) | self.d.reach_grid("right", xs, ys, nd.HOVER)
        self.assertTrue(both.all(), np.argwhere(~both))

    def test_both_arms_point_straight_down_over_the_belt_centre(self):
        for side in nd.SIDES:
            for x in np.arange(-0.25, 0.09, 0.05):
                d = nd.Desk(BOX)
                d.command("arm", side)
                self.assertEqual(d.command("point", np.array([x, 0.0, 0.0])), f"{side} arm moving")
                self.assertLess(d.tool(side, d.aim[side])[2], 1, (side, x))

    def test_every_lane_has_a_drop_square_within_one_arm_while_holding(self):
        for lane, (y, half) in mixed.DESK_LANES.items():
            x0, x1 = mixed.DESK_X - mixed.DESK_LONG, mixed.DESK_X + mixed.DESK_LONG
            xs, ys = np.arange(x0, x1 + 1e-9, 0.0625), np.linspace(y - half, y + half, 5 if half < 0.15 else 6)
            side = "left" if y > 0 else "right"
            mask = self.d.reach_grid(side, xs, ys, 0.15)
            squares = [mask[i : i + 5, j : j + 5].all() for i in range(len(xs) - 4) for j in range(len(ys) - 4)]
            self.assertTrue(any(squares), f"lane {lane}: no 0.25 m square in {side} reach\n{mask.astype(int)}")

    def test_the_overview_outline_matches_fresh_solves(self):
        xs, ys = np.arange(-0.6, 0.61, 0.15), np.arange(-0.5, 0.51, 0.25)
        mask = self.d.reach_grid("left", xs, ys, nd.HOVER)
        fresh = nd.Desk(BOX)
        for i, x in enumerate(xs):
            for j, y in enumerate(ys):
                said = fresh.command("point", np.array([x, y, 0.0]))
                self.assertEqual(not said.startswith("refused: outside"), mask[i, j], (x, y, said))
                # next point from standby again
                fresh.motion["left"], fresh.aim["left"] = None, nd.STANDBY["left"].copy()

    def test_an_idle_arm_at_standby_blocks_few_of_the_other_arms_moves(self):
        d = nd.Desk(BOX)
        blocked = []
        for x in np.arange(-0.3, 0.71, 0.2):
            for y in np.arange(-0.45, 0.46, 0.15):
                d.aim["left"] = nd.STANDBY["left"].copy()
                try:
                    d._path("left", d._solve("left", np.array([x, y, 0.06])))
                except nd.Refused as exc:
                    if "hit" in str(exc):
                        blocked.append((round(x, 2), round(y, 2)))
        self.assertLessEqual(len(blocked), 1, blocked)


def footprint(d):
    """The rigid parcel's half extents along world x and y: its outline as the overview shows it."""
    rot = d.data.xmat[d.model.body("feed_000").id].reshape(3, 3)
    return np.abs(rot[:2]) @ (np.array(d.item["size"]) / 2)


def shove(d, side, axis, step, start, done):
    """Closed fingers clicked down beside the parcel, lowered 40 mm, then jogged along +axis until done() or a
    refusal (at most 30 jogs); then up and home."""
    d.command("arm", side)
    d.command("grip", "close")
    d.command("point", np.array([*start, 0.0]))
    run(d, 7)
    for _ in range(2):
        d.command("jog", ("z", -20))
        run(d, 2)
    for _ in range(30):
        if done() or d.command("jog", (axis, step)).startswith("refused"):
            break
        run(d, 2.5)
    d.command("jog", ("z", 50))
    run(d, 2)
    d.command("home")
    run(d, 8)


def pick(d):
    """Bring the parcel down the belt, then pick it with the left arm tool down, as a panel operator would."""
    d.command("belt", "run")
    while d.parcel()[0] < -0.12:
        d.step()
    d.command("belt", "stop")
    run(d, 1)
    p = d.parcel()
    d.command("point", np.array([p[0], p[1], 2 * p[2]]))  # the box top
    run(d, 4)
    while d.tool("left", d.aim["left"])[0][2] > p[2] + 0.005:
        d.command("jog", ("z", -20 if d.tool("left", d.aim["left"])[0][2] > p[2] + 0.025 else -5))
        run(d, 1.5)
    d.command("grip", "close")
    run(d, 1.5)
    return p


@unittest.skipUnless(os.environ.get("SKYARM_RUN_SIM"), "physics; set SKYARM_RUN_SIM=1")
class Grip(unittest.TestCase):
    def test_closing_on_nothing_reads_no_force(self):
        d = nd.Desk(BOX)
        d.command("grip", "close")
        run(d, 1.5)
        gap, press = d.gripper("left")
        self.assertLess(gap, 5)
        self.assertEqual(press, [0.0, 0.0])

    def test_closing_on_a_box_reads_the_squeeze_and_lifts_it(self):
        d = nd.Desk(NARROW)
        p = pick(d)
        gap, press = d.gripper("left")
        self.assertAlmostEqual(gap, 1000 * min(d.item["size"][:2]), delta=3)  # the fingers stop on the box
        for f in press:
            self.assertGreater(f, 3)  # each finger takes about half the stock servo's 10 N
        for _ in range(4):
            d.command("jog", ("z", 20))
            run(d, 1.5)
        self.assertGreater(d.parcel()[2] - p[2], 0.05)  # 80 mm commanded, the first few taken up as the grip sets
        self.assertGreater(min(d.gripper("left")[1]), 3)


@unittest.skipUnless(os.environ.get("SKYARM_RUN_SIM"), "physics; set SKYARM_RUN_SIM=1")
class Grade(unittest.TestCase):
    def test_a_box_carried_onto_lane_q_grades_as_q(self):
        d = nd.Desk(NARROW)
        pick(d)
        d.command("jog", ("z", 50))
        run(d, 2)
        y, _ = mixed.DESK_LANES["Q"]
        d.command("point", np.array([0.25, y, 0.10]))  # 0.15 m over the lane, the box hanging below the fingers
        run(d, 5)
        d.command("jog", ("z", -50))
        run(d, 2)
        d.command("grip", "open")
        run(d, 1.5)
        d.command("home")
        run(d, 8)
        with tempfile.TemporaryDirectory() as tmp:
            folder = d.seal(Path(tmp) / "trial")
            out = subprocess.run([sys.executable, "-I", str(GRADER), str(folder), "Q"], capture_output=True, check=True)
        result = json.loads(out.stdout)
        self.assertEqual((result["actual"], result["correct"]), ("Q", True), result)
        self.assertEqual(result["arm_arm_contact_steps"], 0)

    @mock.patch.object(nd.Desk, "at_end", return_value=False)  # the belt carries it onto the pads, the quick way
    def test_closed_fingers_pressing_on_a_parcel_drag_it_along_the_pads(self, _):
        d = nd.Desk(WIDE)
        d.command("belt", "run")
        run(d, 9)  # off the belt end onto the pads
        d.command("belt", "stop")
        run(d, 2)
        p = d.parcel()
        side = "left" if p[1] > 0 else "right"
        d.command("arm", side)
        d.command("grip", "close")
        d.command("point", np.array([p[0], p[1], 2 * p[2] - nd.HOVER - 0.005]))  # 5 mm into its top
        run(d, 7)
        self.assertGreater(min(d.gripper(side)[1]), 3)
        for _ in range(2):
            d.command("jog", ("y", -50))
            run(d, 2.5)
        self.assertLess(d.parcel()[1] - p[1], -0.07)

    def test_the_bag_plate_carries_a_bag_to_the_belt_end_and_stops_there(self):
        d = nd.Desk(BAG)
        start = d.parcel()[0]
        d.command("belt", "run")
        run(d, 8)
        plate = d.model.geom("feed_plate").id
        front = d.data.geom_xpos[plate][0] + d.model.geom_size[plate][0]
        belt = d.model.geom("feed_belt").id
        self.assertLess(front, d.model.geom_pos[belt][0] + d.model.geom_size[belt][0] + 0.003)  # never over a lane
        self.assertGreater(d.parcel()[0] - start, 0.3)  # the bag rode it

    def test_a_closed_gripper_pushes_a_bag_off_the_belt_end_whole(self):
        d = nd.Desk(BAG)
        nodes = [b for b in range(d.model.nbody) if d.model.body(b).name.startswith("feed_000_")]
        self.assertLessEqual(len(nodes), 100)  # 361 x 277 x 108 mm: cheap enough to run near real time
        d.command("belt", "run")
        run(d, 8)
        d.command("belt", "stop")
        run(d, 1)
        p, h = d.parcel(), d.item["size"][2]
        d.command("grip", "close")
        d.command("point", np.array([d.data.xpos[nodes][:, 0].min() - 0.03, p[1] + 0.1, h / 2 - nd.HOVER]))
        run(d, 5)
        for _ in range(10):
            d.command("jog", ("x", 50))
            run(d, 2.5)
        d.command("jog", ("z", 50))
        run(d, 2)
        d.command("home")
        run(d, 9)
        z = d.data.xpos[nodes][:, 2]
        self.assertGreater(z.max() - z.min(), 0.8 * h)  # still a bag, not smeared flat
        with tempfile.TemporaryDirectory() as tmp:
            folder = d.seal(Path(tmp) / "trial")
            out = subprocess.run([sys.executable, "-I", str(GRADER), str(folder), "Q"], capture_output=True, check=True)
        self.assertEqual(json.loads(out.stdout)["actual"], "Q")

    @mock.patch.object(nd.Desk, "at_end", return_value=False)  # the belt carries it onto the pads, the quick way
    def test_a_flat_parcel_too_wide_to_grip_is_pushed_into_lane_a(self, _):
        d = nd.Desk(WIDE)
        a, b, h = d.item["size"]
        reach, low = np.hypot(a, b) / 2 + 0.03, h / 2 - nd.HOVER  # fingers behind it at half its height
        d.command("belt", "run")
        while d.parcel()[0] < -0.15:
            d.step()
        d.command("belt", "stop")
        run(d, 1)
        p = d.parcel()
        # The left arm shoves it towards -y on the belt; the belt carries it onto the pads; then each arm in turn
        # shoves it further towards -y as far as it reaches, closed fingers behind its +y side.
        d.command("grip", "close")
        d.command("point", np.array([p[0], p[1] + reach, low]))
        run(d, 5)
        for _ in range(5):
            d.command("jog", ("y", -50))
            run(d, 2.5)
        d.command("home")
        run(d, 6)
        d.command("belt", "run")
        run(d, 5)  # the belt carries it off its end onto the pads
        d.command("belt", "stop")
        run(d, 2)
        self.assertGreater(d.parcel()[0], 0.25)
        for side in nd.SIDES:
            d.command("arm", side)
            d.command("grip", "close")
            p = d.parcel()
            self.assertEqual(d.command("point", np.array([p[0], p[1] + reach, low])), f"{side} arm moving")
            run(d, 5)
            for _ in range(8):
                if d.parcel()[1] < -0.40 or d.command("jog", ("y", -50)).startswith("refused"):
                    break
                run(d, 2.5)
            d.command("jog", ("z", 50))
            run(d, 2)
            d.command("home")
            run(d, 6)
        with tempfile.TemporaryDirectory() as tmp:
            folder = d.seal(Path(tmp) / "trial")
            out = subprocess.run([sys.executable, "-I", str(GRADER), str(folder), "A"], capture_output=True, check=True)
        result = json.loads(out.stdout)
        self.assertEqual((result["actual"], result["correct"]), ("A", True), result)
        self.assertEqual(result["arm_arm_contact_steps"], 0)

    def test_b_coded_box_tube_and_flat_are_pushed_into_lane_b(self):
        # The B-coded items Skydive left centred in Q (5035, 5037, 5038), from the start, by clicks a person would
        # make from the overview: belt to the eye, push +x onto the pads with either arm, then each arm in turn
        # pushes +y from the parcel's -y side until it lies wholly in B or the arm's reach ends.
        for seed in (5038, 5035, 5037):
            with self.subTest(seed=seed):
                d = nd.Desk(seed)
                d.command("belt", "run")
                while d.speed and d.data.time < 20:
                    d.step()
                run(d, 1)
                for side in nd.SIDES:  # the gripper body is 164 mm along its closing line, which leads an x push
                    p, (hx, _) = d.parcel(), footprint(d)
                    shove(
                        d, side, "x", 50, (p[0] - hx - 0.10, p[1]), lambda d=d: d.parcel()[0] - footprint(d)[0] > 0.12
                    )
                for side in ("right", "left"):
                    p, (_, hy) = d.parcel(), footprint(d)
                    shove(d, side, "y", 20, (p[0], p[1] - hy - 0.04), lambda d=d: d.parcel()[1] - footprint(d)[1] > 0.2)
                with tempfile.TemporaryDirectory() as tmp:
                    folder = d.seal(Path(tmp) / "trial")
                    out = subprocess.run(
                        [sys.executable, "-I", str(GRADER), str(folder), "B"], capture_output=True, check=True
                    )
                result = json.loads(out.stdout)
                self.assertEqual((result["actual"], result["correct"]), ("B", True), result)
                self.assertEqual((result["arm_arm_contact_steps"], result["arm_structure_contact_steps"]), (0, {}))
        # fingertips pushing low may brush the belt, which the desk allows; no other link touches the station
        touched = result["arm_structure_contact_steps"]
        self.assertEqual({k: n for k, n in touched.items() if "_gripper_link" not in k.split("|")[0]}, {})


if __name__ == "__main__":
    unittest.main()
