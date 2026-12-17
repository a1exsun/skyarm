import unittest

import numpy as np

from validation.pick import (
    bits,
    blocked_fixed,
    contact_breaks,
    coverage_check,
    delivered,
    drum_extent,
    hold_windows,
    inactive,
    inside_quad,
    layer_points,
    owned_touch,
    paired_pose,
    paper_index,
    printed_quad,
    public,
    relative_motion,
    runs,
    section,
    silhouette,
    sole_lane,
    stopping,
    surface,
    touches,
    trigger,
)


class Pick(unittest.TestCase):
    def test_offset_edges(self):
        face = np.array([[0, 0], [4, 0], [4, 4], [0, 4]])
        for quad in [face, face[::-1]]:
            np.testing.assert_allclose(inside_quad(np.array([[2, 2], [4, 3], [2, 5]]), quad), [2, 0, -1])

    def test_drum_extent(self):
        a = np.deg2rad(6)
        half = drum_extent(np.array([0, np.cos(a), np.sin(a)]))
        self.assertAlmostEqual(half[0], 0.03)
        self.assertGreater(half[2], 0.05)

    def test_hold_windows(self):
        samples = np.tile([0.0, 0.97, 0.03, 2, 2, 0.03, 0, 0], (105, 1))
        samples[:, 0] = np.arange(105) - 1
        samples[0] = np.nan
        samples[52, 0] -= 1
        self.assertEqual(runs(hold_windows(samples, 1, True)[1]).tolist(), [[51, 52], [103, 105]])
        samples[-1, 1:6] = [1.01, -0.01, 2, 2, -0.01]
        self.assertTrue(hold_windows(samples, 1, False)[1][-1])
        self.assertFalse(hold_windows(samples, 1, True)[1][-1])
        samples[-1, 1:6] = [0.97, 0.03, 0, 2, 0.03]
        self.assertFalse(hold_windows(samples, 1, True)[1][-1])

    def test_wrong_paper(self):
        sheet = np.array([[0.0, 0.0, 0.0], [0.028, 0, 0], [0.028, 0.028, 0], [0, 0.028, 0]])
        points = sheet * 0.5 + 0.005
        points[:, 2] = 0
        self.assertEqual(printed_quad(points, [sheet + [0.029, 0, 0], sheet]), [1])
        self.assertEqual(printed_quad(points[[1, 0, 2, 3]], [sheet]), [])
        self.assertEqual(printed_quad(points + [0, 0, 0.0011], [sheet]), [])

    def test_local_only(self):
        depth = np.full((800, 1280), 1.34)
        depth[330, 640] = 1.4
        code = dict(corners=[[620, 400], [640, 380], [660, 400], [640, 420]])
        row = coverage_check(dict(x=0, y=0, length=0.06, width=0.06, yaw=0, height=0.06), 0, depth, [code])
        self.assertEqual(row["support"], [True])
        self.assertFalse(row["visible"])

    def test_stop_tail(self):
        pos = np.zeros((501, 3))
        vel = np.zeros_like(pos)
        vel[249, 0] = 0.011
        self.assertEqual(stopping(pos, vel)["first_stable"], 250)
        pos[-1, :2] = 0.0015
        self.assertIsNone(stopping(pos, vel)["first_stable"])

    def test_half_column(self):
        line = np.zeros((444, 2), bool)
        line[63:65] = True
        self.assertTrue(silhouette(line))
        line[65, 1] = True
        self.assertFalse(silhouette(line))
        line[65] = False
        line[66] = True
        self.assertFalse(silhouette(line))

    def test_isolated_stands(self):
        center = np.array([[[0, 0, 0], [0, 0, 0.38]]])
        args = (np.zeros((1, 3)), np.array([[0, 0, 1]]), center, np.full_like(center, 0.02), np.array([1]))
        self.assertEqual(owned_touch(*args, np.array([[1, 1]])).tolist(), [[[True, True]]])
        self.assertEqual(owned_touch(*args, np.array([[1, 2]])).tolist(), [[[True, False]]])

    def test_touch_extension(self):
        pos = np.zeros((1, 3))
        axis = np.array([[0, 0, 1]])
        center = np.array([[[0, 0, -0.38], [0, 0, 0], [0, 0, 0.38], [0.1, 0, 0.76]]])
        hit = touches(pos, axis, center, np.full_like(center, 0.02))
        self.assertEqual(hit.tolist(), [[[False, True, True, False]]])

    def test_reserved_outlet(self):
        force = np.zeros((5, 5))
        hits = np.zeros((5, 444, 2), bool)
        force[2:, 4] = 1
        self.assertEqual(blocked_fixed(force, hits, "C", ()), ["D", "Q"])
        force[3:] = 0
        self.assertEqual(blocked_fixed(force, hits, "B", ("C",)), [])
        hits[1, 273] = True
        self.assertEqual(blocked_fixed(force, hits, None, ("C",)), ["B"])

    def test_return_gaps(self):
        belt = np.array([2.0, 0.0, 2.0, 0.0, 0.0, 0.0, 0.0, 2.0])
        push = np.zeros((8, 2))
        push[3:5] = 1
        push[5, 0] = 1
        lift = push.copy()
        lift[4] *= -1
        z = np.zeros(8)
        row = contact_breaks(belt, push, lift, np.array([0, 2, 3, 4, 5, 7]), z, z, z[:, None], 2)
        self.assertEqual((row["gaps"], row["pair_up"], row["pair_nonpositive"]), (4, 1, 1))
        self.assertEqual((row["partial"], row["no_contact"], row["no_up"]), ([5], [6], 2))

    def test_split_paper(self):
        local = np.array([[-0.02, -0.0301, 0], [-0.01, -0.0301, 0], [-0.01, -0.0301, 0.01], [-0.02, -0.0301, 0.01]])
        self.assertEqual(paper_index(local, "-y", 2)[0], 0)
        local[0, 0] = 0.001
        with self.assertRaises(ValueError):
            paper_index(local, "-y", 2)

    def test_stationary_quarantine(self):
        row = dict(
            moved_mm=0, post_faults=0, end_speed_mm_s=0, positive_steps=[0, 0, 0, 0, 250], belt_mm=[0, 0, 0, 0, 300]
        )
        self.assertIsNone(delivered(row))
        self.assertEqual(delivered(row | dict(moved_mm=300)), "Q")
        self.assertIsNone(delivered(row | dict(moved_mm=300, post_faults=1)))

    def test_square_confirmation(self):
        a = np.array([0, 0, 0.06, 0.06, 0.06, 0])
        self.assertTrue(paired_pose(a, a + [0, 0, 0, 0, 0, 90]))
        self.assertFalse(paired_pose(a, a + [0.0015, 0.0015, 0, 0, 0, 0]))
        self.assertFalse(paired_pose(a, a + [0, 0, 0, 0, 0, 87]))

    def test_mixed_support(self):
        a = np.zeros((4, 5))
        a[0, 0] = a[1, 0] = 1
        a[1:3, 4] = 1
        self.assertEqual(sole_lane(a, 4).tolist(), [False, False, True, False])

    def test_rejected_motion(self):
        goal, ctrl, speed = np.zeros((3, 16)), np.ones((3, 17)), np.zeros((3, 5))
        ctrl[:, -1] = 0
        self.assertTrue(inactive(goal, ctrl, speed))
        for x in (goal, ctrl, speed):
            x[1, 0] += 1
            self.assertFalse(inactive(goal, ctrl, speed))
            x[1, 0] -= 1

    def test_disjoint_grips(self):
        self.assertEqual(runs([True, True, False, True]).tolist(), [[0, 2], [3, 4]])
        self.assertEqual(runs([False]).tolist(), [])

    def test_joint_turn(self):
        r = np.tile(np.eye(3), (2, 2, 1, 1))
        r[1] = [[0, -1, 0], [1, 0, 0], [0, 0, 1]]
        x = np.zeros((2, 2, 3))
        x[0, 0, 0] = x[1, 0, 1] = 1
        self.assertEqual(relative_motion(x, r, [1]), dict(mm=[0], deg=[0]))
        r[1, 0] = np.eye(3)
        self.assertEqual(relative_motion(x, r, [1]), dict(mm=[0], deg=[90]))

    def test_trigger(self):
        event = dict(geometry_step=5, trigger_step=6, delivery_step=6)
        shot = dict(t=0.012, geometry_t=0.01)
        trigger(5, shot, event)
        with self.assertRaises(ValueError):
            trigger(5, shot, event | dict(delivery_step=7))
        with self.assertRaises(ValueError):
            trigger(5, shot | dict(geometry_t=0.012), event)

    def test_public(self):
        receipt = {"status", "speed", "distances", "velocity", "center", "target"}
        keys = {"rgb", "depth", "focal"}
        public(keys, receipt)
        with self.assertRaises(ValueError):
            public(keys | {"id"}, receipt)
        with self.assertRaises(ValueError):
            public(keys, receipt | {"qpos"})

    def test_bits(self):
        x = np.zeros((66, 3))
        y = x.copy()
        y[-1, 0] = -0.0
        self.assertFalse(bits(x, y))
        self.assertTrue(bits(y, y.copy()))

    def test_slice_not_translation(self):
        angle = 0.01
        turn = np.array([[np.cos(angle), 0, np.sin(angle)], [0, 1, 0], [-np.sin(angle), 0, np.cos(angle)]])

        def center(z):
            beams = section([0.001, 0, z], turn)
            hit = np.flatnonzero(beams[0] >= 0)
            return hit.mean()

        self.assertGreater(abs(center(0.0351) - center(0.034)), 2)

    def test_empty_not_identity(self):
        first = section([0, 0, 0.1], np.eye(3))
        second = section([0.05, 0.1, 0.1], np.eye(3))
        np.testing.assert_array_equal(first, second)
        self.assertTrue((first == -1).all())

    def test_nearest(self):
        tri = np.array([[-0.02, 0, 0.01], [0.02, 0, 0.01], [0, 0, 0.05]])
        mesh = np.stack([tri + [0, 0.1, 0], tri - [0, 0.2, 0]])
        np.testing.assert_allclose(surface(mesh)[:, 4, 3], [0.159, 0.259])
        np.testing.assert_equal(surface(mesh), surface(mesh[::-1]))

    def test_disjoint(self):
        a = np.full((1, 2, 31, 7), -1.0)
        a[:, :, 1, :3] = 0.33
        np.testing.assert_allclose(layer_points(a, 0), [[-0.016, 0, 0.007]])
        a[:, :, 1, 4:] = 0.33
        with self.assertRaises(ValueError):
            layer_points(a, 0)
        with self.assertRaises(ValueError):
            layer_points(a, 0.1)
