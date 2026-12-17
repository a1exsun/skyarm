import unittest

import numpy as np

from validation.enclosure import (
    GRID_LIMITS,
    bend,
    checked_indices,
    clearance,
    contact_moment,
    contact_weights,
    crossed,
    distance,
    edge_evidence,
    grid_clock,
    grid_coordinates,
    grid_ledger,
    intrusion,
    local,
    match_trace,
    nearest_pair,
    point_face,
    retained_forces,
    single_option,
    winding,
)


def shell(top):
    """Cube with an adjustable inward fold on its roof."""
    p = np.array(
        [
            [-1, -1, -1],
            [1, -1, -1],
            [1, 1, -1],
            [-1, 1, -1],
            [-1, -1, 1],
            [1, -1, 1],
            [1, 1, 1],
            [-1, 1, 1],
            [0, 0.6, top],
        ],
        float,
    )
    faces = [[0, 2, 1], [0, 3, 2]]
    for i in range(4):
        j = (i + 1) % 4
        faces.extend([[i, j, j + 4], [i, j + 4, i + 4], [i + 4, j + 4, 8]])
    return p[faces]


class Enclosure(unittest.TestCase):
    def test_all_corners_inside_but_edge_out(self):
        tri = shell(0.65)
        h = np.array([0.8, 0.6, 0.8])
        data = edge_evidence(tri, h)
        np.testing.assert_allclose(data["corners"], 1)
        self.assertEqual(intrusion(tri, h).sum(), 3)
        self.assertEqual(len(data["outside"]), 1)
        self.assertGreater(data["outside"][0]["length_mm"], data["outside"][0]["midpoint_distance_mm"])

    def test_control_and_tangent(self):
        tri = shell(1)
        self.assertFalse(intrusion(tri, np.ones(3)).any())
        self.assertAlmostEqual(winding(tri, np.zeros(3)), 1)
        self.assertAlmostEqual(winding(tri, [3, 0, 0]), 0)
        self.assertAlmostEqual(distance(tri, np.array([0, 0, 1.2])), 0.2)

    def test_no_corner_or_edge_in_face(self):
        tri = np.array([[[-4, -3, 0], [4, -3, 0], [0, 4, 0]]], float)
        self.assertTrue(intrusion(tri, np.ones(3))[0])
        self.assertFalse(intrusion(tri + np.array([4.95, 4.95, 0]), np.ones(3))[0])

    def test_transform(self):
        p = np.array([[3.0, 4, 5]])
        q = np.array([[0.5, 0.5, 0.5, 0.5]])
        np.testing.assert_allclose(local(np.array([[[3.0, 5, 5]]]), p, q), [[[1, 0, 0]]])

    def test_flat_slide_rotate_stretch_and_fold(self):
        ref = np.array([[0.0, 0, 0], [1, 0, 0], [0, 1, 0], [1, 1, 0]])
        frames = np.stack([ref, ref[:, [2, 0, 1]] + 4, ref * [2, 1, 1], ref])
        frames[3, 3, 2] = 0.05
        data = bend(frames, np.array([[0, 1, 2], [2, 1, 3]]))
        for key in ["plane_rms_mm", "span_mm", "angle_change_deg"]:
            np.testing.assert_allclose(data[key][:3], 0, atol=1e-7)
            self.assertGreater(data[key][3], 1)
        self.assertGreater(data["strain_pct"][2], 90)
        self.assertLess(data["shape_rms_mm"][1], 1e-8)

    def test_clearance(self):
        a = np.array([[[0.0, 0, 0], [1, 0, 0], [0, 1, 0]]])
        b = np.array([[[0.25, 0.25, -1.0], [0.25, 0.25, 1], [0.5, 0.5, 1]]])
        self.assertEqual(clearance(a, b), 0)
        self.assertAlmostEqual(clearance(a, a + [0, 0, 0.002]), 0.002)

    def test_crossing_sheet(self):
        surface = shell(1).reshape(-1, 3)
        outer = np.stack([surface] * 3)
        faces = np.arange(len(surface)).reshape(-1, 3)
        inside = np.array([[0.0, 0, 0], [0.4, 0, 0], [0, 0.4, 0]])
        sheet = np.stack([inside, inside, inside + 2])
        sheet[1, 1, 2] = 1.5
        self.assertEqual(crossed(outer, sheet, faces, np.array([[0, 1, 2]])), [1, 2])

    def test_pair_witness(self):
        a = np.array([[[-2.0, 0, 0], [2, 0, 0], [0, -1, 0]]])
        b = np.array([[[0.0, -1, 2], [0, 1, 2], [0, 0, 3]]])
        candidates = np.concatenate((b, b - [0, 0, 2.5], b + [0, 0, 3]))
        np.testing.assert_allclose(nearest_pair(a, candidates), [[2, 0, 5]])
        np.testing.assert_allclose(nearest_pair(candidates, a), [[2], [0], [5]])

    def test_invalid_indices(self):
        for field in range(3):
            for value in (-1, 0.5, np.nan, np.inf, 4):
                row = [1.0, 1.0, 1.0]
                row[field] = value
                with self.assertRaises(ValueError):
                    checked_indices(row, (4, 4, 4))

    def test_witness_mismatch(self):
        a = np.arange(6)
        match_trace({"nodes": a}, {"nodes": a.copy()})
        for changed in (a[::-1], a.astype(float)):
            with self.assertRaises(ValueError):
                match_trace({"nodes": a}, {"nodes": changed})

    def test_point_face(self):
        a = np.array([[[0.0, 0, 0], [1, 0, 0], [0, 1, 0]]] * 3)
        np.testing.assert_allclose(point_face(a, np.array([[0.2, 0.3, 0.1], [2, 0, 0], [1, 1, 0]])), [0.1, 1, 2**-0.5])

    def test_single_option(self):
        xml = "<mujoco><option {}/></mujoco>"
        for name, opt in (
            ("base", ""),
            ("cg", 'solver="CG"'),
            ("dense", 'jacobian="dense"'),
            ("tight", 'ccd_tolerance="1e-10"'),
        ):
            single_option(xml.format(""), xml.format(opt), name)
            with self.assertRaises(ValueError):
                single_option(xml.format(""), xml.format(opt + ' timestep=".001"'), name)
        with self.assertRaises(ValueError):
            single_option(xml.format(""), xml.format('solver="CG" jacobian="dense"'), "cg")

    def test_contact_weights(self):
        tri = np.array([[0.0, 0, 0], [1, 0, 0], [0, 1, 0]])
        for p, w in [([0.2, 0.3, 4], [0.5, 0.2, 0.3]), ([1, 1, 1], [0, 0.5, 0.5]), ([2, -1, 0], [0, 1, 0])]:
            np.testing.assert_allclose(contact_weights(tri, np.array(p)), w)

    def test_contact_moment(self):
        result = contact_moment(np.array([[0.0, 0, 0], [0.001, 0, 0]]), 1, (np.eye(3), np.array([1, 0.3, 0, 0, 0, 0])))
        np.testing.assert_allclose(result["total_Nmm"], [0, 0, 0.3])
        np.testing.assert_allclose(result["normal_Nmm"], 0)

    def test_missing_force(self):
        result = contact_moment(np.array([[0.0, 0, 0], [0.001, 0, 0]]), 1, None)
        self.assertEqual(set(result), {"bound_Nmm"})

    def test_misaligned_force(self):
        with self.assertRaisesRegex(ValueError, "misaligned"):
            retained_forces(np.zeros((2, 10)), np.array([1, 0]), np.zeros((2, 3, 3)), np.zeros((2, 6)), 0, "")

    def test_grid_clock(self):
        self.assertEqual(grid_clock(np.arange(3000) * 0.0005, 0.0005), 2)
        for t in (np.arange(1499) * 0.001, (np.arange(1500) + 1) * 0.001):
            with self.assertRaises(ValueError):
                grid_clock(t, 0.001)

    def test_grid_coordinates(self):
        xy = np.array([[0.0, 0], [1, 0], [1, 1], [0, 1]])
        faces = np.array([[0, 1, 2], [0, 2, 3]])
        p = np.array([[0.5, 0.5], [0.5, 0.25], [0.25, 0.75]])
        w = grid_coordinates(xy, faces, p)
        np.testing.assert_allclose(w @ xy, p)
        np.testing.assert_allclose(w @ [1, 0, 1, 0], [1, 0.75, 0.5])
        with self.assertRaises(ValueError):
            grid_coordinates(xy, faces, [[2, 0]])

    def test_grid_ledger(self):
        names = ["fine1000", "coarse500", "coarse1000"]
        rows = [dict(stem="grid", status="rules", limits=GRID_LIMITS)]
        rows.extend(dict(stem=name, status="planned") for name in names)
        start = dict(stem=names[0], status="started")
        fail = dict(stem=names[0], status="failed")
        grid_ledger([*rows, start, fail])
        for malformed in (
            [*rows, start, start],
            [*rows, start, fail, start],
            [*rows, dict(start, stem="unknown")],
            [dict(rows[0], limits={}), *rows[1:]],
        ):
            with self.assertRaises(ValueError):
                grid_ledger(malformed)
