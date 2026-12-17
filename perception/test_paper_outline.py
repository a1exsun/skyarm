"""Fixed synthetic planes and static model bounds only."""

import unittest

import numpy as np

from perception import paper_offset
from perception import paper_outline as outline


def plane(x=0.0, y=0.0, yaw=0.0, height=800):
    pose = dict(x=x, y=y, yaw=yaw, height=0.06, length=0.06, width=0.06)
    axis, _ = outline.choose(pose, height)
    focal = height / 2 / np.tan(np.radians(11.5 / 2))
    scale = focal / 1.34
    cx = (1.6 * height - 1) / 2 + (x - 0.1) * scale
    cy = (height - 1) / 2 - (y - axis) * scale
    u = (np.arange(height * 8 // 5) - cx) / scale
    v = (cy - np.arange(height)[:, None]) / scale
    c, s = np.cos(np.radians(yaw)), np.sin(np.radians(yaw))
    depth = np.where((abs(c * u + s * v) < 0.03) & (abs(c * v - s * u) < 0.03), 1.34, 1.40).astype(np.float32)
    q = (np.array([[-9, -9], [9, -9], [9, 9], [-9, 9]]) * 0.001 * scale + [cx, cy]).tolist()
    read = dict(status="ok", errors=[], texts=["public"], codes=[dict(text="public", corners=q)])
    return pose, axis, depth, read, (round(cx), round(cy))


class OutlineTest(unittest.TestCase):
    def test_placement(self):
        audit = paper_offset.audit()
        self.assertEqual((audit["cameras"], audit["sensors"], audit["geoms"]), (9, 30, 62))
        for flag, target in zip(audit["screens"], (-14.5, 14.5), strict=True):
            self.assertGreater(flag["plant_gap"], 0)
            self.assertGreater(flag["cargo_gap"], 0.05)
            self.assertGreater(flag["curtain_gap"], 0.028)
            self.assertLess(flag["shadow_mm"][0], target)
            self.assertGreater(flag["shadow_mm"][1], target)
        self.assertGreater(audit["head_gap"], 0.019)
        self.assertGreater(audit["bracket_gap"], 0.50)
        self.assertGreater(audit["station_gap"], 0.45)
        self.assertGreater(audit["nonmount_gap"], 0.039)
        self.assertGreater(min(audit["beams"].values()), 0.017)

    def test_actual_edge(self):
        for h in (800, 1000):
            for y, yaw in ((0.0, 0.0), (-0.285, 45.0), (0.285, -45.0), (0.08, 30.0)):
                p, axis, d, r, _ = plane(-0.02, y, yaw, h)
                p.update(length=0.0615, width=0.061)
                result = outline.inspect(p, axis, d, r, [])
                self.assertEqual(result["associated"], ["public"], result)
                self.assertLess(result["unknown_px"], result["radius_px"])
            self.assertGreater(
                outline.choose(dict(x=-0.02, y=0.08, yaw=45.0, height=0.06, length=0.062, width=0.062), h)[1], 0
            )

    def test_defects(self):
        p, a, d, r, (x, y) = plane()
        for z in (np.nan, 1.28, 1.40):
            damaged = d.copy()
            damaged[y + 50, x] = z
            self.assertFalse(outline.inspect(p, a, damaged, r, [])["associated"])
        for change in (dict(errors=["damaged"]), dict(status="conflict"), dict(codes=[])):
            self.assertFalse(outline.inspect(p, a, d, r | change, [])["associated"])
        self.assertFalse(outline.inspect(p, a, d, r, ["other"])["associated"])

    def test_unseen_strip(self):
        p, a, d, r, (x, y) = plane()
        d[:, x + 35 :] = 1.40
        result = outline.inspect(p, a, d, r, [])
        self.assertIn("unknown_edge", result["reasons"])
        self.assertEqual(result["support"], [True])
        self.assertFalse(result["associated"])

    def test_occlusion(self):
        p, a, d, r, (x, y) = plane()
        d[:, x - 55 : x - 30] = 1.28
        self.assertIn("foreground_or_invalid", outline.inspect(p, a, d, r, [])["reasons"])
        p, a, d, r, _ = plane(y=-0.285)
        self.assertIn("coverage", outline.inspect(p, 0.0, d, r, [])["reasons"])

    def test_touch_and_notch(self):
        p, a, d, r, (x, y) = plane()
        d[y, x:] = 1.34
        self.assertIn("broken_outline", outline.inspect(p, a, d, r, [])["reasons"])
        p, a, d, r, (x, y) = plane()
        d[y - 3 : y + 3, x + 70 :] = 1.4
        self.assertIn("interior_gap", outline.inspect(p, a, d, r, [])["reasons"])
