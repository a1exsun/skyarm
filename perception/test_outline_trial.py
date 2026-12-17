"""Synthetic P03 controls. No physics steps or exposures."""

import unittest

import numpy as np

from perception import outline_capture, outline_read, outline_score


class TestOutlineTrial(unittest.TestCase):
    def test_stop_required(self):
        for status in ("timeout", "rejected"):
            result = outline_read.aim({}, dict(status=status), 0)
            self.assertIsNone(result["lens"])
            self.assertEqual(result["reasons"], ["arrival_unconfirmed"])

    def test_pair(self):
        pose = dict(x=0, y=0, length=0.06, width=0.06, height=0.06, yaw=0)
        request = dict(lens="offset_0", wide=dict(shot=1, geometry_step=10), pose=pose, reasons=[])
        frame = dict(
            camera="offset_0",
            shot=2,
            t=0.022,
            focal=400 / np.tan(np.radians(5.75)),
            depth=np.ones((800, 1280), np.float32),
            rgb=np.zeros((800, 1280, 3), np.uint8),
        )
        for delta in (dict(shot=3), dict(camera="offset_1"), dict(t=np.nan), dict(focal=400)):
            with self.assertRaises(ValueError):
                outline_read.scan(request, frame | delta)

    def test_clearance(self):
        aabb = np.array([[0, 0, 0, 0.01, 0.01, 0.02]] * 3)
        positions = np.array([[0, 0, 0.06], [0, 0, 0.12], [0, -0.44, 0.12]])
        matrices = np.tile(np.eye(3), (3, 1, 1))
        np.testing.assert_allclose(
            outline_capture.clearance(aabb, positions, matrices, True), [1.26, 1.38, 0.02, np.hypot(0.42, 0.02)]
        )
        for z in (0.12, 1.39, np.nan):
            positions[0, 2] = z
            with self.assertRaises(ValueError):
                outline_capture.clearance(aabb, positions, matrices, True)

    def test_flag_depth(self):
        q = np.array([[-0.024, 0.014, 0.06], [0.004, 0.014, 0.06], [0.004, -0.014, 0.06], [-0.024, -0.014, 0.06]])
        z = np.full((100, 160), 1.34, np.float32)

        def check():
            return outline_score.shadow(z, 1000, (0, 0), q, -0.010)

        self.assertGreater(check()["projected"], 0)
        self.assertFalse(check()["hit"])
        z[:, 67:77] = 1.279
        self.assertTrue(check()["hit"])
        self.assertFalse(outline_score.shadow(z, 1000, (0, 0), q, 0.019)["hit"])

    def test_unproven(self):
        read = dict(texts=["A"], codes=[dict(text="A")], errors=[], status="ok")
        pred = dict(
            read=read, full=True, outline=[[1, 1], [3, 1], [3, 3], [1, 3]], support=[True], associated=["A"], reasons=[]
        )
        self.assertTrue(outline_score.assess(["A"], pred, [True], None)["accepted"])
        for expected, change, sources in (
            (["A", "B"], {}, [True]),
            (["A"], dict(full=False, reasons=["interior_gap"]), [True]),
            (["A"], {}, []),
            (["A"], dict(read=read | dict(errors=["bad"])), [True]),
        ):
            audit = outline_score.assess(expected, pred | change, sources, None)
            self.assertFalse(audit["accepted"])
            self.assertTrue(audit["misassigned"])
        reject = dict(read=read, full=False, reasons=["foreground_or_invalid"], associated=[])
        for hit in (False, True):
            self.assertEqual(outline_score.assess(["A", "B"], reject, [True], dict(hit=hit))["accepted"], hit)
