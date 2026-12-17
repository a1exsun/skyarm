"""No captured data, physics or renderer needed."""

import unittest

import numpy as np

from perception import paper_mount, paper_recheck


class StaticTest(unittest.TestCase):
    def test_headers(self):
        frames = [
            dict(
                camera="feed_top" if i == 1 else "scan_0_1",
                shot=i,
                t=0.202,
                focal=(500 if i == 3 else 400) / np.tan(np.radians((45 if i == 1 else 11.5) / 2)),
                sha256=str(i) * 64,
            )
            for i in (1, 2, 3)
        ]
        row = dict(
            step=100,
            receipt=dict(
                status="stopped", speed=0.0, center=0.0, velocity=0.0, target=0.0, bounds=[-0.03, 0.03, -0.03, 0.03]
            ),
            frames=frames,
        )
        paper_recheck.check_header(row)
        for change in (
            dict(t=float("nan")),
            dict(camera="scan_0_0"),
            dict(shot=2),
            dict(focal=1.0),
            dict(text="hidden"),
            dict(sha256="../"),
        ):
            with self.assertRaises(ValueError):
                paper_recheck.check_header(row | dict(frames=frames[:2] + [frames[2] | change]))
        with self.assertRaises(ValueError):
            paper_recheck.check_header(row | dict(answer=[]))

    def test_obstruction(self):
        block = paper_mount.envelope(0, 0, 0.7, 0.05, 0.05, 0.05)
        self.assertEqual(paper_mount.beam_gap([block], 0.0, 0.0, 11.5), 0)
        self.assertGreater(paper_mount.beam_gap([block], 0.0, 0.28, 11.5), 0)
        self.assertEqual(paper_mount.gap(block, block), 0)

    def test_assembly(self):
        evidence = paper_mount.audit()
        self.assertEqual(evidence["collision"], [("feed_top", "pair_0")])
        self.assertEqual((evidence["cameras"], evidence["sensors"], evidence["geoms"]), (9, 30, 62))
        self.assertGreater(evidence["separated"], 0.039)
        self.assertGreater(evidence["plant_gap"], 0.4)
        self.assertGreater(min(evidence["beams"].values()), 0.01)
