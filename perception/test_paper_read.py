"""Only synthetic sensor grids and candidate records."""

import unittest

import numpy as np

from perception import paper_read, paper_score


class PairTest(unittest.TestCase):
    def test_missing_second_fails(self):
        a, b = paper_score.A, paper_score.B
        result = dict(
            read=dict(status="ok", texts=[a], codes=[dict(text=a)], errors=[]),
            associated=[a],
            inside=[True],
            reasons=[],
        )
        self.assertTrue(paper_score.assess([a], result, [True])["ownership"])
        self.assertFalse(paper_score.assess([a], result, [False])["ownership"])
        audit = paper_score.assess([a, b], result, [True])
        self.assertTrue(audit["partial"])
        self.assertFalse(audit["ownership"])
        result.update(
            read=dict(status="conflict", texts=[a, b], codes=[dict(text=a), dict(text=b)], errors=[]),
            associated=[],
            inside=[True, True],
            reasons=["conflict"],
        )
        self.assertTrue(paper_score.assess([a, b], result, [True, True])["ownership"])
        self.assertFalse(paper_score.assess([a, b], result, [True])["ownership"])

    def test_projection(self):
        q = np.array([[-0.014, 0.014, 0.06], [0.014, 0.014, 0.06], [0.014, -0.014, 0.06], [-0.014, -0.014, 0.06]])
        quads = np.stack([q, q + [0.029, 0, 0]])
        d = np.full((1000, 1600), 1.34, np.float32)
        code = dict(text=paper_score.A, corners=[[780, 480], [820, 480], [820, 520], [780, 520]])
        args = (paper_score.EXPECTED[3], quads, d, 4900, (0, 0))
        self.assertTrue(paper_score.on_paper(code, *args))
        self.assertFalse(paper_score.on_paper(code | dict(text=paper_score.B), *args))
        d[480, 780] = 1.0
        self.assertFalse(paper_score.on_paper(code, *args))

    def test_high_grid(self):
        request = dict(
            lens="scan_0_0",
            reasons=[],
            wide=dict(shot=1, geometry_step=100, read=dict(texts=[])),
            pose=dict(x=0.0, y=0.0, height=0.06, yaw=0.0, width=0.06, length=0.06),
        )
        d = np.full((1000, 1600), 1.4, np.float32)
        d[390:610, 690:910] = 1.34
        frame = dict(
            camera="scan_0_0",
            t=0.202,
            shot=3,
            focal=float(500 / np.tan(np.radians(11.5 / 2))),
            depth=d,
            rgb=np.zeros((1000, 1600, 3), np.uint8),
        )
        self.assertEqual(paper_read.high(request, frame)["reasons"], ["none"])
        for bad in (dict(shot=2), dict(depth=d[:800]), dict(t=float("nan")), dict(focal=4000.0)):
            with self.assertRaises(ValueError):
                paper_read.high(request, frame | bad)
        mask = paper_read._surface(d, 800, 500)
        self.assertTrue(paper_read.supported(mask, [[700, 400], [870, 550]]))
        self.assertFalse(paper_read.supported(mask, [[691, 400], [870, 550]]))
