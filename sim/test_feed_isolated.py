"""k04 must differ from frozen k02 only at the fixed mounting, label and evidence path."""

import unittest
from pathlib import Path

SIM = Path(__file__).resolve().parent


def original():
    return (SIM / "feed_pair_trial.py").read_text()


def normalize(trial):
    return (
        trial.replace("k04", "k02")
        .replace("FEED_ISOLATED.md", "FEED_PAIR.md")
        .replace('        support = spec.worldbody.add_body(name="stand_" + lane)\n', "")
        .replace("plant.plate(support,", "plant.plate(spec.worldbody,")
        .replace(", support, dock.ENTRY,", ", spec.worldbody, dock.ENTRY,")
    )


class Isolated(unittest.TestCase):
    def test_only_mount(self):
        text = (SIM / "feed_isolated_trial.py").read_text()
        self.assertEqual(text.count('support = spec.worldbody.add_body(name="stand_" + lane)'), 1)
        self.assertEqual(text.count("plant.plate(support,"), 1)
        self.assertEqual(text.count(", support, dock.ENTRY,"), 3)
        self.assertEqual(normalize(text), original())

    def test_reject_perturbation(self):
        text = (SIM / "feed_isolated_trial.py").read_text()
        for token in ("1.60", "enc[43:45]", "500", "self.cell.step()", "0.002", "inlet.Gate()"):
            self.assertNotEqual(normalize(text.replace(token, "changed")), original())

    def test_score_thresholds(self):
        new = (SIM / "feed_isolated_score.py").read_text()
        old = (SIM / "feed_pair_score.py").read_text()
        self.assertEqual(
            new[new.index("def local") : new.index("def score")], old[old.index("def local") : old.index("def score")]
        )
