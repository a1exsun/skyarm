import json
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

import numpy as np

GRADER = Path(__file__).resolve().parent / "j02_landing.py"


def trial(root, lane, grip_at=None, lanes=None, final=(0.7, 0.0, 0.03), also=None):
    """Synthetic sealed desk trial: the parcel rests on one receiver for 600 steps (and on a second one, also)."""
    folder = root
    geoms = ["feed_belt", "receive_A", "receive_B", "feed_000", "left_gripper_link1", "right_link7", "post0"]
    steps = np.arange(600)
    other = np.full(600, geoms.index("receive_" + lane))
    if grip_at is not None:
        other[grip_at] = geoms.index("left_gripper_link1")
    pairs = np.stack([np.full(600, 3), other], 1)
    if also:
        pairs = np.vstack([pairs, np.stack([np.full(600, 3), np.full(600, geoms.index("receive_" + also))], 1)])
        steps = np.r_[steps, steps]
    if grip_at is not None:
        pairs[grip_at - 1] = [4, 5]  # one left-right arm touch
        pairs[grip_at - 2] = [6, 5]  # one arm-post touch
    np.savez(
        folder / "t.npz",
        contact_step=steps,
        contact_geom=pairs,
        contact_force=np.tile([0.0, 0.0, -1.7, 0, 0, 0], (len(steps), 1)),
        contact_frame=np.tile(np.eye(3).ravel(), (len(steps), 1)),
        contact_dist=np.full(len(steps), -1e-4),
    )
    np.savez(folder / "final.npz", parcel=np.array(final))
    report = dict(geoms=geoms, steps=600, blocks=[[0, 600, "t.npz"]], fixture=0, commands=4)
    if lanes:
        report["lanes"] = lanes
    (folder / "report.json").write_text(json.dumps(report))


def grade(root, expected):
    out = subprocess.run([sys.executable, "-I", str(GRADER), str(root), expected], capture_output=True, check=True)
    return json.loads(out.stdout)


class Landing(unittest.TestCase):
    def test_single_receiver_carrying_is_the_lane(self):
        with tempfile.TemporaryDirectory() as tmp:
            trial(Path(tmp), "B")
            result = grade(Path(tmp), "B")
        self.assertEqual((result["actual"], result["correct"]), ("B", True))
        self.assertEqual(result["positive_steps"]["B"], 600)
        self.assertEqual(result["arm_arm_contact_steps"], 0)
        self.assertEqual(result["arm_structure_contact_steps"], {})

    def test_gripper_in_tail_is_not_a_delivery(self):
        with tempfile.TemporaryDirectory() as tmp:
            trial(Path(tmp), "A", grip_at=550)
            result = grade(Path(tmp), "A")
        self.assertIsNone(result["actual"])
        self.assertFalse(result["correct"])
        self.assertEqual(result["arm_arm_contact_steps"], 1)
        self.assertEqual(result["arm_structure_contact_steps"], {"right_link7|post0": 1})

    def test_desk_grades_by_the_lane_under_the_centre_of_mass(self):
        lanes = {"A": [0.11, 0.71, 0.01, 0.37], "B": [0.11, 0.71, -0.37, -0.01]}
        for final, want in (((0.3, 0.05, 0.03), "A"), ((0.3, -0.2, 0.03), "B"), ((0.3, 0.0, 0.03), None)):
            with tempfile.TemporaryDirectory() as tmp:
                trial(Path(tmp), "A", lanes=lanes, final=final, also="B")  # straddles both pads
                self.assertEqual(grade(Path(tmp), "A")["actual"], want)
        with tempfile.TemporaryDirectory() as tmp:
            trial(Path(tmp), "A", grip_at=550, lanes=lanes, final=(0.3, 0.05, 0.03))
            self.assertIsNone(grade(Path(tmp), "A")["actual"])


if __name__ == "__main__":
    unittest.main()
