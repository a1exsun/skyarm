import json
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

import numpy as np

GRADER = Path(__file__).resolve().parent / "j02_landing.py"


def trial(root, lane, grip_at=None):
    """Synthetic sealed run: the parcel rests on one receiver for 600 steps."""
    folder = root / "snapshot/sim/out/nero_operator/s/trial"
    folder.mkdir(parents=True)
    geoms = ["feed_belt", "receive_A", "receive_B", "feed_000", "left_gripper_link1", "right_link7", "post0"]
    steps = np.arange(600)
    other = np.full(600, geoms.index("receive_" + lane))
    if grip_at is not None:
        other[grip_at] = geoms.index("left_gripper_link1")
    pairs = np.stack([np.full(600, 3), other], 1)
    if grip_at is not None:
        pairs[grip_at - 1] = [4, 5]  # one left-right arm touch
        pairs[grip_at - 2] = [6, 5]  # one arm-post touch
    np.savez(
        folder / "t.npz",
        qpos=np.zeros((600, 26)),
        contact_step=steps,
        contact_geom=pairs,
        contact_force=np.tile([0.0, 0.0, -1.7, 0, 0, 0], (600, 1)),
        contact_frame=np.tile(np.eye(3).ravel(), (600, 1)),
        contact_dist=np.full(600, -1e-4),
    )
    np.savez(folder / "final.npz", qpos=np.zeros(26))
    report = dict(geoms=geoms, steps=600, blocks=[[0, 600, "t.npz"]], fixture=0, terminal=None, command=None)
    (folder / "report.json").write_text(json.dumps(report))
    (folder / "events.json").write_text(json.dumps([dict(kind="publish", ns=1)]))
    (root / "native.json").write_text(json.dumps(dict(clicks=[])))
    (root / "host.stderr").write_bytes(b"")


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


if __name__ == "__main__":
    unittest.main()
