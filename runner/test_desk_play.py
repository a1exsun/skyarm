"""回放 streams the desk's own item message, then frames up to the recorded step count, then the sealed grade."""

import json
import tempfile
import unittest
from pathlib import Path

from runner import desk_play


class Pub:
    def __init__(self):
        self.msgs = []

    def start(self, build, args, nq):
        self.msgs.append(dict(type="item", build=build, nq=nq))

    def frame(self, data, ev):
        self.msgs.append(dict(type="frame", t=data.time, n=len(data.qpos), ev=ev))

    def result(self, **fields):
        self.msgs.append(dict(type="result") | fields)


class Play(unittest.TestCase):
    def test_item_frames_result(self):
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp) / "20261219-000000-seed5036"
            folder.mkdir()
            (folder / "report.json").write_text(json.dumps(dict(fixture=5036, steps=160)))
            (folder / "commands.json").write_text(json.dumps([[0.1, "left", "belt", "run", "belt run"]]))
            (folder / "grade.json").write_text(json.dumps(dict(expected="A", actual="A", correct=True)))
            pub = Pub()
            d = desk_play.play(folder, pub, speed=1000)
        kinds = [m["type"] for m in pub.msgs]
        self.assertEqual(d.steps, 160)
        self.assertEqual(kinds, ["item"] + ["frame"] * 10 + ["result"])
        self.assertEqual(pub.msgs[0]["build"], "desk")
        self.assertTrue(all(m["n"] == pub.msgs[0]["nq"] for m in pub.msgs[1:-1]))
        self.assertIn("回放", pub.msgs[-1]["source"])
        self.assertTrue(pub.msgs[-1]["correct"])


if __name__ == "__main__":
    unittest.main()
