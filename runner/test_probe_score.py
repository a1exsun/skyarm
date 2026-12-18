"""Probe scorer on a synthetic log whose answers are worked out by hand. No browser, server or run folder of record."""

import io
import json
import sys
import tempfile
import unittest
from contextlib import redirect_stdout
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import probe_score  # noqa: E402


def show(t, station, task, **g):
    return dict(t=t, type="show", trusted=None, station=station, task=task, **g)


def ev(t, type, station, task, **f):
    return dict(t=t, ts=t, type=type, trusted=True, station=station, task=task, **f)


ROWS = [
    dict(t=0, type="load", trusted=None, station="click", task="-"),
    dict(t=10, type="station", trusted=None, station="click", task="click-40", index=1),
    show(10, "click", "click-40", tx=100, ty=100, size=40),
    ev(1010, "click", "click", "click-40", x=103, y=104, tx=100, ty=100, size=40),  # 5 px, inside 20
    show(1010, "click", "click-5", tx=200, ty=200, size=5),
    ev(2510, "click", "click", "click-5", x=203, y=200, tx=200, ty=200, size=5),  # 3 px, outside 2.5
    dict(t=3000, type="station", trusted=None, station="double", task="double"),
    show(3000, "double", "double", tx=50, ty=50, size=40),
    ev(3500, "click", "double", "double", x=50, y=50, tx=50, ty=50, size=40),
    ev(3600, "click", "double", "double", x=50, y=50, tx=50, ty=50, size=40),  # two clicks, no dblclick
    dict(t=4000, type="skip", trusted=None, station="double", task="double"),
    dict(t=4000, type="station", trusted=None, station="drag", task="drag"),
    show(4000, "drag", "drag", ax=100, ay=100, tx=500, ty=100, size=60),
    ev(4100, "pointerdown", "drag", "drag", x=105, y=100, buttons=1),
    ev(4200, "pointermove", "drag", "drag", x=300, y=100, buttons=1),
    ev(4300, "pointerup", "drag", "drag", x=515, y=100, buttons=0),  # handle centre ends at 510: 10 px off
    dict(t=5000, type="station", trusted=None, station="line", task="line"),
    show(5000, "line", "line", tx=500, ty=300, w=300, h=140, angle=30),
    ev(5100, "pointerdown", "line", "line", x=400, y=300),
    ev(5200, "pointerup", "line", "line", x=500, y=300 - 100 * 3**0.5),  # 60 deg up-right, through (400, 300)
    dict(t=6000, type="station", trusted=None, station="scroll", task="scroll"),
    show(6000, "scroll", "scroll", index=3),
    dict(t=6000, type="show_list", trusted=None, station="scroll", task="scroll", target="SA00000003", index=3),
    ev(6100, "wheel", "scroll", "scroll", x=1, y=1, dy=300),
    ev(6200, "scroll", "scroll", "scroll", value="300"),
    ev(6900, "click", "scroll", "scroll", x=1, y=1, value="SA00000003"),
    dict(t=7000, type="station", trusted=None, station="type", task="type"),
    show(7000, "type", "type", texts=["-27.5", "包裹"]),
    ev(7100, "keydown", "type", "type-0", key="-", value=""),
    ev(7200, "input", "type", "type-0", value="-27.5"),
    ev(7300, "compositionend", "type", "type-1", value="包"),
    ev(7400, "input", "type", "type-1", value="包"),
    dict(t=8000, type="station", trusted=None, station="keys", task="key-Enter"),
    show(8000, "keys", "key-Enter", key="Enter"),
    ev(8100, "keydown", "keys", "key-Enter", key="Enter", want="Enter"),
    show(8100, "keys", "key-Tab", key="Tab"),
    ev(8300, "keydown", "keys", "key-Tab", key="Escape", want="Tab"),
    ev(8400, "keydown", "keys", "key-Tab", key="Tab", want="Tab"),
    dict(t=9000, type="station", trusted=None, station="moving", task="move-0.5"),
    show(9000, "moving", "move-0.5", speed=0.5, v=344.9, x0=10, ty=260, size=40),
    # target centre at 1045 when the click lands at 55: for lag the click is 10 px ahead across the wrap
    ev(10000, "click", "moving", "move-0.5", x=55, y=263, tx=1045, ty=260, size=40, speed=0.5, v=344.9),
    show(10000, "moving", "move-0.1", speed=0.1, v=69, x0=0, ty=260, size=40),
    ev(11000, "click", "moving", "move-0.1", x=493.1, y=260, tx=500, ty=260, size=40, speed=0.1, v=69),
    dict(t=12000, type="station", trusted=None, station="read", task="read"),
    show(12000, "read", "read", rows=[{"size": 18, "text": "SA12345678"}, {"size": 6, "text": "SA87654321"}]),
    ev(12500, "input", "read", "read-18", value=" sa12345678 "),
    ev(13000, "input", "read", "read-6", value="SA87654320"),
    dict(t=14000, type="end", trusted=None, station="end", task="end"),
    dict(t=14500, type="click", ts=14500, trusted=False, station="end", task="end", x=1, y=1),
]


class Score(unittest.TestCase):
    def setUp(self):
        self.caps = probe_score.score(ROWS)

    def test_clicks(self):
        c = self.caps
        self.assertEqual(
            (c["click_40px"]["succeeded"], c["click_40px"]["error"], c["click_40px"]["time_s"]), (True, 5.0, 1.0)
        )
        self.assertEqual((c["click_5px"]["succeeded"], c["click_5px"]["error"]), (False, 3.0))
        self.assertEqual((c["double"]["attempted"], c["double"]["succeeded"], c["double"]["clicks"]), (True, False, 2))

    def test_drag_and_line(self):
        d = self.caps["drag"]
        self.assertEqual(
            (d["succeeded"], d["error"], d["start"], d["end"], d["grabbed"]), (True, 10.0, [105, 100], [515, 100], True)
        )
        line = self.caps["grasp_line"]
        self.assertEqual((line["error"], line["angle_deg"], line["succeeded"]), (30.0, 60.0, False))
        self.assertAlmostEqual(line["centre_offset_px"], 100 * 3**0.5 / 2, delta=0.1)

    def test_scroll_type_keys_read(self):
        c = self.caps
        self.assertEqual(
            (c["scroll_find"]["succeeded"], c["scroll_find"]["scroll_events"], c["scroll_find"]["time_s"]),
            (True, 2, 0.9),
        )
        self.assertEqual((c["type_-27.5"]["succeeded"], c["type_-27.5"]["keydowns"]), (True, 1))
        self.assertEqual((c["type_包裹"]["succeeded"], c["type_包裹"]["got"]), (False, "包"))
        self.assertTrue(c["key_Enter"]["succeeded"])
        self.assertEqual((c["key_Tab"]["succeeded"], c["key_Tab"]["pressed"]), (False, ["Escape", "Tab"]))
        self.assertTrue(c["read_18px"]["succeeded"])
        self.assertEqual((c["read_6px"]["succeeded"], c["read_6px"]["got"]), (False, "SA87654320"))

    def test_moving_lag_sign_and_wrap(self):
        fast, slow = self.caps["moving_0.5mps"], self.caps["moving_0.1mps"]
        self.assertEqual(
            (fast["along_px"], fast["lag_ms"], fast["succeeded"]), (10.0, -29, False)
        )  # lag unwrapped (ahead: negative); the hit test is not, the dot is not drawn across the seam
        self.assertEqual(fast["error"], 990.0)
        self.assertEqual((slow["along_px"], slow["lag_ms"], slow["error"]), (-6.9, 100, 6.9))  # behind by 0.1 s

    def test_report_from_a_run_folder(self):
        with tempfile.TemporaryDirectory() as tmp:
            run = Path(tmp)
            (run / "events.jsonl").write_text("".join(json.dumps(r, ensure_ascii=False) + "\n" for r in ROWS))
            (run / "run.json").write_text(json.dumps({"run": "probe-test", "prompt_sha256": "a" * 64}))
            rep = probe_score.report(run)
            out = io.StringIO()
            with redirect_stdout(out):
                probe_score.main([tmp])
        self.assertEqual((rep["loads"], rep["ended"], rep["untrusted"], rep["seconds"]), (1, True, 1, 14.0))
        self.assertEqual(rep["stations"][1], {"station": "double", "seconds": 1.0, "skipped": True})
        self.assertEqual(
            [s["station"] for s in rep["stations"]],
            ["click", "double", "drag", "line", "scroll", "type", "keys", "moving", "read"],
        )
        self.assertIn("click_40px", out.getvalue())
        self.assertIn("succeeded,", out.getvalue())


if __name__ == "__main__":
    unittest.main()
