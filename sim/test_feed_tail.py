"""Pure geometry and synthetic interlock checks only."""

import unittest

from sim import feed_tail as t


def readings(**changes):
    return (
        dict(
            valid=True,
            parked=True,
            locked=True,
            reserved=True,
            clear_path=True,
            rack_empty=False,
            seam=False,
            tail=False,
            past=False,
            still=False,
        )
        | changes
    )


class Tail(unittest.TestCase):
    def test_levels(self):
        for lane in t.LANES:
            self.assertEqual(t.profile(lane, t.START), (0, 0))
            self.assertEqual(t.profile(lane, t.DOCK), (t.level(lane), 0))
            for s in (0, t.EASE, t.RUN - t.EASE, t.RUN):
                left = t.profile(lane, t.START + s - 1e-7)
                right = t.profile(lane, t.START + s + 1e-7)
                self.assertLess(max(abs(a - b) for a, b in zip(left, right, strict=True)), 1e-6)
            self.assertLess(t.incline(lane)["mu"], 0.52)
        self.assertGreater(t.LEVEL - t.DECK, 0.20)
        self.assertGreater(t.level("A") - t.DECK, -1.0)
        self.assertEqual(t.capacity(22), 30)
        self.assertLess(t.capacity(18.11 - t.DOCK - t.GAP), 30)

    def test_fixed_ends(self):
        ends = [t.outlet(lane) for lane in t.LANES]
        self.assertTrue(all(a - b > 0.79 for a, b in zip(ends[:-1], ends[1:], strict=True)))
        self.assertEqual(min(t.capacity(x - t.DOCK - t.GAP) for x in ends), 30)
        with self.assertRaises(ValueError):
            t.outlet("")

    def test_skipped_overlap(self):
        for change in (dict(rack_empty=True, tail=True), dict(seam=True, valid=False), dict(seam=True, parked=False)):
            gate = t.Clearance("A")
            gate.observe("A", **readings())
            gate.observe("A", **readings(seam=True))
            self.assertEqual(gate.observe("A", **readings(**change)), "fault")

    def test_drive(self):
        self.assertLess(t.index_load(7, 760, 150)[2], 600)
        self.assertGreater(t.index_load(4, 760, 150)[2], 600)
        with self.assertRaises(ValueError):
            t.index_load(0, 760, 150)

    def test_sequence(self):
        gate = t.Clearance("A")
        for state, obs in [
            ("sending", {}),
            ("sending", dict(still=True)),
            ("crossing", dict(seam=True)),
            ("overlap", dict(seam=True, tail=True)),
            ("receiving", dict(rack_empty=True, tail=True)),
            ("clear", dict(rack_empty=True, tail=True, past=True, still=True)),
            ("fault", dict(still=True)),
        ]:
            self.assertEqual(gate.observe("A", **readings(**obs)), state)

    def test_veto(self):
        for change in (
            dict(valid=None),
            dict(parked=False),
            dict(locked=False),
            dict(reserved=False),
            dict(clear_path=False),
            dict(rack_empty=True),
            dict(tail=True),
        ):
            gate = t.Clearance("Q")
            self.assertEqual(gate.observe("Q", **readings(**change)), "fault")
            self.assertEqual(gate.observe("Q", **readings()), "fault")
        self.assertEqual(t.Clearance("Q").observe("C", **readings()), "fault")
