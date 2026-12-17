"""Small synthetic custody checks. No build, dispatch, original artwork or physics."""

import unittest

import numpy as np

import three_binding as audit


class Fixture:
    def __init__(self):
        self.opt = type("Options", (), {"step_size": 0.002})()
        self.mass = np.array([0.18])
        self.pixels = np.array([1, 2, 3], np.uint8)


class Binding(unittest.TestCase):
    def test_swap_assembly(self):
        model = Fixture()
        home = np.zeros(16)
        pin = audit.assembly("initial", model, home)
        self.assertEqual(pin, audit.assembly("initial", Fixture(), home))
        model.mass[0] += 1e-8
        self.assertNotEqual(pin, audit.assembly("initial", model, home))
        self.assertNotEqual(pin, audit.assembly("initial", Fixture(), home + 1e-9))
        self.assertNotEqual(pin, audit.assembly("other", Fixture(), home))
        model = Fixture()
        model.pixels[1] = 4
        self.assertNotEqual(pin, audit.assembly("initial", model, home))

    def test_same_code_distinct_entities(self):
        papers = (b"same", b"empty")
        first = dict(
            version="nero-private-v1",
            stock=audit.STOCK,
            identity="one",
            raw_sha256=[audit.replay.sha(b) for b in papers],
        )
        second = first | dict(identity="two")
        audit.entity(audit.digest(first), first, papers)
        audit.entity(audit.digest(second), second, papers)
        with self.assertRaisesRegex(ValueError, "wrong entity"):
            audit.entity(audit.digest(first), second, papers)
        for other in ((b"sAme", papers[1]), papers[::-1], papers[:1]):
            with self.assertRaisesRegex(ValueError, "paper bytes"):
                audit.entity(audit.digest(first), first, other)

    def test_late_or_foreign_release(self):
        events = [dict(kind="session", ns=1, session="s"), dict(kind="root", ns=5, release_sha256="r")]
        run = dict(session="s", assembly_sha256="a", release_sha256="r")
        audit.match_release(events, run, "s", "a", "r", 2)
        for args in (
            ("other", "a", "r", 2),
            ("s", "b", "r", 2),
            ("s", "a", "old", 2),
            ("s", "a", "r", 5),
            ("s", "a", "r", 6),
        ):
            with self.assertRaisesRegex(ValueError, "late release"):
                audit.match_release(events, run, *args)
        with self.assertRaises(ValueError):
            audit.match_release(events[:1], run, "s", "a", "r", 2)

    def test_no_retroactive_archive(self):
        log = []

        def append(commit, previous, phase, pin):
            self.assertEqual(previous, log[-1] if log else None)
            log.append(pin)
            return len(log)

        chain = audit.Chain("commit", append)
        for phase in ("freeze", "draw", "begin"):
            chain.sign(phase, [])
        with self.assertRaises(ValueError):
            chain.sign("archive", [])
        for phase in ("release", "archive", "proof", "record", "close"):
            chain.sign(phase, [])
        with self.assertRaises(ValueError):
            chain.sign("begin", [])
        self.assertEqual(len(set(log)), 8)

    def test_no_ack_no_retry(self):
        chain = audit.Chain("commit", lambda *_: True)
        with self.assertRaisesRegex(ValueError, "external receipt"):
            chain.sign("freeze", [])
        with self.assertRaisesRegex(ValueError, "signature order"):
            chain.sign("freeze", [])

    def test_callback_and_source(self):
        with self.assertRaisesRegex(ValueError, "callback origin"):
            audit.origin(audit.digest, "perception.private_fixture", "build", {})
        with self.assertRaisesRegex(ValueError, "source inventory"):
            audit.sources({})
