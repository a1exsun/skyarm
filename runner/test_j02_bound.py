"""In-memory synthetic records only. No model compilation, listener or integration."""

import unittest

import numpy as np

from runner import j02_bound as bound


class Options:
    timestep = 0.002


class Model:
    def __init__(self):
        self.opt = Options()
        self.ncam = 7
        self.tex_data = np.arange(12, dtype=np.uint8).reshape(3, 4).T


STAMP = "b" * 64
RELEASE = "f" * 64


def pending():
    station = bound.j02_gateway.Station("test", bound.j02_gateway.digest(b"test"), prior_reads=[["SA12345678"]])
    binding = bound.Binding(station, STAMP)
    return station, binding, binding.request() | dict(release_sha256=RELEASE)


class TestBound(unittest.TestCase):
    def test_independent_pin(self):
        model = Model()
        home = np.zeros(16)
        # Computed independently by three_binding.assembly with this strided array.
        expected = "b9cf06cede6a3cb34cba842d7cc47e9a0dacfd821c38fa7d99190f184e640cca"
        initial = "原纸\n"
        self.assertEqual(bound.assembly(initial, model, home), expected)
        self.assertNotEqual(bound.assembly(initial.strip(), model, home), expected)
        self.assertNotEqual(bound.assembly(initial, model, home + 1), expected)
        model.tex_data[0, 0] = 7
        self.assertNotEqual(bound.assembly(initial, model, home), expected)
        model = Model()
        model.opt.timestep = 0.001
        self.assertNotEqual(bound.assembly(initial, model, home), expected)

    def test_bad_fields(self):
        for home in (np.zeros(15), np.zeros(16, dtype=np.float32), np.full(16, np.nan)):
            with self.assertRaises(ValueError):
                bound.assembly("a", Model(), home)
        model = Model()
        model.tex_data = np.array([None])
        with self.assertRaises(ValueError):
            bound.assembly("a", model, np.zeros(16))

    def test_private_root(self):
        s, b, r = pending()
        self.assertEqual(b.request(), dict(session=s.session, assembly_sha256=STAMP))
        run = b.consume(s, r, STAMP)
        routes = bound.j02_gateway.Transport(s, {"/": b"__SESSION__"})
        headers = [("Host", "127.0.0.1:1234"), ("X-Nero-Session", s.session)]
        self.assertEqual(routes.handle(1234, "GET", "/state", headers)[0], 403)
        self.assertEqual(routes.handle(1234, "GET", "/", headers), (200, s.session.encode()))
        self.assertEqual(s.events[1]["release_sha256"], run["release_sha256"])
        self.assertLess(s.events[0]["ns"], run["release_received_ns"])
        self.assertLess(run["release_received_ns"], s.events[1]["ns"])
        status, state = routes.handle(1234, "GET", "/state", headers)
        self.assertEqual(status, 200)
        self.assertEqual(state["source"], "unverified")
        for private in (STAMP, RELEASE, "release_sha256", "assembly_sha256", "initial", "model"):
            self.assertNotIn(private, str(state))
        self.assertEqual(routes.handle(1234, "GET", "/", headers)[0], 409)
        self.assertTrue(s.stop.is_set())
        self.assertEqual(s.terminal["reason"], "takeover")

    def reject(self, s, b, r, current=STAMP):
        with self.assertRaises(ValueError):
            b.consume(s, r, current)
        self.assertTrue(s.stop.is_set())
        self.assertIsNotNone(s.terminal)
        self.assertNotIn("root", [row["kind"] for row in s.events])

    def test_invalid_reply_consumes_opening(self):
        for patch in (
            dict(path="private"),
            dict(session="c" * 32),
            dict(assembly_sha256="e" * 64),
            *(dict(release_sha256=v) for v in (True, None, "A" * 64, "0" * 64, STAMP, "a" * 63)),
        ):
            s, b, r = pending()
            self.reject(s, b, r | patch)
            self.reject(s, b, r)
        s, b, r = pending()
        self.reject(s, b, b.request())

    def test_replay_substitution_cancel_and_early_poll(self):
        s, b, r = pending()
        b.consume(s, r, STAMP)
        self.reject(s, b, r)
        s, b, r = pending()
        self.reject(s, b, r, "a" * 64)
        s, b, r = pending()
        s.halt()
        self.reject(s, b, r)
        s, b, r = pending()
        s.state()
        self.reject(s, b, r)
        s, b, r = pending()
        s.events[0]["prior_reads"][0].clear()
        self.reject(s, b, r)

    def test_same_model_different_session(self):
        _, _, old = pending()
        s, b, _ = pending()
        self.reject(s, b, old)

    def test_reuses_three_captures_without_fixture_constructor(self):
        cls = bound._Operator
        base = bound.plant.Operator
        self.assertIsNot(cls.__init__, base.__init__)
        self.assertIs(cls._capture, base._capture)
        self.assertIs(cls._after, base._after)
        self.assertIs(cls.seal, base.seal)
        with self.assertRaises(ValueError):
            bound.Pending("xml", Model(), b"bad rules", [])
