"""Pure three-pair contract tests. No listeners, hardware, or simulation."""

import unittest

from cockpit import j02_gateway
from cockpit.test_j01_gateway import sample


class Intent(unittest.TestCase):
    def setUp(self):
        self.now = 1
        self.s = j02_gateway.Station(
            "test",
            j02_gateway.digest(b"test"),
            clock=lambda: self.now,
            review=lambda shot, p: shot == 1 and p == [640, 400],
            execute=True,
            prior_reads=[["SA00000001"]],
        )
        self.web = j02_gateway.Transport(self.s, {"/": b"__SESSION__", "/j02.js": b"test"})
        self.s.state()
        self.assertTrue(self.s.publish(**sample(self.now)))
        self.assertFalse(self.s.state()["intent_open"])
        self.web.delivered("/1/rgb")
        self.web.delivered("/2/rgb")
        self.seq = 0
        self.previous = None

    def send(self, action):
        self.seq += 1
        key = f"{self.seq:032x}"
        target = {"select": "rgb", "confirm": "confirm", "route": "D", "execute": "execute", "estop": "stop"}[action]
        point = None if action == "estop" else [640, 400]
        cmd = dict(
            id=key,
            session=self.s.session,
            frame=self.s.frame,
            ack=self.s.ack,
            action=action,
            point=point,
            previous=None if action in ("estop", "select") else self.previous,
            lane="D" if action in ("route", "execute") else None,
            click=dict(
                seq=self.seq,
                target=target,
                client=[320, 200],
                rect=[0, 0, 640, 400],
                viewport=[1280, 800],
                visual=[0, 0, 1280, 800, 1],
                scroll=[0, 0],
                dpr=2,
                at_ms=100 * self.seq,
                visible_frame=self.s.frame,
            ),
        )
        self.previous = key
        return self.s.command(cmd)

    def advance(self, count, index=None):
        for _ in range(count):
            if index:
                self.assertTrue(self.s.index_allowed(index))
            self.now += 2000000
            self.assertTrue(self.s.tick(self.s.step + 1, continuous=True))
            if self.s.step % 500 == 0:
                self.s.state()

    def queue(self):
        for action in ("select", "confirm", "route", "execute"):
            result = self.send(action)
            self.assertEqual(result["result"], "queued" if action == "execute" else "done")
        self.assertEqual(self.s.take()["id"], self.previous)
        self.assertIsNone(self.s.take())
        self.assertFalse(self.s.allowed(self.previous))
        self.assertFalse(self.s.index_allowed(self.previous))
        self.advance(10)
        return self.previous

    def renew(self, key, confirmed=True, **changes):
        obs = sample(self.now, step=self.s.step, shot=3)
        return self.s.renew(key, [640, 400], "D", confirmed=confirmed, **(obs | changes))

    def final(self, key, confirmed=True, **kw):
        return self.s.recheck(
            key, [640, 400], "D", confirmed=confirmed, **sample(self.now, step=self.s.step, shot=5, **kw)
        )

    def test_deliberation(self):
        self.advance(8000)
        state = self.s.state()
        self.assertFalse(state["fresh"])
        self.assertTrue(state["intent_open"])
        key = self.queue()
        self.assertTrue(self.renew(key))
        self.assertFalse(self.s.allowed(key))
        self.assertFalse(self.s.finish(key, "done", "completed"))
        self.advance(3000, index=key)
        self.assertFalse(self.s.index_allowed(key))
        self.assertTrue(self.final(key))
        self.assertTrue(self.s.allowed(key))
        self.assertTrue(self.s.finish(key, "done", "completed"))
        s = self.s.state()
        self.assertEqual([s[k] for k in ("intent_frame", "renew_frame", "grip_frame")], [1, 3, 5])
        self.assertEqual([e["command"]["frame"] for e in self.s.events if e["kind"] == "command"], [1] * 4)
        self.assertFalse(s["terminal"]["verified"])
        self.assertEqual(s["source"], "unverified")

    def test_wall_limit(self):
        for _ in range(179):
            self.now += j02_gateway.SECOND
            self.assertTrue(self.s.state()["intent_open"])
        self.now += j02_gateway.SECOND
        self.assertEqual(self.send("select")["result"], "rejected")
        self.assertEqual(self.s.terminal["reason"], "intent_expired")

    def test_step_limit(self):
        for k in range(102, 90100):
            self.assertTrue(self.s.tick(k, continuous=True))
        self.assertFalse(self.s.tick(90100, continuous=True))
        self.assertEqual(self.s.terminal["reason"], "intent_expired")

    def test_guard(self):
        self.assertTrue(self.s.tick(101, continuous=True))
        self.assertFalse(self.s.tick(102))
        self.assertFalse(self.s.tick(102, continuous=True))
        self.assertFalse(self.s.publish(**sample(self.now)))

    def test_step_gap(self):
        self.assertFalse(self.s.tick(103, continuous=True))
        self.assertEqual(self.s.terminal["reason"], "step_gap")

    def test_disconnected(self):
        key = self.queue()
        self.now += 2 * j02_gateway.SECOND
        self.assertFalse(self.renew(key))
        self.assertEqual(self.s.terminal["reason"], "signal_lost")

    def test_changed_stop(self):
        key = self.queue()
        r = sample(self.now)["receipt"]
        r["bounds"][2] += 0.001
        self.assertFalse(self.renew(key, receipt=r))
        self.assertFalse(self.s.index_allowed(key))

    def test_changed_image(self):
        key = self.queue()
        wide = sample(self.now, step=111, shot=3)["wide"]
        wide["rgb"] = b"x" + wide["rgb"][1:]
        wide["sha256"] = j02_gateway.digest(wide["rgb"])
        self.assertFalse(self.renew(key, wide=wide))
        self.assertEqual(self.s.terminal["reason"], "renew_rejected")

    def test_missing_identity(self):
        key = self.queue()
        self.assertFalse(self.renew(key, confirmed=False))
        self.assertFalse(self.s.index_allowed(key))

    def test_changed_history(self):
        key = self.queue()
        self.s.rules += "extra"
        self.assertFalse(self.renew(key))
        self.assertEqual(self.s.terminal["reason"], "history_changed")

    def test_skipped_permit(self):
        key = self.queue()
        self.assertTrue(self.renew(key))
        self.assertFalse(self.s.tick(112, continuous=True))
        self.assertFalse(self.s.allowed(key))

    def test_early(self):
        key = self.queue()
        self.assertTrue(self.renew(key))
        self.advance(2990, index=key)
        self.assertFalse(self.final(key))
        self.assertFalse(self.s.allowed(key))

    def test_conflict(self):
        key = self.queue()
        self.assertTrue(self.renew(key))
        self.advance(3000, index=key)
        self.assertFalse(self.final(key, texts=("SA00000001", "SA00000002")))
        self.assertFalse(self.s.allowed(key))
        self.assertIsNone(self.s.terminal["actual_lane"])

    def test_grip_timeout(self):
        key = self.queue()
        self.assertTrue(self.renew(key))
        self.advance(3000, index=key)
        self.assertTrue(self.final(key))
        self.advance(2499)
        self.assertFalse(self.s.allowed(key))
        self.assertEqual(self.s.terminal["reason"], "stale")

    def test_index_timeout(self):
        key = self.queue()
        self.assertTrue(self.renew(key))
        self.assertTrue(self.s.index_allowed(key))
        for _ in range(5):
            self.now += j02_gateway.SECOND
            self.s.state()
        self.assertFalse(self.s.index_allowed(key))
        self.assertEqual(self.s.terminal["reason"], "stale")

    def test_final_stop_changed(self):
        key = self.queue()
        self.assertTrue(self.renew(key))
        self.advance(3000, index=key)
        last = sample(self.now, step=self.s.step, shot=5)
        last["receipt"]["velocity"] = 0.005
        self.assertFalse(self.s.recheck(key, [640, 400], "D", confirmed=True, **last))
        self.assertEqual(self.s.terminal["reason"], "stop_changed")

    def test_estop(self):
        key = self.queue()
        self.assertTrue(self.renew(key))
        self.advance(30, index=key)
        self.assertEqual(self.send("estop")["result"], "done")
        self.assertFalse(self.s.index_allowed(key))
        self.assertFalse(self.s.allowed(key))

    def test_assets(self):
        h = [("Host", "127.0.0.1:12345")]
        self.assertEqual(self.web.handle(12345, "GET", "/", h)[0], 200)
        self.assertEqual(self.web.handle(12345, "GET", "/j01.js", h)[0], 404)
        self.assertEqual(self.web.handle(12345, "GET", "/j02.js", h), (200, b"test"))
