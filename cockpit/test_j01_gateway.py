"""Pure in-memory HTTP dispatch. No server, plant, files or real images."""

import json
import unittest

from cockpit import j01_gateway

RGB = bytes(3072000)
SHA = j01_gateway.digest(RGB)
RULES = "Synthetic table\nSA00000001 A\n"


def sample(now, *, step=101, shot=1, texts=("SA00000001",)):
    def image(n, camera, values):
        codes = [dict(format="QRCode", text=text, corners=[[10, 10], [50, 10], [50, 50], [10, 50]]) for text in values]
        return dict(
            shot=n,
            camera=camera,
            geometry_step=step - 1,
            t=step * 0.002,
            rgb=RGB,
            sha256=SHA,
            codes=codes,
            reasons=[] if len(values) == 1 else ["conflict" if values else "none"],
            associated=list(values) if len(values) == 1 else [],
        )

    return dict(
        step=step,
        captured_ns=now,
        receipt=dict(status="stopped", speed=0, velocity=0, center=0, target=0, bounds=[-0.03, 0.03, -0.03, 0.03]),
        wide=image(shot, "feed_top", ()),
        narrow=image(shot + 1, "scan_0_0", texts),
    )


class Trial(unittest.TestCase):
    def setUp(self):
        self.now = 1
        self.s = j01_gateway.Station(
            RULES,
            j01_gateway.digest(RULES.encode()),
            clock=lambda: self.now,
            execute=True,
            refresh=True,
            prior_reads=[["SA00000001", "SA00000001"], ["SA00000001"]],
            review=lambda shot, p: p == [640, 400],
        )
        self.web = j01_gateway.Transport(self.s, {"/": b"__SESSION__"})
        self.host = "127.0.0.1:18888"
        self.headers = [("Host", self.host), ("X-Nero-Session", self.s.session)]
        self.assertEqual(self.web.handle(18888, "GET", "/", self.headers), (200, self.s.session.encode()))
        self.seq = 0

    def state(self):
        code, data = self.web.handle(18888, "GET", "/state", self.headers)
        self.assertEqual(code, 200)
        return data

    def show(self, **kw):
        obs = sample(self.now, **kw)
        self.assertTrue(self.s.publish(**obs))
        self.assertNotIn("select", self.state()["enabled"])
        for n in (1, 2):
            path = f"/{n}/rgb"
            code, data = self.web.handle(18888, "GET", path, self.headers + [("Accept", "application/octet-stream")])
            self.assertEqual(code, 200)
            self.assertIs(data, RGB)
            self.web.delivered(path)
        return self.state()

    def cmd(self, action, prev=None, lane=None, **override):
        self.seq += 1
        click = dict(
            seq=self.seq,
            target=lane if action == "route" else j01_gateway.TARGETS[action],
            client=[320, 200],
            rect=[0, 0, 640, 400],
            viewport=[1280, 800],
            visual=[0, 0, 1280, 800, 1],
            dpr=2,
            scroll=[0, 40],
            at_ms=self.seq * 100,
            visible_frame=self.s.frame,
        )
        return (
            dict(
                session=self.s.session,
                frame=self.s.frame,
                ack=self.s.ack,
                action=action,
                point=None if action in ("refresh", "estop") else [640, 400],
                id=f"{self.seq:032x}",
                previous=prev,
                lane=lane,
                click=click,
            )
            | override
        )

    def send(self, *args, **kwargs):
        body = json.dumps(self.cmd(*args, **kwargs)).encode()
        fields = self.headers + [
            ("Origin", "http://" + self.host),
            ("Content-Length", str(len(body))),
            ("Content-Type", "application/json"),
        ]
        code, r = self.web.handle(18888, "POST", "/review", fields, body)
        self.assertEqual(code, 200)
        return r

    def confirm(self):
        pick = self.send("select")
        self.assertEqual(pick["result"], "done")
        return self.send("confirm", pick["id"])["id"]

    def queue(self, lane="D", **kw):
        self.show(**kw)
        route = self.send("route", self.confirm(), lane)
        self.assertEqual(route["result"], "done")
        queued = self.send("execute", route["id"], lane)
        self.assertEqual(queued["result"], "queued")
        self.assertIsNone(self.state()["terminal"])
        return queued["id"]

    def second(self, key, lane="D", point=None, **kw):
        for _ in range(6):
            self.now += j01_gateway.SECOND
            self.state()
        return self.s.recheck(
            key, point or [640, 400], lane, confirmed=True, **sample(self.now, step=3101, shot=3, **kw)
        )

    def test_contract(self):
        key = self.queue()
        self.assertEqual(self.send("refresh")["result"], "rejected")
        self.assertEqual(self.s.take()["lane"], "D")
        self.assertIsNone(self.s.take())
        self.assertFalse(self.s.allowed(key))
        self.assertFalse(self.s.finish(key, "done", "completed"))
        self.assertFalse(self.s.finish_verified(key, "Q", SHA))
        self.assertTrue(self.second(key))
        self.assertTrue(self.s.allowed(key))
        self.assertTrue(self.s.finish_verified(key, "Q", SHA))
        state = self.state()
        self.assertEqual(state["terminal"]["actual_lane"], "Q")
        self.assertEqual(state["source"], "unverified")
        self.assertEqual(state["enabled"], [])
        self.assertEqual(state["rules"].count("SA00000001"), 3)
        self.assertEqual(self.s.public_reads, {"SA00000001"})
        rows = [e for e in self.s.events if e["kind"] == "command"]
        self.assertEqual(rows[3]["command"]["lane"], "D")
        self.assertEqual(rows[0]["mapping"], "matched")
        self.assertLessEqual(rows[0]["received_ns"], rows[0]["sampled_ns"])

    def test_conflict(self):
        texts = ("SA00000001", "SA00000002")
        self.show(texts=texts)
        self.assertEqual(self.send("route", self.confirm(), "B")["result"], "rejected")
        self.assertIsNone(self.s.take())
        route = self.send("route", self.confirm(), "Q")
        key = self.send("execute", route["id"], "Q")["id"]
        self.assertEqual(self.s.take()["id"], key)
        self.assertFalse(self.second(key, "Q"))
        self.assertEqual(self.state()["terminal"]["status"], "rejected")
        self.assertIsNone(self.state()["terminal"]["actual_lane"])

    def test_no_isolation_from_command(self):
        key = self.queue("Q", texts=())
        self.s.take()
        self.assertTrue(self.second(key, "Q", texts=()))
        self.assertTrue(self.s.allowed(key))
        self.assertTrue(self.s.finish(key, "done", "completed"))
        self.assertFalse(self.state()["terminal"]["verified"])
        self.assertIsNone(self.state()["terminal"]["actual_lane"])

    def test_emergency(self):
        key = self.queue()
        self.s.take()
        self.assertEqual(self.send("estop", ack=0, frame=0, click=None)["result"], "done")
        self.assertTrue(self.s.stop.is_set())
        self.assertFalse(self.second(key))
        self.assertFalse(self.s.finish(key, "done", "completed"))
        self.assertEqual(self.state()["terminal"]["status"], "estop")

    def test_loss(self):
        key = self.queue()
        self.now += 2 * j01_gateway.SECOND
        self.assertIsNone(self.s.take())
        self.assertFalse(self.s.allowed(key))
        self.assertEqual(self.state()["terminal"]["reason"], "signal_lost")

    def test_expired_and_refresh(self):
        self.show()
        self.s.tick(2600)
        self.assertNotIn("select", self.state()["enabled"])
        self.assertEqual(self.send("select")["result"], "rejected")
        key = self.send("refresh")["id"]
        self.s.take()
        self.assertFalse(self.s.allowed(key))
        self.assertFalse(self.s.finish(key, "done", "completed"))
        self.now += 1
        self.assertTrue(self.s.publish(refresh_id=key, **sample(self.now, step=2611, shot=3)))
        self.assertEqual(self.send("select", frame=1)["reason"], "stale")

    def test_evidence(self):
        for change in (dict(geometry_step=110), dict(t=1.0), dict(camera="feed_top"), dict(shot=4), dict(sha256="bad")):
            obs = sample(self.now)
            obs["narrow"].update(change)
            with self.assertRaises(ValueError):
                self.s.publish(**obs)
        self.assertTrue(self.s.stop.is_set())

    def test_missing_or_duplicate(self):
        obs = sample(self.now)
        obs["narrow"] = None
        self.s.publish(**obs)
        self.web.delivered("/1/rgb")
        self.state()
        self.confirm()
        self.assertNotIn("route", self.state()["enabled"])
        obs = sample(self.now)
        obs["narrow"]["codes"] *= 2
        self.assertFalse(j01_gateway.pair(now=self.now, **obs)[-1])

    def test_wrong_pixel(self):
        key = self.queue()
        self.s.take()
        self.assertFalse(self.second(key, point=[639, 400]))
        self.assertFalse(self.s.allowed(key))

    def test_delayed_motion(self):
        key = self.queue()
        self.s.take()
        self.assertTrue(self.second(key))
        self.assertFalse(self.s.finish(key, "done", "completed"))
        self.s.tick(5600)
        self.assertFalse(self.s.allowed(key))
        self.assertEqual(self.state()["terminal"]["reason"], "stale")

    def test_early(self):
        key = self.queue()
        self.s.take()
        self.now += 1
        self.assertFalse(self.s.recheck(key, [640, 400], "D", confirmed=True, **sample(self.now, step=3091, shot=3)))
        self.assertFalse(self.s.allowed(key))

    def test_bad_evidence(self):
        with self.assertRaises(ValueError):
            j01_gateway.Station(RULES, SHA)
        obs = sample(self.now)
        obs["narrow"]["codes"][0]["corners"][1] = [10, 10]
        with self.assertRaises(ValueError):
            self.s.publish(**obs)

    def test_binding(self):
        self.show()
        cmd = self.cmd("select")
        self.s.command(cmd)
        self.assertEqual(self.send("select", id=cmd["id"])["reason"], "duplicate")
        self.assertEqual(self.send("confirm", cmd["id"])["result"], "rejected")
        route = self.send("route", self.confirm(), "A")
        self.assertEqual(self.send("execute", route["id"], "B")["reason"], "lane_changed")
        self.assertIsNone(self.s.take())
        self.assertEqual(self.send("select", click=None)["reason"], "unmapped")

    def test_origin(self):
        for h in (
            self.headers[:1],
            self.headers + [("Origin", "https://other.invalid")],
            self.headers + [("Sec-Fetch-Site", "cross-site")],
        ):
            self.assertEqual(self.web.handle(18888, "GET", "/state", h)[0], 403)
        self.assertEqual(self.web.handle(18888, "GET", "/state", self.headers * 2)[0], 400)
        self.assertIsNone(self.s.beat)
        self.assertEqual(self.web.handle(18888, "POST", "/review", self.headers)[0], 403)
        self.assertEqual(self.web.handle(18888, "GET", "/", self.headers)[0], 409)
        self.assertTrue(self.s.stop.is_set())
