"""Synthetic RGBD and local HTTP only. No browser or simulator."""

import hashlib
import http.client
import json
import math
import secrets
import threading
import unittest

import numpy as np

from cockpit import nero_panel as panel


class Review(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        d = np.full((800, 1280), 1.4, dtype=np.float32)
        d[360:440, 580:700] = 1.3
        cls.frame = dict(
            camera="feed_top",
            shot=1,
            t=0.5,
            rgb=np.zeros((800, 1280, 3), dtype=np.uint8),
            gray=np.zeros((800, 1280), dtype=np.uint8),
            depth=d,
            focal=400 / math.tan(math.pi / 8),
        )
        cls.packet = panel.exposure(cls.frame)
        cls.pose = dict(
            x=0.0,
            y=0.0,
            height=0.1,
            length=0.16,
            width=0.11,
            yaw=0.0,
            period=180,
            edge_m=0.2,
            pitch_m=0.00135,
            top_fill=1.0,
            identity="unverified",
            reasons=[],
        )
        cls.pred = dict(sha256=hashlib.sha256(cls.packet).hexdigest(), pose=cls.pose)

    def setUp(self):
        self.now = 1.0
        self.p = panel.Panel(lambda: self.now)
        self.result = dict(click=[640, 400], pose=self.pose, confirmed=True, reasons=[])

    def publish(self, n=1, review=None, mix=False, **changes):
        receipt = dict(status="stopped", distances=np.zeros((2, 161))) | changes
        header = dict(
            shot=receipt.pop("shot", n),
            t=receipt.pop("t", n * 0.5),
            geometry_t=receipt.pop("geometry_t", n * 0.5 - 0.002),
            sha256=self.pred["sha256"],
            receipt=receipt,
        )
        use_ramp = ("speed" in receipt) != mix
        self.p.publish(
            self.packet,
            self.pred,
            trigger=n,
            t_sim=n * 0.5,
            captured=self.now,
            header=header,
            select=None if use_ramp else lambda *args: self.result,
            select_ramp=(lambda *args: self.result) if use_ramp else None,
            review=review,
        )
        self.p.state()

    def cmd(self, action="select", **changes):
        return (
            dict(
                session=self.p.session,
                id=secrets.token_hex(16),
                frame=self.p.frame,
                ack=self.p.ack,
                action=action,
                point=[640, 400] if action == "select" else None,
            )
            | changes
        )

    def test_binding(self):
        self.publish()
        cmd = self.cmd()
        self.assertEqual(self.p.command(cmd)["target"], [512, 512])
        self.assertEqual(self.p.command(cmd)["reason"], "debounced")
        self.assertEqual(self.p.command(self.cmd("confirm", ack=cmd["ack"]))["reason"], "stale")
        self.assertEqual(self.p.command(self.cmd("confirm"))["result"], "done")
        self.assertEqual(self.p.command(self.cmd("confirm"))["reason"], "interlock")
        old = self.cmd("confirm")
        self.publish(2)
        self.assertEqual(self.p.command(old)["reason"], "stale")
        self.assertIsNone(self.p.state()["selection"])
        self.assertEqual(self.p.command(self.cmd(session="other"))["reason"], "invalid")
        for name in ("stop", "pick", "press", "scan", "place", "quarantine", "estop"):
            self.assertEqual(self.p.command(self.cmd(name))["result"], "rejected")

    def test_loss_and_expiry(self):
        self.publish()
        self.p.command(self.cmd())
        confirm = self.cmd("confirm")
        self.now += 2
        self.assertIsNone(self.p.state()["selection"])
        self.assertEqual(self.p.command(confirm)["reason"], "stale")
        self.now += 4
        self.assertFalse(self.p.state()["fresh"])
        self.assertEqual(self.p.command(self.cmd())["reason"], "stale")

    def test_neighbor_uncertainty_and_unregistered_curtain(self):
        for n, change in enumerate((dict(status="tracking"), dict(distances=np.zeros((2, 231))), {}, {}, {}), 1):
            self.publish(n, **change)
            if n == 3:
                self.result["reasons"] = ["arrival_unconfirmed"]
            if n == 4:
                self.result.update(reasons=[], pose=dict(self.pose, reasons=["nonplanar_or_occluded"]))
            if n == 5:
                self.result.update(click=[641, 400], pose=self.pose)
            self.p.command(self.cmd())
            self.assertEqual(self.p.command(self.cmd("confirm"))["reason"], "interlock")

    def test_ramp_needs_registered_target_speed_and_clock(self):
        ramp = dict(distances=np.zeros((2, 231)), speed=0.0, target=0.30, center=0.302, velocity=0.0)
        for n, change in enumerate(
            ({}, dict(speed=0.2), dict(velocity=0.011), dict(center=0.26), dict(status="timeout")), 1
        ):
            self.publish(n, **(ramp | change))
            self.p.command(self.cmd())
            self.assertEqual(self.p.state()["selection"]["reviewable"], n == 1)
        with self.assertRaises(ValueError):
            self.publish(5, geometry_t=2.5, **ramp)

    def test_archived_click_must_match_exactly(self):
        header = dict(
            sha256=self.pred["sha256"],
            shot=1,
            t=0.5,
            geometry_t=0.498,
            receipt=dict(status="stopped", distances=np.zeros((2, 161))),
        )
        self.p.arrival(self.packet, header, [self.result])
        self.assertEqual(self.p.state()["points"], [[640, 400]])
        self.assertEqual(self.p.command(self.cmd(point=[641, 400]))["result"], "rejected")
        self.p.command(self.cmd())
        self.assertTrue(self.p.state()["selection"]["reviewable"])

    def test_single_review_never_enables_grip(self):
        ramp = dict(distances=np.zeros((2, 231)), speed=0.0, target=0.30, center=0.302, velocity=0.0)
        with self.assertRaises(ValueError):
            self.publish(mix=True, **ramp)
        with self.assertRaises(ValueError):
            self.publish(mix=True)
        for n, reason in enumerate(("non_unique", "near_edge", "grip_size", ""), 1):

            def assess(*args, click, reason=reason):
                self.assertEqual(click, [640, 400])
                self.assertEqual(args[3]["distances"].shape, (2, 231))
                return dict(self.result, reasons=[reason] if reason else [])

            self.publish(n, review=assess, **ramp)
            self.p.command(self.cmd())
            self.assertEqual(self.p.state()["selection"]["single"]["matched"], not reason)
            self.assertEqual(self.p.command(self.cmd("pick"))["result"], "rejected")
        self.publish(5, review=lambda *a, **k: dict(self.result, click=[641, 400]), **ramp)
        self.assertEqual(self.p.command(self.cmd())["reason"], "interlock")

    def test_pairing(self):
        with self.assertRaises(ValueError):
            self.publish(shot=2)
        with self.assertRaises(ValueError):
            self.publish(t=1.0)
        for bad in (dict(sha256=""), dict(pose=dict(self.pose, extra=1))):
            with self.assertRaises(ValueError):
                panel.unpack(self.packet, self.pred | bad)
        with self.assertRaises(ValueError):
            panel.exposure(dict(self.frame, camera="other"))

    def click(self, **changes):
        return (
            dict(
                seq=1,
                target="rgb",
                client=[330, 220],
                rect=[10, 20, 640, 400],
                viewport=[1280, 800],
                visual=[0, 0, 1280, 800, 1],
                scroll=[0, 50],
                dpr=2,
                at_ms=120.25,
                visible_frame=1,
            )
            | changes
        )

    def test_geometry_does_not_snap(self):
        self.publish()
        cmd = self.cmd()
        self.assertTrue(panel.click_matches(cmd, self.click()))
        self.assertTrue(panel.click_matches(self.cmd(point=[0, 0]), self.click(target="depth", client=[10, 20])))
        for changes in (
            dict(target="stop"),
            dict(client=[650, 220]),
            dict(client=[330, 420]),
            dict(client=[331, 220]),
            dict(rect=[10, 20, 0, 400]),
            dict(visual=[1, 0, 1280, 800, 1]),
            dict(visual=[0, 0, 1280, 800, 2]),
            dict(visible_frame=2),
            dict(viewport=[330, 800], visual=[0, 0, 330, 800, 1]),
        ):
            self.assertFalse(panel.click_matches(cmd, self.click(**changes)))
        for changes in (
            dict(seq=True),
            dict(at_ms=-1),
            dict(target="other"),
            dict(dpr=float("nan")),
            dict(scroll=[0, float("inf")]),
            dict(extra=0),
            dict(client=[True, 220]),
        ):
            self.assertFalse(panel.valid_click(self.click(**changes)))
        for target, action in (
            ("confirm", "confirm"),
            ("clear", "clear"),
            ("refresh", "refresh"),
            ("pick", "pick_place"),
            ("stop", "estop"),
        ):
            cmd = self.cmd(action, point=[20, 30] if target == "pick" else None)
            self.assertTrue(panel.click_matches(cmd, self.click(target=target)))

    def test_poll_diagnostics(self):
        first = dict(seq=1, planned_ms=0, start_ms=1, visible=True, previous=None)
        prev = dict(seq=1, returned_ms=2, drawn_ms=6, end_ms=7, stage="ok")
        second = dict(first, seq=2, planned_ms=501, start_ms=1800, previous=prev)
        for row in (first, second, dict(second, previous=dict(prev, stage="depth-fetch", drawn_ms=None))):
            self.assertEqual(panel.poll_sample(json.dumps(row)), row)
        for row in (
            dict(second, previous=None),
            dict(first, visible=1),
            dict(second, previous=dict(prev, stage="private")),
            dict(second, previous=dict(prev, end_ms=5)),
            dict(first, extra=1),
            dict(first, planned_ms=2),
        ):
            self.assertIsNone(panel.poll_sample(json.dumps(row)))
        for raw in (None, " " * 513, "{", '{"seq":1,"seq":2}'):
            self.assertIsNone(panel.poll_sample(raw))
        self.assertIsNone(self.p.beat)

    def test_archive_and_gateway(self):
        self.p.publish(self.packet, self.pred, trigger=1)
        with panel.gateway(self.p) as server:
            worker = threading.Thread(target=server.serve_forever, args=(0.02,))
            worker.start()
            try:
                host, port = server.server_address
                self.assertEqual(host, "127.0.0.1")
                headers = {
                    "X-Nero-Session": self.p.session,
                    "Origin": f"http://{host}:{port}",
                    "Content-Type": "application/json",
                }

                def request(path, cmd=None, code=200, extra=None):
                    conn = http.client.HTTPConnection(host, port, timeout=2)
                    try:
                        conn.request(
                            "POST" if cmd else "GET", path, json.dumps(cmd) if cmd else None, headers | (extra or {})
                        )
                        r = conn.getresponse()
                        self.assertEqual(r.status, code)
                        if code == 200 and extra and "Accept" in extra:
                            self.assertEqual(r.getheader("Content-Type"), "application/octet-stream")
                            self.assertEqual(r.getheader("Cache-Control"), "no-store")
                            self.assertEqual(r.getheader("X-Nero-Preview"), f"{path} 1280x800")
                        return r.read()
                    finally:
                        conn.close()

                html = request("/").decode()
                self.assertIn(self.p.session, html)
                self.assertIn("<fieldset disabled>", html)
                self.assertIn("安全停", html)
                self.assertIn(b"/review", request("/nero.js"))
                request("/nero.css")
                request("/state", code=403, extra={"X-Nero-Session": "bad"})
                request("/state", code=403, extra={"Host": "other"})
                self.assertEqual(json.loads(request("/state"))["gate"], "archive")
                for channel in ("rgb", "depth"):
                    self.assertTrue(request("/1/" + channel).startswith(b"\x89PNG"))
                raw = {"Accept": "application/octet-stream"}
                request("/2/rgb", code=404, extra=raw)
                request("/1/depth", code=403, extra=raw | {"X-Nero-Session": "old"})
                self.assertEqual(request("/1/rgb", extra=raw), self.frame["rgb"].tobytes())
                depth = request("/1/depth", extra=raw)
                self.assertEqual(len(depth), 1280 * 800)
                self.assertEqual((depth[0], depth[400 * 1280 + 640]), (0, 51))
                request("/review", self.cmd(), 403, {"Origin": "null"})
                self.assertEqual(json.loads(request("/review", self.cmd()))["reason"], "selection")
                self.assertEqual(json.loads(request("/review", self.cmd("confirm")))["reason"], "completed")
                seen = []

                def mapped(obj, click):
                    seen.append((obj, click))
                    return self.p.command(obj)

                self.assertIn(b'nero-mapping" content="0"', html.encode())
                self.p.mapped_command = mapped
                self.assertIn(b'nero-mapping" content="1"', request("/"))
                cmd = self.cmd("clear")
                click = self.click(target="clear")
                request("/review", dict(cmd, click=click), 403, {"X-Nero-Session": "other"})
                request("/review", dict(cmd, click=click, extra=1), 400)
                self.assertFalse(seen)
                result = json.loads(request("/review", dict(cmd, click=click)))
                self.assertEqual(result["id"], cmd["id"])
                self.assertEqual(seen, [(cmd, click)])
                result = json.loads(request("/review", dict(cmd, click=self.click(extra=1))))
                self.assertEqual(result["reason"], "debounced")
                self.assertEqual(seen[-1], (cmd, None))
            finally:
                server.shutdown()
                worker.join()
