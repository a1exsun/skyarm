"""Loopback and synthetic stop receipts only. No motion, process launch or sensor imports."""

import hashlib
import http.client
import json
import math
import secrets
import threading
import unittest

import numpy as np

from cockpit import nero_live, nero_panel


class Live(unittest.TestCase):
    def setUp(self):
        self.now = 0.0
        self.queue = []
        self.p = nero_live.LivePanel(
            submit=lambda cmd: self.queue.append(cmd) is None, clock=lambda: self.now, source="script"
        )
        self.click = [640, 400]
        args, kwargs = self.inputs(1)
        self.p.publish(*args, **kwargs)
        self.p.state()

    def inputs(self, n, shift=0.0, reasons=(), status="stopped", gap=0.0, color=0, step=None):
        t = float(n) if step is None else (step + 1) * 0.002
        depth = np.full((800, 1280), 1.4, np.float32)
        depth[378:422, 618:662] = 1.34
        frame = dict(
            camera="feed_top",
            shot=n,
            t=t,
            gray=None,
            rgb=np.full((800, 1280, 3), color, np.uint8),
            depth=depth,
            focal=400 / math.tan(math.pi / 8),
        )
        raw = nero_panel.exposure(frame)
        sha = hashlib.sha256(raw).hexdigest()
        pose = dict(
            x=shift,
            y=0.0,
            length=0.06,
            width=0.06,
            height=0.06,
            pitch_m=0.00138,
            yaw=0.0,
            period=90,
            top_fill=1.0,
            edge_m=0.3,
            reasons=[],
            identity="unverified",
        )
        distances = np.full((2, 231), -1.0)
        distances[:, 104:117] = 0.329 + gap
        gate = dict(status=status, speed=0.0, velocity=0.0, target=0.0, center=0.0, distances=distances)
        header = dict(sha256=sha, shot=n, t=t, geometry_t=t - 0.002, receipt=gate)

        def select(rgb, d, f, point, receipt):
            self.assertEqual(point, self.click)
            return dict(click=point, pose=pose, reasons=[], confirmed=True)

        def review(rgb, d, f, receipt, click):
            return dict(select(rgb, d, f, click, receipt), reasons=list(reasons), confirmed=status == "stopped")

        return (raw, dict(sha256=sha, pose=pose)), dict(
            trigger=n, t_sim=t, captured=self.now, header=header, select_ramp=select, review=review
        )

    def cmd(self, action, **changes):
        return (
            dict(
                session=self.p.session,
                id=secrets.token_hex(16),
                action=action,
                frame=self.p.frame,
                ack=self.p.ack,
                point=self.click if action in ("select", "pick_place") else None,
            )
            | changes
        )

    def send(self, action, **changes):
        return self.p.command(self.cmd(action, **changes))

    def queue_pick(self):
        self.assertEqual(self.send("select")["reason"], "selection")
        self.assertEqual(self.send("confirm")["result"], "done")
        row = self.send("pick_place")
        self.assertEqual(row["result"], "queued")
        return row["id"]

    def capture(self, key, continuous=True, **changes):
        self.now += 0.1
        a, k = self.inputs(2, **changes)
        return self.p.recheck(key, *a, continuous=continuous, **k)

    def returned(self, status="lost", request=True, changes=None, **sample):
        key = self.queue_pick()
        self.assertTrue(self.capture(key, step=1000))
        self.assertTrue(self.p.allowed(key))
        self.assertFalse(self.p.request_return("stale", 1500))
        if request:
            self.assertTrue(self.p.request_return(key, 1500))
        self.now += 0.1
        a, k = self.inputs(3, step=1580, status=status, **({"reasons": ["arrival_unconfirmed"]} | sample))
        watch = dict(
            session=self.p.session,
            step=1580,
            shot=3,
            samples=16,
            status="review",
            reason=None,
            lost_at=1100,
            returned_at=1400,
            opened=True,
        )
        return key, self.p.postcheck(key, *a, watch=watch | (changes or {}), **k)

    def test_return_review_only(self):
        key, reviewed = self.returned()
        self.assertTrue(reviewed)
        self.assertFalse(self.p.finish(key, "done", "completed"))
        self.assertTrue(self.p.finish(key, "done", "reviewed"))
        state = self.p.state()
        live = state["live"]
        self.assertEqual(state["gate"], "blocked")
        self.assertEqual(live["motion"]["review"], "review_only")
        self.assertTrue(live["motion"]["ended"])
        self.assertEqual((live["arrival"], live["physical"], live["identity"]), ("lost", "unassessed", "unverified"))
        self.assertEqual(live["enabled"], ["estop"])
        for action in ("refresh", "select", "confirm", "pick_place"):
            self.assertEqual(self.send(action)["reason"], "interlock")
        self.assertFalse(self.p.allowed(key))

    def test_return_rejected(self):
        for case in (
            dict(status="unstable"),
            dict(status="jump"),
            dict(status="stopped"),
            dict(request=False),
            dict(shift=0.011),
            dict(reasons=["arrival_unconfirmed", "non_unique"]),
            *(
                dict(changes=c)
                for c in (
                    dict(session="stale"),
                    dict(samples=15),
                    dict(step=1575),
                    dict(shot=2),
                    dict(opened=False),
                    dict(status="manual"),
                    dict(lost_at=1450),
                )
            ),
        ):
            with self.subTest(case=case):
                self.setUp()
                key, reviewed = self.returned(**case)
                self.assertFalse(reviewed)
                self.assertFalse(self.p.finish(key, "done", "reviewed"))
                self.assertTrue(self.p.finish(key, "failed", "review_rejected"))
                live = self.p.state()["live"]
                self.assertEqual(live["arrival"], case.get("status", "lost"))
                self.assertEqual(live["motion"]["review"], "manual")
                self.assertEqual(live["enabled"], ["estop"])

    def test_long_thought_fresh_execution_and_lost_return(self):
        for i in range(1, 9):
            self.now = i
            self.p.state()
        self.assertFalse(self.p.fresh())
        key = self.queue_pick()
        self.assertEqual(self.p.frame, 1)
        self.assertFalse(self.p.allowed(key))
        self.assertFalse(self.p.finish(key, "done", "completed"))
        self.assertTrue(self.capture(key))
        self.assertEqual(self.p.reviewed(key)["click"], self.click)
        self.assertTrue(self.p.allowed(key))
        self.now += 0.5
        a, k = self.inputs(3, status="lost")
        self.assertFalse(self.p.postcheck(key, *a, **k))
        self.assertEqual(self.p.state()["gate"], "blocked")
        self.assertFalse(self.p.finish(key, "done", "completed"))
        self.assertTrue(self.p.finish(key, "failed", "review_rejected"))
        self.assertIsNone(self.p.state()["selection"])

    def test_reselect(self):
        for changes in (
            dict(shift=0.003),
            dict(color=128),
            dict(reasons=["non_unique"]),
            dict(status="lost"),
            dict(gap=0.004),
            dict(continuous=False),
        ):
            with self.subTest(changes=changes):
                self.setUp()
                key = self.queue_pick()
                self.assertFalse(self.capture(key, **changes))
                self.assertFalse(self.p.allowed(key))
                self.assertTrue(self.p.finish(key, "failed", "review_rejected"))
                self.assertEqual(self.send("select", frame=1)["reason"], "stale")

    def test_only_matching_finish_can_complete(self):
        key = self.queue_pick()
        self.assertTrue(self.capture(key))
        self.assertTrue(self.p.allowed(key))
        self.now += 0.1
        a, k = self.inputs(3)
        self.assertTrue(self.p.postcheck(key, *a, **k))
        self.assertFalse(self.p.finish("other", "done", "completed"))
        self.assertEqual(self.p.events[-1]["result"], "queued")
        self.assertTrue(self.p.finish(key, "done", "completed"))
        self.assertFalse(self.p.finish(key, "done", "completed"))

    def test_expired_recheck_and_old_trigger(self):
        for n in (1, 2):
            with self.subTest(trigger=n):
                self.setUp()
                key = self.queue_pick()
                self.now += 0.1
                a, k = self.inputs(n)
                if n == 2:
                    for _ in range(6):
                        self.now += 1
                        self.p.state()
                self.assertFalse(self.p.recheck(key, *a, continuous=True, **k))
                self.assertFalse(self.p.allowed(key))

    def test_plan_timeout(self):
        key = self.queue_pick()
        self.assertTrue(self.capture(key))
        for _ in range(6):
            self.now += 1
            self.p.state()
        self.assertFalse(self.p.allowed(key))
        self.assertIsNone(self.p.reviewed(key))

    def test_preemption(self):
        key = self.queue_pick()
        self.assertEqual(self.send("refresh")["result"], "rejected")
        self.assertEqual(self.send("estop", session="other")["result"], "rejected")
        self.assertTrue(self.capture(key))
        self.assertTrue(self.p.allowed(key))
        stop = self.send("estop", frame=1, ack=1)
        self.assertEqual(stop["result"], "queued")
        self.assertFalse(self.p.allowed(key))
        self.assertFalse(self.p.finish(key, "done", "completed"))
        self.assertTrue(self.p.finish(stop["id"], "done", "completed"))
        self.assertEqual([o["action"] for o in self.queue], ["pick_place", "estop"])
        self.assertNotIn("refresh", self.p.state()["live"]["enabled"])

    def test_stop_during_capture_discards_late_verification(self):
        key = self.queue_pick()
        self.now += 0.1
        args, kwargs = self.inputs(2)
        review = kwargs["review"]

        def interrupt(*args, click):
            self.assertEqual(self.send("estop")["result"], "queued")
            return review(*args, click=click)

        kwargs["review"] = interrupt
        self.assertFalse(self.p.recheck(key, *args, continuous=True, **kwargs))
        self.assertEqual(self.p.frame, 1)
        self.assertIsNone(self.p.reviewed(key))
        self.assertEqual(self.p.events[-2]["result"], "dropped")

    def test_loss_latches(self):
        key = self.queue_pick()
        self.assertTrue(self.capture(key))
        self.assertTrue(self.p.allowed(key))
        self.now += 2
        self.assertFalse(self.p.allowed(key))
        self.assertTrue(self.p.state()["live"]["stopped"])
        self.assertEqual(self.p.events[-1]["reason"], "signal_lost")

    def test_confirm_binding_and_repeated_id(self):
        cmd = self.cmd("select")
        self.p.command(cmd)
        self.assertEqual(self.p.command(cmd)["reason"], "debounced")
        self.assertEqual(self.send("confirm", ack=cmd["ack"])["reason"], "stale")
        self.send("confirm")
        self.assertEqual(self.send("pick_place", point=[641, 400])["result"], "rejected")
        self.assertFalse(self.queue)
        self.now += 3
        self.assertFalse(self.p.state()["confirmed"])

    def test_loopback_refresh(self):
        with nero_panel.gateway(self.p) as server:
            worker = threading.Thread(target=server.serve_forever, args=(0.02,))
            worker.start()
            try:
                host, port = server.server_address
                headers = {
                    "Origin": f"http://{host}:{port}",
                    "X-Nero-Session": self.p.session,
                    "Content-Type": "application/json",
                }

                def request(cmd=None):
                    conn = http.client.HTTPConnection(host, port, timeout=2)
                    try:
                        conn.request(
                            "POST" if cmd else "GET",
                            "/review" if cmd else "/state",
                            json.dumps(cmd) if cmd else None,
                            headers,
                        )
                        return json.loads(conn.getresponse().read())
                    finally:
                        conn.close()

                self.assertEqual(request()["source"], "script")
                cmd = self.cmd("refresh")
                self.assertEqual(request(cmd)["result"], "queued")
                self.assertTrue(self.capture(cmd["id"], continuous=False))
                self.assertTrue(self.p.finish(cmd["id"], "done", "completed"))
                self.assertEqual(request()["frame"], 2)
                self.assertEqual(request(cmd)["reason"], "debounced")
                self.assertEqual(request()["recent"][0]["result"], "done")
            finally:
                server.shutdown()
                worker.join()
