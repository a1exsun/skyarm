"""Synthetic exposed images, actual loopback, no dynamics or browser."""

import http.client
import json
import math
import re
import secrets
import threading
import unittest

import numpy as np

from cockpit import nero_panel
from runner import nero_station

CLICK = [639, 399]  # first pixel nearest the centre of the raised 44 x 44 patch in exposure()


class Client:
    """Loopback page requests only. The selection is fixed by the test, never computed from the images."""

    def __init__(self, port):
        self.port = port
        self.headers = {}
        self.session = re.search(rb'name="nero-session" content="([0-9a-f]{32})"', self.get("/"))[1].decode()
        self.headers = {
            "X-Nero-Session": self.session,
            "Origin": f"http://127.0.0.1:{port}",
            "Content-Type": "application/json",
        }

    def get(self, path, body=None):
        c = http.client.HTTPConnection("127.0.0.1", self.port, timeout=2)
        try:
            c.request("GET" if body is None else "POST", path, body, self.headers)
            r = c.getresponse()
            if r.status != 200:
                raise ValueError(f"HTTP {r.status}")
            return r.read()
        finally:
            c.close()

    def state(self):
        state = json.loads(self.get("/state"))
        if state["session"] != self.session:
            raise ValueError("wrong session")
        return state

    def send(self, state, action, click=None):
        cmd = dict(
            session=self.session,
            frame=state["frame"],
            ack=state["ack"],
            action=action,
            point=click,
            id=secrets.token_hex(16),
        )
        reply = json.loads(self.get("/review", json.dumps(cmd)))
        if reply.get("id") != cmd["id"] or reply.get("action") != action:
            raise ValueError("unpaired reply")
        return reply


def exposure(n, now, status="stopped"):
    depth = np.full((800, 1280), 1.4, np.float32)
    depth[378:422, 618:662] = 1.34
    frame = dict(
        camera="feed_top",
        shot=n,
        t=n * 0.4 + 0.002,
        gray=None,
        depth=depth,
        rgb=np.zeros((800, 1280, 3), np.uint8),
        focal=400 / math.tan(math.pi / 8),
    )
    distances = np.full((2, 231), -1.0)
    distances[:, 104:117] = 0.329
    receipt = dict(status=status, speed=0.0, target=0.0, velocity=0.0, center=0.0, distances=distances.tolist())
    return nero_station.publish_args(frame, receipt, now)


class Timing(unittest.TestCase):
    def test_continuous_no_skip(self):
        self.now = 0

        def sleep(seconds):
            self.now += round(seconds * 1e9)

        pace = nero_station.Pace(lambda: self.now, sleep)
        self.assertEqual(pace.wait(0), 0)
        self.assertEqual(pace.wait(1), 2_000_000)
        self.now += 20_000_000
        self.assertEqual(pace.wait(2), 22_000_000)
        self.assertEqual(pace.peak, 18_000_000)
        with self.assertRaises(ValueError):
            pace.wait(4)
        self.assertEqual(pace.wait(3), 22_000_000)
        self.now += 500_000_000
        with self.assertRaises(TimeoutError):
            pace.wait(4)
        self.assertTrue(pace.tripped)
        self.assertEqual(pace.peak_at["step"], 4)

    def test_sustained_lag(self):
        now = 0
        pace = nero_station.Pace(lambda: now)
        pace.wait(0)
        for k in range(1, 126):
            now = 300_000_000 + k * 2_000_000
            pace.wait(k)
        with self.assertRaises(TimeoutError):
            pace.wait(126)

    def test_source_change(self):
        p = nero_station.HERE / "nero_station.py"
        self.assertEqual(nero_station.changed({p: p.read_bytes()}), [])
        self.assertEqual(nero_station.changed({p: b"other"}), [str(p)])


class Station(unittest.TestCase):
    def setUp(self):
        self.now = 1.0
        self.box = nero_station.Mailbox()
        self.panel = nero_station.ObservedPanel(source="script", submit=self.box.submit, clock=lambda: self.now)
        self.panel.publish(**exposure(1, self.now))
        self.server = nero_panel.gateway(self.panel)
        worker = threading.Thread(target=self.server.serve_forever, args=(0.01,), daemon=True)
        worker.start()
        self.addCleanup(self.server.server_close)
        self.addCleanup(worker.join)
        self.addCleanup(self.server.shutdown)
        self.client = Client(self.server.server_port)

    def select(self):
        state = self.client.state()
        self.assertTrue(self.client.get("/1/depth"))
        click = CLICK
        self.assertEqual(self.client.send(state, "select", click)["reason"], "selection")
        self.assertTrue(self.client.state()["selection"]["single"]["matched"])
        self.assertEqual(self.client.send(state, "confirm")["reason"], "stale")
        self.client.send(self.client.state(), "confirm")
        reply = self.client.send(self.client.state(), "pick_place", click)
        self.assertEqual(reply["result"], "queued")
        _, cmd = self.box.pending.get_nowait()
        self.assertEqual(self.panel.command(cmd)["reason"], "debounced")
        return reply["id"]

    def test_recheck_and_lost(self):
        key = self.select()
        self.now += 0.1
        self.assertTrue(self.panel.recheck(key, **exposure(2, self.now), continuous=True))
        self.assertTrue(self.panel.reviewed(key)["confirmed"])
        self.assertTrue(self.panel.allowed(key))
        self.now += 0.1
        self.assertFalse(self.panel.postcheck(key, **exposure(3, self.now, "lost")))
        self.assertFalse(self.panel.finish(key, "done", "completed"))
        self.assertTrue(self.panel.finish(key, "failed", "review_rejected"))
        self.assertEqual(self.client.state()["recent"][0]["result"], "failed")

    def test_discontinuity(self):
        key = self.select()
        self.now += 0.1
        self.assertFalse(self.panel.recheck(key, **exposure(2, self.now), continuous=False))
        self.assertFalse(self.panel.allowed(key))

    def test_return_review_only(self):
        for _ in range(6):
            self.now += 1
            self.client.state()
        self.assertFalse(self.client.state()["fresh"])
        key = self.select()
        self.now += 0.1
        self.assertTrue(self.panel.recheck(key, **exposure(2, self.now), continuous=True))
        self.assertTrue(self.panel.allowed(key))
        self.assertTrue(self.panel.request_return(key, 500))
        self.now += 0.2
        watch = dict(
            session=self.panel.session,
            step=600,
            shot=3,
            samples=20,
            status="review",
            reason=None,
            lost_at=420,
            returned_at=480,
            opened=True,
        )
        self.assertTrue(self.panel.postcheck(key, **exposure(3, self.now, "lost"), watch=watch))
        self.assertFalse(self.panel.allowed(key))
        self.assertFalse(self.panel.finish(key, "done", "completed"))
        self.assertTrue(self.panel.finish(key, "done", "reviewed"))
        state = self.client.state()
        self.assertEqual(state["live"]["enabled"], ["estop"])
        self.assertEqual(state["recent"][0]["arrival"], "lost")

    def test_disconnect(self):
        key = self.select()
        self.now += 0.1
        self.assertTrue(self.panel.recheck(key, **exposure(2, self.now), continuous=True))
        self.assertTrue(self.panel.allowed(key))
        self.now += 2.1
        self.assertFalse(self.panel.allowed(key))
        self.assertTrue(self.client.state()["live"]["stopped"])
        self.assertTrue(self.panel.heartbeats)

    def test_five_second_expiry_despite_heartbeat(self):
        key = self.select()
        self.now += 0.1
        self.assertTrue(self.panel.recheck(key, **exposure(2, self.now), continuous=True))
        for _ in range(6):
            self.now += 1
            self.client.state()
        self.assertFalse(self.panel.allowed(key))

    def test_preempt(self):
        self.assertTrue(self.box.submit({"action": "refresh"}))
        self.assertFalse(self.box.submit({"action": "refresh"}))
        self.assertTrue(self.box.submit({"action": "estop"}))
        self.assertTrue(self.box.stop.is_set())


if __name__ == "__main__":
    unittest.main()
