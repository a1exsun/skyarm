"""Synthetic page transport only. No browser, plant, launcher or pick command."""

import http.client
import json
import re
import threading
import unittest

from runner import nero_interactive as live
from runner.test_nero_station import exposure


class InteractiveTests(unittest.TestCase):
    def setUp(self):
        self.now = 10.0
        self.page = live.Page(live.base.Mailbox(), clock=lambda: self.now)
        self.server = live.gateway(self.page)
        worker = threading.Thread(target=self.server.serve_forever, args=(0.01,), daemon=True)
        worker.start()
        self.addCleanup(self.server.server_close)
        self.addCleanup(worker.join)
        self.addCleanup(self.server.shutdown)
        self.headers = {}

    def request(self, path, status=200, command=None):
        conn = http.client.HTTPConnection("127.0.0.1", self.server.server_port, timeout=2)
        try:
            if command is None:
                conn.request("GET", path, headers=self.headers)
            else:
                conn.request("POST", path, json.dumps(command), self.headers)
            response = conn.getresponse()
            self.assertEqual(response.status, status)
            return response.read()
        finally:
            conn.close()

    def open(self):
        raw = self.request("/")
        session = re.search(rb'name="nero-session" content="([0-9a-f]{32})"', raw)[1].decode()
        self.headers = {
            "X-Nero-Session": session,
            "Origin": f"http://127.0.0.1:{self.server.server_port}",
            "Content-Type": "application/json",
            "Accept": "application/octet-stream",
        }
        self.assertFalse(self.page.online.is_set())
        waiting = json.loads(self.request("/state"))
        self.assertTrue(waiting["waiting"])
        self.assertEqual(waiting["frame"], 0)
        self.assertTrue(self.page.online.wait(1))
        self.page.publish(**exposure(1, self.now))

    def test_handshake(self):
        self.request("/state", 403)
        self.open()
        state = json.loads(self.request("/state"))
        self.assertEqual(state["source"], "unverified")
        self.assertEqual(state["points"], [])
        self.assertNotIn("x", state["pose"])
        self.assertEqual(state["live"]["enabled"], ["estop"])
        self.assertEqual(len(self.request("/1/rgb")), 1280 * 800 * 3)
        self.assertNotIn("select", json.loads(self.request("/state"))["live"]["enabled"])
        self.assertEqual(len(self.request("/1/depth")), 1280 * 800)
        ready = json.loads(self.request("/state"))
        self.assertGreater(ready["ack"], state["ack"])
        self.assertIn("select", ready["live"]["enabled"])
        self.assertNotIn("refresh", ready["live"]["enabled"])
        self.assertTrue(self.page.box.pending.empty())

    def test_takeover(self):
        self.open()
        self.request("/", 409)
        self.assertEqual(self.page.failure, "takeover")
        self.assertTrue(self.page.box.stop.is_set())
        self.assertFalse(json.loads(self.request("/state"))["live"]["enabled"])

    def test_disconnect(self):
        self.open()
        self.now += 2
        self.request("/state")
        with self.assertRaisesRegex(InterruptedError, "signal_lost"):
            self.page.check()
        self.assertFalse(json.loads(self.request("/state"))["live"]["enabled"])

    def test_terminal(self):
        self.open()
        self.page.freeze("no_selection")
        state = json.loads(self.request("/state"))
        self.assertEqual(state["terminal"], "no_selection")
        self.assertEqual(state["live"]["enabled"], [])
        self.assertEqual(self.page.command({})["result"], "rejected")

    def test_limits(self):
        column = live.ContactColumn()
        self.assertEqual(column.pack().size, 0)
        for i in range(1025):
            column.append(live.np.array([i, -i]))
        self.assertEqual(column.pack().tolist(), [[i, -i] for i in range(1025)])
        self.assertEqual(live.seconds(180)("180"), 180)
        for value in ("0", "181"):
            with self.assertRaises(live.argparse.ArgumentTypeError):
                live.seconds(180)(value)
        self.open()
        self.page.deadline = self.now
        self.assertEqual(self.page.command({})["reason"], "timeout")
        self.assertTrue(self.page.box.stop.is_set())

    def test_estop(self):
        self.open()
        cmd = dict(session=self.page.session, frame=1, id="e" * 32, action="estop", ack=1, point=None)
        result = json.loads(self.request("/review", command=cmd))
        self.assertEqual(result["result"], "queued")
        with self.assertRaises(InterruptedError):
            self.page.check()
        self.page.freeze("interrupted")
        self.assertEqual(self.page.events[-1]["id"], cmd["id"])
        self.assertEqual(self.page.events[-1]["result"], "done")
        self.assertTrue(self.page.box.pending.empty())
