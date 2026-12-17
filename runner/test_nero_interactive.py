"""Synthetic page transport only. No browser, plant, launcher or physical execution."""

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
        self.assertIn(b'name="nero-mapping" content="1"', raw)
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

    def sample(self, seq=1):
        return dict(
            session=self.page.session,
            id=f"{seq:032x}",
            frame=1,
            ack=self.page.ack,
            action="select",
            point=[640, 400],
            click=dict(
                seq=seq,
                target="rgb",
                client=[320, 200],
                viewport=[1440, 900],
                rect=[0, 0, 640, 400],
                visual=[0, 0, 1440, 900, 1],
                scroll=[0, 0],
                dpr=2,
                at_ms=seq * 500,
                visible_frame=1,
            ),
        )

    def rows(self, kind="command"):
        return [row for row in self.page.timeline + self.page.transport if row["kind"] == kind]

    def test_mapping_replay(self):
        self.open()
        cmd = self.sample()
        for reason in ("interlock", "debounced"):
            reply = json.loads(self.request("/review", command=cmd))
            self.assertEqual(reply["reason"], reason)
        first, second = self.rows()
        self.assertEqual((first["attempt"], second["attempt"]), (1, 2))
        self.assertEqual((first["mapping"], second["mapping"]), ("matched", "sequence"))
        self.assertIsNone(first["reply"]["point"])
        self.assertEqual(first["command"]["point"], cmd["point"])
        self.assertEqual(first["click"], cmd["click"])
        self.assertLessEqual(first["received_ns"], first["sampled_ns"])
        self.assertLessEqual(first["sampled_ns"], first["ns"])
        self.assertGreater(first["uptime_ns"], 0)
        self.assertTrue(self.page.box.pending.empty())

    def test_invalid_mapping(self):
        self.open()
        for seq, change in enumerate(
            (
                {"client": [321, 200]},
                {"visible_frame": 2},
                {"visual": [0, 0, 1440, 900, 2]},
                {"private": "secret"},
                {"dpr": float("nan")},
            ),
            1,
        ):
            cmd = self.sample(seq)
            cmd["click"].update(change)
            self.request("/review", command=cmd)
        self.assertEqual([row["mapping"] for row in self.rows()], ["geometry"] * 3 + ["invalid"] * 2)
        cmd = self.sample(6)
        cmd["ack"] += 1
        self.request("/review", command=cmd)
        self.assertEqual(self.rows()[-1]["mapping"], "stale")
        self.assertEqual(self.rows()[-1]["reply"]["reason"], "stale")
        self.page.command({"private": "secret"})
        self.assertEqual(self.rows()[-1]["command"], {})
        self.assertNotIn("secret", json.dumps(self.page.timeline, allow_nan=False))
        self.assertTrue(self.page.box.pending.empty())

    def test_http_rejection(self):
        self.open()
        self.request("/review", 400, dict(self.sample(), extra="secret"))
        self.headers["Origin"] = "null"
        self.request("/review", 403, self.sample())
        self.assertEqual([row["status"] for row in self.rows("http_rejected")], [400, 403])
        self.assertEqual(self.rows(), [])
        self.assertNotIn("secret", json.dumps(self.page.timeline))

    def test_poll_timing(self):
        self.open()
        sample = dict(seq=1, visible=False, planned_ms=0, start_ms=4, previous=None)
        self.headers["X-Nero-Poll"] = json.dumps(sample)
        self.request("/state")
        self.headers["X-Nero-Poll"] = "not-json"
        self.request("/state")
        self.assertEqual(self.rows("poll")[-2]["poll"], sample)
        self.assertIsNone(self.rows("poll")[-1]["poll"])
        poll = self.rows("poll")[-2]
        self.assertLessEqual(poll["accepted_ns"], poll["started_ns"])
        self.assertEqual(self.rows("state")[-2]["accepted_ns"], poll["accepted_ns"])

    def test_async_receipt(self):
        self.open()
        self.request("/1/rgb")
        self.request("/1/depth")
        self.request("/state")
        self.request("/review", command=self.sample())
        confirm = self.sample(2)
        confirm.update(action="confirm", point=None)
        confirm["click"]["target"] = "confirm"
        self.request("/review", command=confirm)
        pick = self.sample(3)
        pick["action"] = "pick_place"
        pick["click"]["target"] = "pick"
        self.request("/review", command=pick)
        self.request("/review", command=pick)
        self.assertEqual(self.rows()[2]["reply"]["result"], "queued")
        self.assertEqual(self.rows()[3]["reply"]["reason"], "debounced")
        self.assertTrue(self.page.finish(pick["id"], "failed", "review_rejected"))
        (row,) = self.rows("outcome")
        self.assertEqual(row["attempt"], 3)
        self.assertEqual(row["receipt_seq"], self.page.events[-1]["seq"])
        self.assertEqual(row["result"], "failed")
        self.assertEqual(self.rows()[2]["command"]["point"], self.page.box.pending.get_nowait()[1]["point"])
