"""Probe server, its read-only stream and the observer, all on 127.0.0.1 with ephemeral ports. No browser."""

import hashlib
import http.client
import json
import socket
import sys
import tempfile
import threading
import time
import unittest
from http.server import ThreadingHTTPServer
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from cockpit import probe, probe_view  # noqa: E402


def request(port, method, path, body=None, **headers):
    conn = http.client.HTTPConnection("127.0.0.1", port, timeout=5)
    conn.request(method, path, body=body, headers=headers)
    r = conn.getresponse()
    data = r.read()
    conn.close()
    return r.status, data


def lines(port, count):
    with socket.create_connection(("127.0.0.1", port), timeout=5) as conn, conn.makefile("rb") as f:
        return [json.loads(f.readline()) for _ in range(count)]


class Server(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.stream = probe.Stream(0)
        assets = probe.loaded()
        self.run = probe.Run(self.tmp.name, self.stream, assets, "f" * 64)
        self.httpd = probe.server(self.run, assets, 0)
        self.port = self.httpd.server_port
        threading.Thread(target=self.httpd.serve_forever, daemon=True).start()

    def tearDown(self):
        self.httpd.shutdown()
        self.httpd.server_close()
        self.run.close()
        self.stream.close()
        self.tmp.cleanup()

    def post(self, body, session=None, **headers):
        data = body if type(body) is bytes else json.dumps(body).encode()
        fields = {"Content-Type": "application/json", "X-Probe-Session": session or self.run.session}
        return request(self.port, "POST", "/api/log", data, **(fields | headers))[0]

    def test_page_carries_session_seed_and_mode(self):
        status, page = request(self.port, "GET", "/")
        self.assertEqual(status, 200)
        self.assertIn(f'content="{self.run.session}"'.encode(), page)
        self.assertIn(f'name="probe-seed" content="{self.run.seed}"'.encode(), page)
        self.assertIn(b'name="probe-mode" content="probe"', page)
        self.assertEqual(request(self.port, "GET", "/probe.js")[0], 200)
        self.assertEqual(request(self.port, "GET", "/etc/passwd")[0], 404)
        self.assertEqual(request(self.port, "GET", "/", Host="evil.example")[0], 403)
        run = json.loads((self.run.dir / "run.json").read_text())
        self.assertEqual(run["seed"], self.run.seed)
        self.assertEqual(
            run["assets"]["/probe.js"], hashlib.sha256((ROOT / "cockpit/probe.js").read_bytes()).hexdigest()
        )

    def test_log_is_append_only_in_seq_order(self):
        one = {"seq": 1, "events": [{"type": "click", "t": 1.5, "x": 3, "trusted": True}]}
        self.assertEqual(self.post(one, session="0" * 32), 403)
        self.assertEqual(self.post(one, Origin="http://evil.example"), 403)
        self.assertEqual(self.post(b'{"seq": 1, "events": [{"type": "click", "t": NaN}]}'), 400)
        self.assertEqual(self.post({"seq": 1, "events": []}), 400)
        self.assertEqual(self.post({"seq": 1, "events": [{"type": "x", "rx": 1}]}), 400)
        self.assertEqual(self.post(one), 200)
        self.assertEqual(self.post(one), 200)  # the page retrying a kept batch
        self.assertEqual(self.post({"seq": 3, "events": [{"type": "click"}]}), 409)
        self.assertEqual(self.post({"seq": 2, "events": [{"type": "end", "t": 9}]}), 200)
        rows = [json.loads(s) for s in (self.run.dir / "events.jsonl").read_text().splitlines()]
        self.assertEqual([(r["seq"], r["type"]) for r in rows], [(1, "click"), (2, "end")])
        self.assertEqual(rows[0]["x"], 3)
        self.assertIsNotNone(self.run.ended)

    def test_stream_replays_the_run_and_cannot_be_written(self):
        self.assertEqual(self.post({"seq": 1, "events": [{"type": "click", "t": 1}]}), 200)
        with socket.create_connection(("127.0.0.1", self.stream.port), timeout=5) as conn:
            f = conn.makefile("rb")
            head, events = json.loads(f.readline()), json.loads(f.readline())
            self.assertEqual(self.post({"seq": 2, "events": [{"type": "keydown", "key": "Tab"}]}), 200)
            live = json.loads(f.readline())
        self.assertEqual(head, {"type": "run", "run": self.run.name, "seed": self.run.seed, "prompt_sha256": "f" * 64})
        self.assertEqual(events["events"], [{"type": "click", "t": 1}])
        self.assertEqual(live["events"], [{"type": "keydown", "key": "Tab"}])
        with socket.create_connection(("127.0.0.1", self.stream.port), timeout=5) as conn:
            try:  # the read side is shut at accept: a write reaches nothing, at most it resets this client
                conn.sendall(b'{"type":"events","events":[{"type":"end"}]}\n')
                time.sleep(0.2)
            except OSError:
                pass
        self.assertIsNone(self.run.ended)
        self.assertEqual(len((self.run.dir / "events.jsonl").read_text().splitlines()), 2)


class Prompt(unittest.TestCase):
    def test_frozen_and_without_answers(self):
        raw = probe.PROMPT.read_bytes()
        self.assertEqual(hashlib.sha256(raw).hexdigest(), probe.PROMPT_SHA256)
        text = raw.decode("utf-8")
        for leak in ("SA", "Esc", "4096", "3.1416", "-27.5", "包裹已到达", "px", "m/s"):
            self.assertNotIn(leak, text)
        self.assertIn("SkyArm 能力探针", text)
        self.assertIn("<title>SkyArm 能力探针</title>", (ROOT / "cockpit/probe.html").read_text())


class Observer(unittest.TestCase):
    def test_stream_reaches_the_observer_page(self):
        stream = probe.Stream(0)
        stream.publish({"type": "run", "run": "probe-x", "seed": 5, "prompt_sha256": "0"})
        stream.publish({"type": "events", "rx": 1.0, "events": [{"type": "click", "x": 1, "y": 2}]})
        feed = probe_view.Feed()
        threading.Thread(target=feed.read, args=(stream.port,), daemon=True).start()
        web = ThreadingHTTPServer(("127.0.0.1", 0), probe_view.handler(feed))
        threading.Thread(target=web.serve_forever, daemon=True).start()
        try:
            status, page = request(web.server_port, "GET", "/")
            self.assertEqual(status, 200)
            self.assertIn(b'name="probe-mode" content="view"', page)
            conn = http.client.HTTPConnection("127.0.0.1", web.server_port, timeout=5)
            conn.request("GET", "/events")
            r = conn.getresponse()
            got = []
            deadline = time.monotonic() + 5
            while len(got) < 3 and time.monotonic() < deadline:
                line = r.fp.readline()
                if line.startswith(b"data: "):
                    got.append(json.loads(line[6:]))
                    if len(got) == 2:
                        stream.publish({"type": "events", "rx": 2.0, "events": [{"type": "keydown", "key": "Enter"}]})
            conn.close()
            self.assertEqual([m["type"] for m in got], ["run", "events", "events"])
            self.assertEqual(got[2]["events"][0]["key"], "Enter")
        finally:
            web.shutdown()
            web.server_close()
            stream.close()


if __name__ == "__main__":
    unittest.main()
