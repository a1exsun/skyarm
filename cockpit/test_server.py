"""Gateway on 127.0.0.1 with a fake bridge: cross-site guards, no extra endpoints, page invariants, and the
out-of-process baseline client seeing exactly what the browser sees. No simulator."""

import copy
import http.client
import json
import pathlib
import re
import sys
import unittest

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
import baseline  # noqa: E402
import server  # noqa: E402
import test_protocol  # noqa: E402

TOKEN = test_protocol.TOKEN


class Fake:
    def __init__(self):
        self.obs = copy.deepcopy(test_protocol.OBS)
        self.cmds, self.beats, self.views = [], 0, []

    def observe(self):
        return copy.deepcopy(self.obs)

    def frame(self, fid, cam):
        return b"\xff\xd8jpeg" if fid == self.obs["frame_id"] else None

    def submit(self, obj):
        self.cmds.append(obj)
        return {"cmd_id": str(obj.get("cmd_id")), "status": "queued"}

    def beat(self):
        self.beats += 1

    def set_view(self, cam):
        self.views.append(cam)


class Gateway(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.fake = Fake()
        f = cls.fake
        cls.httpd = server.serve(f.observe, f.frame, f.submit, f.beat, f.set_view, port=0)
        cls.port = cls.httpd.server_address[1]
        cls.host = f"127.0.0.1:{cls.port}"

    @classmethod
    def tearDownClass(cls):
        cls.httpd.shutdown()
        cls.httpd.server_close()

    def req(self, method, path, body=None, **headers):
        h = {"Host": self.host, "X-Cockpit-Session": TOKEN, **headers}
        h = {k: v for k, v in h.items() if v is not None}
        c = http.client.HTTPConnection("127.0.0.1", self.port, timeout=5)
        c.request(method, path, body=body, headers=h)
        r = c.getresponse()
        data = r.read()
        c.close()
        return r.status, dict(r.getheaders()), data

    def post(self, obj, **headers):
        h = {"Content-Type": "application/json", "Origin": f"http://{self.host}", **headers}
        return self.req("POST", "/api/cmd", json.dumps(obj).encode(), **h)

    def test_binds_loopback_only(self):
        self.assertEqual(self.httpd.server_address[0], "127.0.0.1")

    def test_page_carries_session_and_every_outlet_in_fixed_order(self):
        st, h, body = self.req("GET", "/", **{"X-Cockpit-Session": None})
        self.assertEqual(st, 200)
        page = body.decode()
        self.assertIn(f'content="{TOKEN}"', page)
        self.assertEqual(re.findall(r'data-outlet="([A-Z])"', page), ["A", "B", "C", "D", "Q"])
        self.assertIn('id="estop"', page)
        self.assertNotRegex(page, r"(?i)success|score|correct|truth|remaining|正确|得分")
        self.assertEqual(h["Cache-Control"], "no-store")
        self.assertIn("frame-ancestors 'none'", h["Content-Security-Policy"])

    def test_state_is_the_bridge_observation_byte_for_byte(self):
        st, _, body = self.req("GET", "/api/state?view=overview")
        self.assertEqual(st, 200)
        self.assertEqual(json.loads(body), self.fake.obs)
        self.assertIn("overview", self.fake.views)

    def test_baseline_client_sees_exactly_the_same_state(self):
        c = baseline.Client(f"http://127.0.0.1:{self.port}")
        self.assertEqual(c.session, TOKEN)
        self.assertEqual(c.state(), json.loads(self.req("GET", "/api/state")[2]))

    def test_baseline_does_not_follow_commands_into_a_new_item(self):
        c = baseline.Client(f"http://127.0.0.1:{self.port}")
        c.active_seq = self.fake.obs["item_seq"] + 1
        with self.assertRaisesRegex(RuntimeError, "item changed"):
            c.send("scan", {"yaw_deg": 0})

    def test_route_preserves_conflicts_and_errors(self):
        code = "SA12345678"
        table = {code: "B"}
        good = {"status": "ok", "texts": [code]}
        self.assertEqual(baseline.route([good, good], table), "B")
        for other in ({"status": "ok", "texts": ["SA87654321"]}, {"status": "damaged", "texts": []}):
            self.assertEqual(baseline.route([good, other], table), "Q")
        self.assertEqual(baseline.route([good], {}), "Q")
        self.assertEqual(baseline.route([], table), "Q")

    def test_guards(self):
        cases = [
            (("GET", "/api/state"), {"Host": "evil.example:80"}, 421),
            (("GET", "/api/state"), {"X-Cockpit-Session": None}, 403),
            (("GET", "/api/state"), {"X-Cockpit-Session": "f" * 32}, 403),
            (("GET", "/api/state"), {"Sec-Fetch-Site": "cross-site"}, 403),
            (("GET", "/api/frame?id=3&cam=top"), {"X-Cockpit-Session": None}, 403),
            (("GET", "/api/debug"), {}, 404),
            (("GET", "/api/truth"), {}, 404),
            (("GET", "/../telemetry/manifest.json"), {}, 404),
            (("GET", "/api/frame?id=3&cam=../../etc"), {}, 404),
            (("GET", "/api/frame?id=x&cam=top"), {}, 400),
            (("DELETE", "/api/cmd"), {}, 405),
            (("OPTIONS", "/api/cmd"), {}, 405),
        ]
        for (method, path), headers, want in cases:
            self.assertEqual(self.req(method, path, **headers)[0], want, (method, path, headers))

    def test_post_guards(self):
        n = len(self.fake.cmds)
        self.assertEqual(self.post({"a": 1}, Origin="http://evil.example")[0], 403)
        self.assertEqual(self.post({"a": 1}, **{"Content-Type": "text/plain"})[0], 415)
        self.assertEqual(self.post({"a": 1}, **{"X-Cockpit-Session": "f" * 32})[0], 403)
        self.assertEqual(self.post({"a": 1}, **{"Sec-Fetch-Site": "same-site"})[0], 403)
        self.assertEqual(self.post({"a": "x" * 9000})[0], 413)
        self.assertEqual(self.req("POST", "/api/cmd", b"{", **{"Content-Type": "application/json"})[0], 400)
        self.assertEqual(len(self.fake.cmds), n, "a refused request must never reach the bridge")
        st, _, body = self.post(test_protocol.cmd())
        self.assertEqual((st, json.loads(body)["status"]), (200, "queued"))
        self.assertEqual(self.fake.cmds[-1], test_protocol.cmd())

    def test_read_only_history_rejects_commands(self):
        handler = self.httpd.RequestHandlerClass
        n = len(self.fake.cmds)
        try:
            handler.read_only = True
            handler.completed = {"source": "script", "history": []}
            self.assertEqual(self.post(test_protocol.cmd())[0], 410)
            status, _, body = self.req("GET", "/api/state")
            self.assertEqual((status, json.loads(body)), (410, handler.completed))
            self.assertEqual(self.req("GET", "/api/state", **{"X-Cockpit-Session": "a" * 32})[0], 403)
            self.assertEqual(n, len(self.fake.cmds))
        finally:
            handler.read_only = False
            handler.completed = None

    def test_frames(self):
        st, h, body = self.req("GET", "/api/frame?id=3&cam=top")
        self.assertEqual((st, h["Content-Type"], body[:2]), (200, "image/jpeg", b"\xff\xd8"))
        self.assertEqual(self.req("GET", "/api/frame?id=2&cam=top")[0], 404)


if __name__ == "__main__":
    unittest.main()
