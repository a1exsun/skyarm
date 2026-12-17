import json
import unittest
from concurrent.futures import ThreadPoolExecutor
from unittest.mock import patch

from station import BIN, CASES, A, B, Parcel, Zone, run
from vision import LocalModel, camera, decode


class StationTests(unittest.TestCase):
    def test_matrix(self):
        expected = {
            "顶标直送": "传送带 A",
            "侧标入位": "货位 B3",
            "底标抬件": "传送带 A",
            "底标遮挡": "货位 B3",
            "双臂争用": "传送带 A",
            "坏码": "面单未完整解码",
            "坏码伴随有效码": "面单未完整解码",
            "多码冲突": "多码冲突",
            "跨面冲突": "多码冲突",
            "无路由": "无路由",
            "出口阻塞": "出口阻塞",
            "超时": "超时",
            "指令载荷": "非法载荷",
        }
        self.assertEqual(CASES.keys(), expected.keys())
        for name, p in CASES.items():
            with self.subTest(name=name):
                r = run(p)
                ok = expected[name] in ("传送带 A", "货位 B3")
                self.assertEqual(r["result"], expected[name] if ok else BIN)
                self.assertEqual(r["reason"], "正常" if ok else expected[name])
                for s in r["steps"]:
                    active = [
                        k for k, v in s["arms"].items() if v not in ("待机", "等待")
                    ]
                    self.assertEqual(active, [s["owner"]] if s["owner"] else [])
                self.assertIsNone(s["owner"])
                self.assertEqual(s["position"], r["result"])
                if name == "底标遮挡":
                    self.assertTrue(s["flipped"])
                    self.assertFalse(
                        any(t["codes"] for t in r["steps"] if not t["flipped"])
                    )
                    self.assertIn("换抓架", [t["position"] for t in r["steps"]])
                if name == "双臂争用":
                    self.assertTrue(
                        any(
                            t["arms"]["右"] == "等待" and t["owner"] == "左"
                            for t in r["steps"]
                        )
                    )

    def test_pixels(self):
        self.assertFalse(decode(camera((A,), "fork")))
        self.assertEqual(set(decode(camera((A, B)))), {A.encode(), B.encode()})
        with patch("station.camera", return_value=camera((B,))):
            self.assertEqual(run(Parcel(top=(A,)))["result"], "货位 B3")

    def test_interlock(self):
        zone = Zone()
        with ThreadPoolExecutor(2) as pool:
            self.assertEqual(sum(pool.map(zone.enter, ["左", "右"])), 1)
        other = "右" if zone.owner == "左" else "左"
        self.assertRaises(RuntimeError, zone.leave, other)
        zone.leave(zone.owner)
        self.assertTrue(zone.enter(other))

    def test_no_model_authority(self):
        for reply in [
            {"skill": "top", "code": A},
            {"skill": "lift"},
            {"skill": "send"},
            None,
        ]:
            self.assertEqual(
                run(Parcel(top=(A,)), lambda *_, value=reply: value)["reason"],
                "非法技能",
            )
        self.assertEqual(run(Parcel())["reason"], "无可读码")

    @patch("vision.http.client.HTTPConnection")
    def test_adapter(self, client):
        policy = LocalModel(8000, "mock")
        conn = client.return_value
        response = conn.getresponse.return_value
        response.status = 200
        response.read.return_value = json.dumps(
            {"choices": [{"message": {"content": '{"skill":"side"}'}}]}
        )
        r = run(Parcel(side=(B,)), policy)
        self.assertEqual(r["steps"][1]["action"], "侧视扫码")
        self.assertEqual(r["reason"], "非法技能")
        self.assertEqual(conn.request.call_args.args[2].count("data:image/png"), 3)
        conn.request.side_effect = TimeoutError
        self.assertEqual(run(Parcel(top=(A,)), policy)["reason"], "超时")
