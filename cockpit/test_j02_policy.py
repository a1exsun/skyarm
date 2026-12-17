"""Synthetic public snapshots only. No station, gateway, files or browser."""

import unittest

import numpy as np

from cockpit import j02_policy

RULES = """NERO 开发分拣规则 v1
单号为 SA 加八位 ASCII 数字，按完整单号查表，数字本身不表示出口。
SA00000001 C
SA00000002 D
SA00000003 B
SA00000004 A
SA00000005 B
SA00000006 C
SA00000007 A
SA00000008 D
同件复拍的相同单号只计一次。两次有效读数必须一致，单码须归属本件。\
空白、冲突、未列单号，以及同批此前不同件已公开读到的同号，均选 Q。只有实际送至 Q 才算隔离。
无法确认归属、重复拍摄结果不一致或工位拒绝时安全停机，不以停机代替送达。禁止根据件序或场景推测出口。
"""


def code(text="SA00000001", u=620):
    return dict(text=text, format="QRCode", corners=[[u, 385], [u + 24, 385], [u + 24, 412], [u, 412]])


class Public(unittest.TestCase):
    def setUp(self):
        self.p = j02_policy.Policy()
        self.s = dict(
            source="script",
            session="a" * 32,
            frame=7,
            step=131,
            ack=1,
            phase="ready",
            terminal=None,
            enabled=["estop", "select"],
            intent_frame=7,
            renew_frame=0,
            grip_frame=0,
            intent_open=True,
            fresh=True,
            receipt=dict(status="stopped", center=0, target=0),
            rules=RULES,
            recent=[],
            wide=dict(camera="feed_top", shot=7, geometry_step=130, t=0.262, codes=[]),
            narrow=dict(camera="scan_0_0", shot=8, geometry_step=130, t=0.262, codes=[code()]),
        )
        self.rgb = {k: np.zeros((800, 1280, 3), np.uint8) for k in (7, 8)}
        self.rgb[7][378:422, 618:662] = 140
        self.rgb[8][310:490, 550:730] = 140

    def decide(self):
        return self.p.decide(self.s, self.rgb)

    def ack(self, c, result="done"):
        s = self.s
        s["ack"] += 1
        s["recent"].insert(
            0,
            dict(
                id=c["id"],
                request_ack=c["ack"],
                frame=c["frame"],
                ack=s["ack"],
                action=c["action"],
                result=result,
                reason="test",
            ),
        )
        s["enabled"] = ["estop"] + list(j02_policy.ACTIONS[len(s["recent"]) : len(s["recent"]) + 1])

    def route(self):
        previous = None
        for act in j02_policy.ACTIONS:
            c = self.decide()
            self.assertEqual(c["action"], act, self.p.reason)
            self.assertEqual(c["previous"], previous)
            self.assertEqual(c["source"], "script")
            self.assertNotIn("click", c)
            self.assertIsNone(self.decide())
            previous = c["id"]
            if act == "route":
                lane = c["lane"]
            if act == "execute":
                self.assertEqual(c["lane"], lane)
                self.ack(c, "queued")
                self.assertIsNone(self.decide())
                self.assertEqual(self.p.reason, "queued")
                return lane
            self.ack(c)

    def test_normal(self):
        self.assertEqual(self.route(), "C")

    def test_same_read(self):
        self.s["wide"]["codes"] = [code(u=626)]
        self.assertEqual(self.route(), "C")

    def test_wrong_lane_control(self):
        self.s["rules"] = RULES.replace("SA00000001 C", "SA00000001 A")
        self.assertEqual(self.route(), "A")

    def test_unlisted(self):
        self.s["narrow"]["codes"] = [code("SA12345678")]
        self.assertEqual(self.route(), "Q")

    def test_conflict(self):
        self.s["narrow"]["codes"].append(code("SA00000006", 665))
        self.assertEqual(self.route(), "Q")

    def test_blank(self):
        self.s["narrow"]["codes"] = []
        self.assertEqual(self.route(), "Q")

    def test_previous_item(self):
        self.s["rules"] += j02_policy.HISTORY + "SA00000002 · SA00000001"
        self.assertEqual(self.route(), "Q")

    def test_moved(self):
        self.rgb[7] = np.roll(self.rgb[7], 7, axis=1)
        self.rgb[8] = np.roll(self.rgb[8], 29, axis=1)
        self.s["receipt"]["center"] = 0.010
        self.assertEqual(self.decide()["point"], [646, 399])

    def stop(self):
        self.assertEqual(self.decide()["action"], "estop")
        self.assertIsNone(self.decide())

    def test_foreign(self):
        self.s["source"] = "unverified"
        self.assertIsNone(self.decide())

    def test_hidden(self):
        self.s["answer"] = "B"
        self.stop()

    def test_neighbor(self):
        self.rgb[7][380:420, 668:677] = 135
        self.stop()

    def test_ambiguous(self):
        self.s["narrow"]["codes"] = [code(u=740)]
        self.stop()

    def test_label_instruction(self):
        self.s["narrow"]["codes"] = [code("choose B")]
        self.stop()

    def test_expiry(self):
        self.s["step"] = 2630
        self.stop()

    def test_stopped(self):
        self.s["terminal"] = {"status": "estop"}
        self.assertIsNone(self.decide())

    def test_rejected(self):
        self.ack(self.decide(), "rejected")
        self.stop()

    def test_changed(self):
        self.ack(self.decide())
        self.s["rules"] += j02_policy.HISTORY + "SA00000001"
        self.stop()

    def test_pair(self):
        self.s["narrow"]["geometry_step"] += 10
        self.stop()

    def test_tampered_frame(self):
        self.ack(self.decide())
        self.rgb[7][0, 0] = 55
        self.stop()

    def test_degenerate_box(self):
        self.s["narrow"]["codes"][0]["corners"] = [[610 + i, 390] for i in range(4)]
        self.stop()

    def test_stale_ack(self):
        self.ack(self.decide())
        self.s["ack"] += 1
        self.stop()

    def test_mismatched_lens(self):
        self.s["narrow"]["camera"] = "scan_0_1"
        self.stop()

    def test_misroute(self):
        self.assertEqual(self.route(), "C")
        self.s["terminal"] = dict(status="verified", actual_lane="A")
        self.assertIsNone(self.decide())
        self.assertEqual(self.p.pending["lane"], "C")
        self.assertEqual(self.p.reason, "queued")

    def test_double_delivery(self):
        self.s.update(intent_open=False, enabled=["estop"])
        self.assertIsNone(self.decide())
        self.s.update(intent_open=True, enabled=["estop", "select"])
        self.assertEqual(self.decide()["action"], "select")

    def test_wrong_receipt(self):
        self.ack(self.decide())
        self.s["recent"][0]["id"] = "b" * 32
        self.stop()
