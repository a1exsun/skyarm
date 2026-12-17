"""Synthetic in-memory fixtures only."""

import json
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import click_audit as audit  # noqa: E402


class Offline(unittest.TestCase):
    def setUp(self):
        window, session = "a" * 16, "b" * 16
        commitments = [audit.commitment(window, session, i, str(i) * 64) for i in (1, 2)]
        self.reg = dict(window=window, session=session, registered_ns=1, expires_ns=500, commitments=commitments)
        self.pin = audit.digest(self.reg)
        self.app = dict(
            session=session,
            takeover=False,
            items=[
                dict(opened_ns=100 * i, closed_ns=100 * i + 90, challenge_sha256=str(i) * 64, actions=[])
                for i in (1, 2)
            ],
        )
        self.clicks, self.commands = [], []
        for seq, (result, reason) in enumerate(
            [("done", "completed"), ("no_action", "disabled"), ("rejected", "busy")], 1
        ):
            item = 1 if seq < 3 else 2
            target = 5 if seq != 2 else [3, 1023]
            t = 100 * item + 10 * seq
            self.app["items"][item - 1]["actions"].append(dict(ns=t, target=target))
            common = dict(window=window, item=item, commitment=commitments[item - 1], target=target)
            self.clicks.append(dict(common, seq=seq, ns=t + 2))
            self.commands.append(
                dict(
                    common,
                    click_seq=seq,
                    ns=t + 3,
                    result=result,
                    reason=reason,
                    cmd_sha256=None if seq == 2 else "c" * 63 + str(seq),
                )
            )

    def compare(self, **changes):
        data = dict(
            registration=self.reg, pinned_sha256=self.pin, clicks=self.clicks, commands=self.commands, session=self.app
        )
        report = audit.compare(**(data | changes))
        self.assertEqual(report["operator"], "unverified")
        self.assertLessEqual(report.keys(), {"operator", "alignment", "rows", "issue"})
        return report

    def reject(self, **changes):
        report = self.compare(**changes)
        self.assertEqual(report["alignment"], "incomplete")
        self.assertIn("issue", report)

    def test_diagnostic_only(self):
        self.clicks[0]["os_match"] = True
        report = self.compare()
        self.assertEqual(report["alignment"], "consistent")
        self.assertEqual([r["reason"] for r in report["rows"]], ["completed", "disabled", "busy"])
        self.assertIsNone(report["rows"][1]["os_match"])
        for private in (self.reg["window"], self.app["session"], self.pin, "target", "challenge", "cmd_sha256"):
            self.assertNotIn(private, json.dumps(report))

    def test_missing_or_copied_stream(self):
        self.reject(session=None)
        self.reject(clicks=[], session=None)
        self.reject(session=self.commands)
        self.reject(session=dict(self.app, items=self.clicks[:2]))
        self.reject(session=dict(self.app, items=self.app["items"][:1]))
        self.reject(clicks=self.clicks[:-1])
        self.reject(commands=self.commands[1:])
        self.reject(commands=self.commands + self.commands[:1])
        self.app["items"][0]["actions"][0]["ns"] = self.clicks[0]["ns"]
        self.reject()

    def test_reuse_and_reordering(self):
        for field, value in (
            ("click_seq", 1),
            ("cmd_sha256", self.commands[0]["cmd_sha256"]),
            ("ns", 112),
            ("window", "c" * 16),
            ("target", 6),
            ("item", 1),
            ("commitment", self.reg["commitments"][0]),
        ):
            with self.subTest(field=field):
                self.reject(commands=[*self.commands[:2], dict(self.commands[2], **{field: value})])
        self.reject(clicks=self.clicks[::-1])
        self.reject(clicks=[self.clicks[0], *self.clicks])
        self.reject(clicks=[self.clicks[0], dict(self.clicks[1], ns=110), self.clicks[2]])
        self.app["items"][1]["opened_ns"] = 140
        self.reject()

    def test_pin_and_challenge(self):
        self.reject(registration=dict(self.reg, expires_ns=501))
        self.reject(session=dict(self.app, session="c" * 16))
        self.app["items"][1]["challenge_sha256"] = "3" * 64
        self.reject()
        self.app["items"][1]["challenge_sha256"] = "1" * 64
        self.assertEqual(self.compare()["issue"], "challenge_reused")

    def test_takeover_and_privacy(self):
        for value in (True, None, 0):
            self.reject(session=dict(self.app, takeover=value))
        for patch in (
            dict(os_match=False),
            dict(os_match=1),
            dict(target=[1024, 0]),
            dict(target=True),
            dict(text="private"),
            dict(pid=42),
            dict(ns=110),
        ):
            self.reject(clicks=[dict(self.clicks[0], **patch), *self.clicks[1:]])
        self.reject(commands=[dict(self.commands[0], reason="free text"), *self.commands[1:]])
        self.reject(commands=[self.commands[0], dict(self.commands[1], cmd_sha256="d" * 64), self.commands[2]])

    def test_expiry_and_delay(self):
        self.reg["expires_ns"] = 250
        self.pin = audit.digest(self.reg)
        self.assertEqual(self.compare()["issue"], "item_clock")
        self.reg["expires_ns"] += audit.MAX_DELAY_NS + 100
        self.pin = audit.digest(self.reg)
        self.app["items"][1]["closed_ns"] += audit.MAX_DELAY_NS
        self.commands[-1]["ns"] += audit.MAX_DELAY_NS
        self.assertEqual(self.compare()["issue"], "delay")
