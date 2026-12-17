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


class Nero(unittest.TestCase):
    def setUp(self):
        session = "f" * 32
        reg = dict(window="a" * 16, session="b" * 16, registered_ns=1, expires_ns=500, commitments=["c" * 64])
        self.pin = audit.digest(
            dict(
                registration_sha256=audit.digest(reg),
                page_session_sha256=audit.hashlib.sha256(session.encode("ascii")).hexdigest(),
            )
        )
        edges = [
            dict(order=i, click_seq=1, item=1, down=i == 1, ns=40 + i, target=[512, 512], viewport=[1200, 800])
            for i in (1, 2)
        ]
        click = dict(seq=1, window=reg["window"], item=1, ns=42, commitment="c" * 64, target=[512, 512])
        self.native = dict(operator="unverified", stopped=False, item=1, registration=reg, edges=edges, clicks=[click])
        cmd = dict(id="d" * 32, session=session, frame=1, ack=2, action="select", point=[640, 400])
        page = dict(
            seq=1,
            visible_frame=1,
            target="rgb",
            client=[600, 400],
            rect=[280, 200, 640, 400],
            viewport=[1200, 800],
            visual=[0, 0, 1200, 800, 1],
            scroll=[0, 0],
            at_ms=20,
            dpr=2,
        )
        receipt = dict(
            seq=1,
            ns=48,
            id=cmd["id"],
            frame=1,
            observed_frame=1,
            request_ack=2,
            ack=3,
            action="select",
            point=[640, 400],
            result="no_action",
            reason="selection",
            cmd_sha256=None,
        )
        self.event = dict(
            kind="command",
            frame=1,
            step=1,
            ns=50,
            received_ns=45,
            sampled_ns=46,
            uptime_ns=44,
            attempt=1,
            observed_ack=2,
            mapping="matched",
            command=cmd,
            click=page,
            reply=receipt.copy(),
        )
        self.timeline = [
            dict(kind="root", ns=2, frame=0, step=0),
            dict(kind="published", ns=5, frame=1, step=1),
            dict(kind="preview", channel="rgb", frame=1, served_frame=1, ns=10, step=1, sha256="a" * 64),
            dict(kind="preview", channel="depth", frame=1, served_frame=1, ns=20, step=1, sha256="b" * 64),
            dict(kind="state", frame=1, served_frame=1, ns=30, step=1, ack=2),
            self.event,
            dict(kind="terminal", status="timeout", ns=75, frame=1, step=1),
        ]
        self.public = dict(
            timeline=self.timeline,
            session=session,
            attempts=1,
            transport=[],
            source="unverified",
            identity="unverified",
            score=False,
            certified=False,
            source_consistent=True,
            heartbeat_ns=[29],
            receipts=[receipt],
            first_control=None,
            status="timeout",
            terminal="timeout",
            close_reason=None,
            closed_ns=90,
            clock_domains=dict(
                ns="time.monotonic_ns", uptime_ns="CLOCK_UPTIME_RAW", at_ms="event.timeStamp", poll="performance.now"
            ),
        )

    def check_issue(self, reason, paired=None):
        result = audit.compare_nero(self.public, self.native, self.pin)
        self.assertEqual(result["operator"], "unverified")
        self.assertEqual(result["alignment"], "incomplete")
        self.assertEqual(result["issue"], reason)
        self.assertEqual(result.get("paired"), paired)
        if self.pin is not None:
            self.assertNotIn(self.pin, json.dumps(result))
        return result

    def test_pair_diagnostic(self):
        self.check_issue("missing_independent_session", 1)
        self.pin = None
        self.check_issue("missing_binding")
        self.pin = audit.digest(
            dict(registration_sha256=audit.digest(self.native["registration"]), page_session=self.public["session"])
        )
        self.check_issue("binding")
        self.native = None
        self.check_issue("missing_native")

    def test_empty_archive(self):
        self.timeline.remove(self.event)
        self.public.update(receipts=[], attempts=0)
        self.public.pop("session")
        self.native = None
        self.check_issue("empty_stream")
        self.timeline.insert(-1, dict(kind="stop", reason="signal_lost", frame=1, step=1, ns=70))
        self.timeline[-1]["status"] = "signal_lost"
        self.public.update(terminal="signal_lost", status="signal_lost", close_reason="signal_lost")
        self.assertEqual(self.check_issue("signal_lost")["heartbeat_gap_ns"], 41)

    def test_replay_and_takeover(self):
        self.event["command"]["frame"] = 0
        self.check_issue("stale_command")
        self.event["command"].update(frame=1, ack=1)
        self.check_issue("stale_command")
        self.timeline.insert(1, dict(self.timeline[0], ns=3))
        self.check_issue("takeover")

    def test_edges_and_clock(self):
        self.event["uptime_ns"] = 40
        self.check_issue("uptime")
        self.event["uptime_ns"] = 44
        self.native["edges"][1]["click_seq"] = 2
        self.check_issue("edge_order")
        self.native["edges"].pop()
        self.check_issue("edge_count")

    def test_mapping_and_receipt(self):
        self.event["click"]["client"][0] = 601
        self.check_issue("image_point")
        self.event["click"]["client"][0] = 600
        self.public["receipts"][0]["reason"] = "cancelled"
        self.check_issue("reply_changed")
        self.public["receipts"] = []
        self.check_issue("missing_receipt")

    def test_queued_terminal(self):
        cmd = self.event["command"]
        cmd.update(action="estop", point=None)
        self.event["click"]["target"] = "stop"
        receipt = self.public["receipts"][0]
        receipt.update(
            action="estop",
            point=None,
            result="queued",
            reason="accepted",
            cmd_sha256=audit.hashlib.sha256(json.dumps(cmd, sort_keys=True).encode()).hexdigest(),
        )
        self.event["reply"] = receipt.copy()
        self.check_issue("missing_receipt")
        self.public["receipts"].append(dict(receipt, seq=2, result="done", reason="completed", ns=55))
        self.check_issue("missing_outcome")
        self.timeline.insert(
            -1,
            dict(
                kind="outcome",
                frame=1,
                step=1,
                ns=56,
                id=cmd["id"],
                attempt=1,
                receipt_seq=2,
                result="done",
                reason="completed",
            ),
        )
        self.check_issue("missing_independent_session", 1)
        self.timeline[-2]["attempt"] = 2
        self.check_issue("outcome_mismatch")

    def test_session_and_source(self):
        self.event["command"]["session"] = "e" * 32
        self.check_issue("session_or_reuse")
        self.public["source"] = "script"
        self.check_issue("source")

    def test_reused_command(self):
        self.timeline[-1:-1] = [
            dict(self.timeline[4], ns=51, ack=3),
            dict(self.event, ns=60, attempt=2, command=dict(self.event["command"], ack=3), received_ns=53),
        ]
        self.public.update(heartbeat_ns=[29, 51], attempts=2)
        self.check_issue("session_or_reuse")

    def archive(self, bound=20, release="confirmed"):
        reg = self.native["registration"]
        reg["registered_ns"] = 10
        page = audit.hashlib.sha256(self.public["session"].encode("ascii")).hexdigest()
        registration = dict(
            registration=reg,
            registration_sha256=audit.digest(reg),
            policy_sha256="a" * 64,
            files={},
            source="unverified",
            case="cube",
            score=False,
        )
        pair = dict(registration_sha256=audit.digest(reg), page_session_sha256=page)
        binding = dict(pair, binding_sha256=audit.digest(pair), bound_ns=bound)

        def encode(obj):
            return json.dumps(obj).encode()

        raw = {
            "native.json": encode(self.native) + b"\n",
            "binding.json": encode(binding),
            audit.STATION_REPORT: encode(self.public),
        }
        events = [
            dict(phase=phase, uptime_ns=ns)
            for phase, ns in zip(
                "background enable port online closed window_exit archive".split(),
                [2, 5, 15, 45, 85, 95, 100],
                strict=True,
            )
        ]
        result = dict(
            operator="unverified",
            score=False,
            status=self.public["status"],
            station_exit=int(self.public["status"] != "reviewed"),
            host_exit=0,
            ended_ns=110,
            events=events,
            evidence={k: audit.hashlib.sha256(v).hexdigest() for k, v in raw.items()},
        )
        return raw | {
            "result.json": encode(result),
            "registration.json": encode(registration),
            "snapshot/page.sha256": page.encode("ascii"),
            "release.json": encode(dict(release=release, ns=115)),
        }

    def foreground(self, raw, issue):
        result = audit.compare_foreground(raw)
        self.assertEqual(result["issue"], issue)
        self.assertIs(result["score"], False)
        self.assertEqual(result["operator"], "unverified")
        self.assertEqual(result["alignment"], "incomplete")
        self.assertNotIn(self.public["session"], json.dumps(result))
        if issue != "missing_independent_session":
            self.assertNotIn("paired", result)
        return result

    def test_foreground_binding(self):
        raw = self.archive()
        self.assertEqual(self.foreground(raw, "missing_independent_session")["paired"], 1)
        for bad in (
            audit.digest(self.public["session"]).encode(),
            audit.hashlib.sha256(raw["snapshot/page.sha256"]).hexdigest().encode(),
            raw["snapshot/page.sha256"] + b"\n",
        ):
            self.foreground(raw | {"snapshot/page.sha256": bad}, "page_digest")
        for late in (41, 42):
            self.foreground(self.archive(bound=late), "edge_seal")
        raw["native.json"] += b" "
        self.foreground(raw, "archive_digest")

    def test_foreground_phases(self):
        self.foreground(self.archive(release="manual_close"), "release")
        raw = self.archive()
        raw["release.json"] = b'{"ns":115,"release":"confirmed","enable_token":"synthetic"}'
        self.foreground(raw, "schema")
        raw = self.archive()
        raw["result.json"] = raw["result.json"].replace(b'"enable"', b'"online"')
        self.foreground(raw, "phases")
        self.timeline.pop()
        self.foreground(self.archive(), "incomplete_timeline")

    def test_foreground_rejection(self):
        row = self.public["receipts"][0]
        row.update(
            result="rejected",
            reason="interlock",
            point=None,
            cmd_sha256=audit.hashlib.sha256(json.dumps(self.event["command"], sort_keys=True).encode()).hexdigest(),
        )
        self.event["reply"] = row.copy()
        self.assertEqual(self.foreground(self.archive(), "missing_independent_session")["rejected"], 1)
        self.event["reply"] = dict(result="rejected", reason="interlock")
        self.foreground(self.archive(), "rejected_without_receipt")

    def test_foreground_false_terminal(self):
        self.timeline[-1]["status"] = "reviewed"
        self.public.update(status="reviewed", terminal="reviewed")
        self.foreground(self.archive(), "terminal_mismatch")
