"""In-memory checks only. No trial, network or browser."""

import unittest
from unittest.mock import patch

from runner import j02_preview as preview


class PreviewTest(unittest.TestCase):
    def test_missing_digest(self):
        with self.assertRaises(ValueError):
            preview.read(("out", preview.BASE, "controller.json"), None)
        with self.assertRaises(ValueError):
            preview.read(("out", "j02-compact-interact-" + "1" * 32, "native.json"), None)
        with self.assertRaises(ValueError):
            preview.project("j02-compact-interact-../")

    def test_rgb_archive(self):
        with patch.object(preview.zipfile, "ZipFile") as constructor:
            archive = constructor.return_value.__enter__.return_value
            archive.namelist.return_value = "shot.npy t.npy camera.npy rgb.npy gray.npy depth.npy focal.npy".split()
            info = archive.getinfo.return_value
            info.file_size = 3072128
            info.compress_type = preview.zipfile.ZIP_STORED
            with self.assertRaises(ValueError):
                preview.picture(b"", preview.digest(b""))
            archive.read.assert_not_called()
            info.compress_type = preview.zipfile.ZIP_DEFLATED
            archive.read.return_value = b"x" * 128
            with self.assertRaises(ValueError):
                preview.picture(b"", preview.digest(b""))
            archive.read.assert_called_once_with("rgb.npy")

    def test_input_is_not_landing(self):
        event = dict(
            kind="command",
            ns=1250000000,
            command=dict(action="route", lane="B", id="hidden"),
            reply=dict(ack=3, result="rejected", session="hidden"),
        )
        self.assertEqual(preview.timeline([event], 1000000000), [[0.25, "选道 · B → 拒绝 · ACK 3"]])
        self.assertEqual(preview.lane("hidden"), "—")

    def test_mixed_manifest(self):
        for manifest in (b"{}", b'{"../trial":"invalid"}', b"[]"):
            with patch.object(preview, "read", return_value=manifest), self.assertRaises(ValueError):
                preview.mixed_assets({}, 41, preview.MIX_INDEX[41])

    def test_studio_manifest(self):
        for manifest in [b"{}", b'{"../private":"x"}', b'["scene.json"]']:
            with patch.object(preview, "read", return_value=manifest) as read, self.assertRaises(ValueError):
                preview.assets()
            read.assert_called_once_with(("out", "panel-views-v1", "index.json"), preview.VIEW_INDEX)

    def test_origin(self):
        headers = preview.BaseHTTPRequestHandler.MessageClass()
        headers["Host"] = preview.HOST
        self.assertTrue(preview.allowed(headers))
        headers["Origin"] = "null"
        self.assertFalse(preview.allowed(headers))
        del headers["Origin"]
        headers["Host"] = preview.HOST
        self.assertFalse(preview.allowed(headers))

    def test_version(self):
        with patch.object(
            preview,
            "read",
            side_effect=[
                b'{"missing":[],"sha256":{"result.json":"x"}}',
                b'{"evidence":{"preregistration.json":"x","native.json":"x"}}',
                b'{"layout":"compact","inputs":"other","fixture":0,"prior_reads":[]}',
                b"{}",
            ],
        ):
            with self.assertRaises(ValueError):
                preview.project("j02-compact-interact-" + "1" * 32)

    def test_interruption_is_not_completion(self):
        monitor = dict(status="window_closed", complete=False)
        failed = dict(status="failed", reason="interrupted")
        self.assertIn("中断", preview.outcome(monitor, failed, "interact"))
        done = dict(status="done", reason="completed")
        for invalid in (monitor, dict(status="completed", complete=False), dict(status="window_closed", complete=True)):
            with self.assertRaises(ValueError):
                preview.outcome(invalid, done, "interact")
        valid = dict(status="completed", complete=True, station_exit=0, host_exit=0)
        self.assertEqual(preview.outcome(valid, done, "interact"), "流程完成")
        with self.assertRaises(ValueError):
            preview.outcome(valid, failed, "interact")

    def test_native_events_never_create_commands(self):
        edges = [dict(order=i, click_seq=1, down=i == 1, ns=i * 1000000000, target=[32, 89]) for i in (1, 2)]
        native = dict(registration=dict(registered_ns=0), edges=edges)
        self.assertEqual(preview.audit_rows(native), [[1, "1 · 按下 · 点击序号 1"], [2, "2 · 松开 · 点击序号 1"]])
        self.assertEqual(preview.timeline([], 0), [])
        with self.assertRaises(ValueError):
            preview.audit_rows(dict(native, edges=edges[::-1]))

    def test_handoff_is_not_compact(self):
        old = "j02-compact-interact-" + "1" * 32
        new = "j02-handoff-interact-" + "2" * 32
        data = dict(
            layout="compact",
            fixture=0,
            prior_reads=[],
            compact_parent=preview.VERSION,
            inputs=preview.HANDOFF_VERSION,
            focus_policy="official-launcher-once-before-input-v1",
        )
        self.assertEqual(preview.version_for(new, data, preview.HANDOFF_PLAN), 60)
        for name, pre, pin in (
            (old, data, preview.HANDOFF_PLAN),
            (new, dict(data, inputs=preview.VERSION), preview.HANDOFF_PLAN),
            (new, dict(data, fixture=False), preview.HANDOFF_PLAN),
            (new, data, "0" * 64),
            (new, dict(data, focus_policy="other"), preview.HANDOFF_PLAN),
        ):
            with self.assertRaises(ValueError):
                preview.version_for(name, pre, pin)

    def test_partial_is_not_zero_or_success(self):
        bg = dict(host_activation_down=1, host_activation_up=1, host_first_failure=dict(code="private", ns=1))
        public = preview.diagnostics(bg)
        self.assertEqual(public, dict(activation=[1, 1], failure="其他异常"))
        result = dict(complete=False, status="window_closed")
        summary = preview.incomplete(result, public)
        self.assertIsNone(summary["clicks"])
        self.assertNotIn("commands", summary)
        self.assertFalse(summary["shots"])
        for forbidden in (dict(result, complete=True), dict(result, status="completed")):
            with self.assertRaises(ValueError):
                preview.incomplete(forbidden, public)

    def test_fixed_archives_survive_rotation(self):
        retained = [preview.INTERRUPTED, preview.HANDOFF_INTERRUPTED, preview.PANEL_INTERRUPTED, preview.REVIEWED]
        names = ["j02-handoff-interact-" + str(i) * 32 for i in range(6)]

        def read(parts, modified=False):
            return 1 if modified else retained + names

        with patch.object(preview, "read", read), patch.object(preview, "project", lambda name: name):
            self.assertEqual(preview.json.loads(preview.payload()), [preview.BASE, *retained, *names[-4:]])

    def test_panel_requires_distinct_lineage(self):
        name = "j02-panel-interact-" + "a" * 32
        data = dict(
            layout="compact",
            fixture=0,
            prior_reads=[],
            compact_parent=preview.VERSION,
            handoff_parent=preview.HANDOFF_VERSION,
            inputs=preview.PANEL_VERSION,
            focus_policy="official-panel-104-before-input-v1",
        )
        self.assertEqual(preview.version_for(name, data, preview.PANEL_PLAN), 61)
        for candidate, pre, pin in (
            (name.replace("panel", "handoff"), data, preview.PANEL_PLAN),
            (name, data, preview.HANDOFF_PLAN),
            (name, dict(data, inputs=preview.HANDOFF_VERSION), preview.PANEL_PLAN),
            (name, dict(data, handoff_parent=preview.VERSION), preview.PANEL_PLAN),
            (name, dict(data, focus_policy="official-launcher-once-before-input-v1"), preview.PANEL_PLAN),
        ):
            with self.assertRaises(ValueError):
                preview.version_for(candidate, pre, pin)

    def test_panel_diagnostics_are_not_commands(self):
        bg = dict(host_activation_down=1, host_activation_up=1, host_first_failure=dict(code="fail_panel_inactive"))
        self.assertEqual(preview.diagnostics(bg, 60)["failure"], "其他异常")
        self.assertNotIn("panelChecks", preview.diagnostics(bg, 60))
        for value, expected in ((True, None), (-1, None), (0, 0), (1, 1)):
            self.assertEqual(preview.diagnostics(dict(bg, host_panel_verified=value), 61)["panelChecks"], expected)
        extra = preview.diagnostics(bg, 61)
        self.assertIsNone(extra["panelChecks"])
        summary = preview.incomplete(dict(complete=False, status="window_closed"), extra, version=61)
        self.assertEqual(summary["version"], 61)
        self.assertEqual(summary["activation"], [1, 1])
        self.assertEqual(summary["failure"], "宿主失活或前台条件不符")
        self.assertNotIn("commands", summary)

    def test_point_rejection_only(self):
        event = dict(kind="command", ns=1, command=dict(action="select", point=[351, 398]))
        for result, reason, shown in (
            ("rejected", "point_unconfirmed", True),
            ("done", "point_unconfirmed", False),
            ("rejected", "hidden", False),
        ):
            reply = dict(result=result, reason=reason, ack=1)
            label = preview.timeline([dict(event, reply=reply)], 0)[0][1]
            self.assertEqual("point_unconfirmed" in label, shown)
            self.assertNotIn("hidden", label)

    def test_offline_support_needs_both_pins_and_exact_run(self):
        controller = preview.FIXED[preview.REVIEWED]
        report = preview.REVIEWED_REPORT
        self.assertEqual(preview.offline_review(preview.REVIEWED, controller, report), {"offlineSupport": "B"})
        self.assertEqual(preview.offline_review(preview.PANEL_INTERRUPTED, controller, report), {})
        for first, second in (("0" * 64, report), (controller, "0" * 64)):
            with self.assertRaises(ValueError):
                preview.offline_review(preview.REVIEWED, first, second)
