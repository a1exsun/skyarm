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
                b'{"layout":"compact","inputs":"other"}',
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
