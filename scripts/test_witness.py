"""Exercise the reviewed synthetic witness in a temporary tree, with OS actions blocked."""

import runpy
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import check_boundaries as checks  # noqa: E402


def deny_actions(event, args):
    if event.startswith(("subprocess.", "socket.", "os.exec", "os.spawn", "os.posix_spawn", "os.system")):
        raise PermissionError(f"synthetic tests cannot use {event}")


def main():
    sys.addaudithook(deny_actions)
    with tempfile.TemporaryDirectory() as folder:
        root = Path(folder).resolve()
        modules = root / "evaluation"
        modules.mkdir()
        (modules / "out").mkdir()
        (root / "runner/out").mkdir(parents=True)
        for name in checks.WITNESS:
            source = checks.ROOT / "evaluation" / name
            if source.resolve() != source or not source.is_file():
                raise SystemExit(f"expected regular file at {source}")
            data = source.read_bytes()
            if checks.witness_errors(name, data):
                raise SystemExit(f"unreviewed witness source: {name}")
            (modules / name).write_bytes(data)
        tempfile.tempdir = str(root)
        fixture = runpy.run_path(str(modules / "test_capture.py"))["Synthetic"]

        class Safety(fixture):
            def test_help_requires_sealed_reply(self):
                capture = sys.modules["capture"]
                rows = ["HTML content " + capture.TITLE, "heading 挑战码 " + "a" * 32]
                sealed = [*rows, "heading 本件已结束 · 只读"]
                label = "text 短码、单号、出口用单个空格分隔。仅在此窗口显示一次"
                digest = capture.sha(b"ab12cd34")
                combined = "container, Text: 本地答复内容 确认本地答复 " + label.removeprefix("text ") + "。"
                for help_text in (label, label + "。", combined):
                    self.assertIsNone(capture.station_view([*sealed, help_text], digest)[2])
                    for page, key in ((rows, digest), (sealed, None)):
                        with self.assertRaises(ValueError):
                            capture.station_view([*page, help_text], key)
                with self.assertRaises(ValueError):
                    capture.station_view([*sealed, label + "。额外文字"], digest)

            def test_reply_field_never_confirms(self):
                capture = sys.modules["capture"]
                digest = capture.sha(b"ab12cd34")
                rows = ["HTML content " + capture.TITLE, "heading 挑战码 " + "a" * 32, "heading 本件已结束 · 只读"]
                for separator in (" ", ", Value: "):
                    field = f"text field (settable) 本地答复内容{separator}ab12cd34 SA12345678 Q"
                    self.assertIsNone(capture.station_view([*rows, field], digest)[2])
                    with self.assertRaises(ValueError):
                        capture.station_view([*rows, field], "0" * 64)
                with self.assertRaises(ValueError):
                    capture.station_view([*rows, "text 本批前件已读 · PRIVATE"], digest)

            def test_only_exact_scroll_controls_after_matching_input(self):
                capture = sys.modules["capture"]
                entry = f"text entry area (settable) Instructions {self.prompt}, Placeholder: Control computer"
                empty = entry.replace(" " + self.prompt, "")
                digest = self.args.prompt_sha256

                def group(value):
                    return [
                        f"scroll bar {value}",
                        f"value indicator {value}",
                        "increment arrow button",
                        "decrement arrow button",
                        "increment page button",
                        "decrement page button",
                    ]

                for value in ("0", "0.25", "1", "1.00"):
                    self.assertEqual(capture.launcher_state([entry, *group(value)], digest), ("idle", True))
                block = group("0.25")
                for rows in (
                    [empty, *block],
                    [*block, entry],
                    [entry, *block, *block],
                    [entry, *block[:-1]],
                    [entry, *block[:-1], "decrement page button PRIVATE"],
                    [entry, block[0], *group("1")[1:]],
                    *([entry, *group(v)] for v in ("-1", "1.01", "2", "NaN", "0.25 PRIVATE")),
                ):
                    with self.assertRaises(ValueError):
                        capture.launcher_state(rows, digest)
                with self.assertRaises(ValueError):
                    capture.launcher_state([entry, *block], "0" * 64)

            def test_no_overwrite(self):
                self.out.write_bytes(b"keep")
                with self.assertRaises(ValueError):
                    self.collect()
                self.assertEqual(self.out.read_bytes(), b"keep")
                self.assertFalse(self.calls)

            def test_outside_evidence_tree(self):
                self.args.out = root / "other.json"
                with self.assertRaises(ValueError):
                    self.collect()
                self.assertFalse(self.calls)
                self.assertFalse(self.args.out.exists())

            def test_only_local_read_commands(self):
                self.collect()
                for cmd in self.calls:
                    self.assertEqual(
                        cmd[:7],
                        [
                            "/Applications/Orca.app/Contents/Resources/bin/orca",
                            "computer",
                            "get-app-state",
                            "--environment",
                            "local",
                            "--json",
                            "--app",
                        ],
                    )
                    index = 10 if cmd[7] == "pid:112" else 8
                    self.assertIn(
                        cmd[index:],
                        [["--no-screenshot"], ["--screenshot-format", "jpeg", "--screenshot-max-edge", "1280"]],
                    )

        suite = unittest.defaultTestLoader.loadTestsFromTestCase(Safety)
        result = unittest.TextTestRunner().run(suite)
        if not result.wasSuccessful() or result.skipped or result.testsRun < 16:
            raise SystemExit("incomplete synthetic witness suite")


if __name__ == "__main__":
    main()
