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
        if not result.wasSuccessful() or result.skipped or result.testsRun < 12:
            raise SystemExit("incomplete synthetic witness suite")


if __name__ == "__main__":
    main()
