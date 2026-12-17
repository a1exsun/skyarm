"""Mutation tests use strings, never live apps, system logs or captures."""

import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import check_boundaries as checks  # noqa: E402


class Runner(unittest.TestCase):
    def test_independent_handoff(self):
        source = (checks.ROOT / "runner/batch.py").read_text(encoding="utf-8")
        self.assertEqual(checks.runner_errors(source), [])
        for before, after in (
            ('"--segments"', '"--remote-debugging-port=9222"'),
            ("str(self.port)", "str(request)"),
            ("self.child.stdin.close()", "pass"),
            ("self.child.stdin.close()", "self.child.stdin.write(b'cmd')"),
            ('f"{i:02d}.json"', '"00.json"'),
            ('row["evidence"] = str', 'row["evidence"] = read'),
            ("rows.append(row)", 'write(run / "evidence" / "00.json", events)'),
            ("rows.append(row)", "row.update(evidence=summary)"),
        ):
            with self.subTest(after=after):
                self.assertIn(before, source)
                self.assertTrue(checks.runner_errors(source.replace(before, after)))


if __name__ == "__main__":
    unittest.main()
