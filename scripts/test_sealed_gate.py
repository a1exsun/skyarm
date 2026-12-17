"""Review the D8 boundary as source only. Never reserve a slot or generate a seed."""

import ast
import hashlib
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
# Re-review every output path and the order of reservation, verification and private release.
SEALED_SHA = "0968a0d1f6af0eb787c477112bc59b367d55677a58941c7a852e389928925556"


def launch(source):
    fn = next(n for n in ast.parse(source).body if isinstance(n, ast.FunctionDef) and n.name == "sealed_run")
    return [
        ast.unparse(stmt) for stmt in fn.body if any(isinstance(n, ast.Name) and n.id == "cmd" for n in ast.walk(stmt))
    ]


class SealBoundary(unittest.TestCase):
    def test_public_argv_only(self):
        source = (ROOT / "runner/batch.py").read_text()
        expected = [
            "cmd = command('evaluation/prepare.py', '--sealed-stdin', '--line', LINE, '--out', src, "
            "'--registry', registry, '--source', args.source, "
            "'--prompt-sha256', digest(prompt), '--freeze-tag', args.freeze)",
            "if args.support:\n    cmd.append('--support')",
            "proc = subprocess.Popen(cmd, cwd=run, stdin=subprocess.PIPE, stdout=subprocess.PIPE, "
            "stderr=subprocess.DEVNULL, bufsize=0)",
        ]
        self.assertEqual(launch(source), expected)
        for extra in ("seed", "truth", "faults"):
            changed = source.replace('"--sealed-stdin",', f'"--sealed-stdin", "--{extra}", {extra},')
            self.assertNotEqual(launch(changed), expected)

    def test_reviewed_release(self):
        source = (ROOT / "evaluation/sealed.py").read_bytes()
        self.assertEqual(hashlib.sha256(source).hexdigest(), SEALED_SHA, "review D8 before updating source lock")
        for old, new in (
            (b"persist_truth=False", b"persist_truth=True"),
            (b"encoded(ticket)", b"encoded(seed)"),
            (b"faults=faults)", b"faults=faults, truth=truth)"),
            (b"secrets.token_bytes(32)", b"secrets.token_bytes(32) + secrets.token_bytes(32)"),
            (b'plan["batch_id"]', b'reply["batch_id"]'),
            (b"batch_sha256=sha(summary)", b'batch_sha256=reply["batch_sha256"]'),
            (b"check_registration(REGISTRY,", b"ignore(REGISTRY,"),
            (b"check_slot(slot, plan, truth", b"ignore(slot, plan, truth"),
        ):
            with self.subTest(old=old):
                self.assertIn(old, source)
                self.assertNotEqual(hashlib.sha256(source.replace(old, new, 1)).hexdigest(), SEALED_SHA)


if __name__ == "__main__":
    unittest.main()
