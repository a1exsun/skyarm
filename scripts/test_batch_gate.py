"""Parse batch wiring without importing a plant, a renderer or a grading process."""

import ast
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def function(path, name):
    tree = ast.parse((ROOT / path).read_text())
    for part in name.split("."):
        tree = next(n for n in tree.body if isinstance(n, (ast.ClassDef, ast.FunctionDef)) and n.name == part)
    return tree


def wiring_errors(fn, targets, *, batch=False):
    errors = []
    nodes = list(ast.walk(fn))
    assignments = [
        n for n in nodes if isinstance(n, ast.Name) and n.id == "support" and not isinstance(n.ctx, ast.Load)
    ]
    if batch:
        # Only one assignment, before the loop. Never infer a configuration from a segment or its faults.
        prefix = []
        for stmt in fn.body:
            if isinstance(stmt, ast.For):
                break
            prefix.append(ast.unparse(stmt))
        if len(assignments) != 1 or "support = plan.get('support', False)" not in prefix:
            errors.append("support must be fixed before the first segment")
        if any(
            isinstance(n, ast.Subscript)
            and not isinstance(n.ctx, ast.Load)
            and ast.unparse(n.value) in {"req", "plan"}
            or isinstance(n, ast.Call)
            and ast.unparse(n.func) in {"req.update", "plan.update"}
            for n in nodes
        ):
            errors.append("request or plan mutated")
    elif assignments:
        errors.append("support reassigned")
    for target, expected in targets.items():
        callee = "dict" if batch else target
        calls = [n for n in nodes if isinstance(n, ast.Call) and ast.unparse(n.func) == callee]
        if batch:
            calls = [
                n.value
                for n in nodes
                if isinstance(n, ast.Assign) and ast.unparse(n.targets[0]) == target and n.value in calls
            ]
        if len(calls) != 1 or [ast.unparse(k.value) for k in calls[0].keywords if k.arg == "support"] != [expected]:
            errors.append(f"unexpected support selection at {target}")
    return errors


class FixedVariant(unittest.TestCase):
    def test_forwarding(self):
        for path, name, calls in (
            ("runner/batch.py", "segments", {"req": "support", "row": "support"}),
            ("runner/segment.py", "main", {"run_batch": "request['support']"}),
            ("cockpit/station.py", "run_batch", {"Station": "support"}),
            ("cockpit/station.py", "Station.__init__", {"Sim": "support"}),
            (
                "evaluation/prepare.py",
                "prepare",
                dict.fromkeys(("grade.plan", "grade.register", "grade.build_reference"), "support"),
            ),
            ("evaluation/grade.py", "build_reference", {"Sim": "support"}),
        ):
            with self.subTest(path=path, name=name):
                fn = function(path, name)
                batch = name == "segments"
                self.assertEqual(wiring_errors(fn, calls, batch=batch), [])
                for node in ast.walk(fn):
                    if isinstance(node, ast.keyword) and node.arg == "support":
                        original = node.value
                        node.value = ast.parse("bool(faults) or truth['abnormal']", mode="eval").body
                        self.assertTrue(wiring_errors(fn, calls, batch=batch))
                        node.value = original
                fn.body.append(ast.parse("support = bool(faults)").body[0])
                self.assertTrue(wiring_errors(fn, calls, batch=batch))

    def test_reference_binding(self):
        for path, name, required in (
            ("runner/batch.py", "prepare", {"check_support(plan, args.support, record)", "record['reference_digest']"}),
            ("evaluation/prepare.py", "prepare", {"reference_digest=digest"}),
            (
                "evaluation/grade.py",
                "strict_physics",
                {"physbench.Reference.load(reference, want)", "reg.get('reference_digest')"},
            ),
            ("evaluation/grade.py", "build_reference", {"support_audit.model_errors(sim.model, support)"}),
        ):
            with self.subTest(name=name):
                nodes = list(ast.walk(function(path, name)))
                found = {ast.unparse(n) for n in nodes if isinstance(n, (ast.Call, ast.keyword, ast.Subscript))}
                self.assertFalse(required - found, required - found)
                if path == "runner/batch.py":
                    self.assertEqual(
                        [
                            ast.unparse(n.args[1])
                            for n in nodes
                            if isinstance(n, ast.Call) and ast.unparse(n.func) == "check_reference"
                        ],
                        ["record['reference_digest']"],
                    )


if __name__ == "__main__":
    unittest.main()
