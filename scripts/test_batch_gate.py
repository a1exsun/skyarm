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
        if any(isinstance(n, ast.keyword) and n.arg == "support" and ast.unparse(n.value) != "support" for n in nodes):
            errors.append("request and summary must preserve the same switch")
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
        variants = {None, "line"} if target in ("grade.build_reference", "grade.register") else {None}
        if len(calls) != len(variants) or any(
            [ast.unparse(k.value) for k in call.keywords if k.arg == "support"] != [expected] for call in calls
        ):
            errors.append(f"unexpected support selection at {target}")
        if len(variants) == 2:
            lines = {next((ast.unparse(k.value) for k in call.keywords if k.arg == "line"), None) for call in calls}
            if lines != variants:
                errors.append(f"continuous and segmented configurations must be separate at {target}")
        if batch and target == "req":
            fields = {k.arg: ast.unparse(k.value) for k in calls[0].keywords} if len(calls) == 1 else {}
            if fn.name == "continuous":
                if any(
                    fields.get(k) != v
                    for k, v in {
                        "seen": "[]",
                        "prior_codes": "[]",
                        "line": "plan['line']",
                        "names": "plan['order']",
                    }.items()
                ):
                    errors.append("continuous request must start fresh in registered order")
            elif fields.get("line") != "None":
                errors.append("segmented request may not claim continuity")
    return errors


class FixedVariant(unittest.TestCase):
    def test_forwarding(self):
        for path, name, calls in (
            ("runner/batch.py", "segments", {"req": "support", "row": "support"}),
            ("runner/batch.py", "continuous", {"req": "support"}),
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
                batch = name in ("segments", "continuous")
                self.assertEqual(wiring_errors(fn, calls, batch=batch), [])
                for node in ast.walk(fn):
                    if (
                        isinstance(node, ast.keyword)
                        and node.arg == "support"
                        and not isinstance(node.value, ast.Constant)
                    ):
                        original = node.value
                        node.value = ast.parse("bool(faults) or truth['abnormal']", mode="eval").body
                        self.assertTrue(wiring_errors(fn, calls, batch=batch))
                        node.value = original
                fn.body.append(ast.parse("support = bool(faults)").body[0])
                self.assertTrue(wiring_errors(fn, calls, batch=batch))

    def test_continuous_request(self):
        fn = function("runner/batch.py", "continuous")
        req = next(n.value for n in fn.body if isinstance(n, ast.Assign) and ast.unparse(n.targets[0]) == "req")
        for key in ("seen", "prior_codes", "line", "names"):
            field = next(k for k in req.keywords if k.arg == key)
            orig = field.value
            field.value = ast.parse("history", mode="eval").body
            self.assertTrue(wiring_errors(fn, {"req": "support"}, batch=True))
            field.value = orig
        for path, name, required in (
            ("runner/segment.py", "main", {"line=request['line']", "len(parcels) == 30", "scene.DT != 0.002"}),
            ("cockpit/station.py", "run_batch", {"line=line"}),
            (
                "cockpit/station.py",
                "Station.__init__",
                {"line_kwargs = {} if line is None else {'line': line}", "**line_kwargs"},
            ),
            ("sim/runtime.py", "Sim.__init__", {"scene.check_line_layout(parcels, line)", "line=line"}),
            (
                "runner/batch.py",
                "continuous",
                {
                    "session['dt'] != 0.002",
                    "session['clock'] != 'continuous'",
                    "session['realtime'] != 1",
                    "session['sim_kwargs'].get('line') != LINE",
                },
            ),
        ):
            found = {
                ast.unparse(n)
                for n in ast.walk(function(path, name))
                if isinstance(n, (ast.keyword, ast.Assign, ast.Compare, ast.Call))
            }
            self.assertFalse(required - found, (path, required - found))

    def test_sealed_ticket_stays_off_disk(self):
        fn = function("runner/batch.py", "sealed_run")

        def ticket_uses(tree):
            uses = []
            for node in ast.walk(tree):
                if isinstance(node, ast.Call) and any(
                    isinstance(n, ast.Name) and n.id == "ticket" for n in ast.walk(node)
                ):
                    uses.append(ast.unparse(node.func))
            return sorted(uses)

        expected = ["continuous", "validate_ticket"]
        self.assertEqual(ticket_uses(fn), expected)
        for leak in ("write(path, ticket)", "print(ticket['faults'])", "json.dumps(ticket)"):
            fn.body.append(ast.parse(leak).body[0])
            self.assertNotEqual(ticket_uses(fn), expected)
            fn.body.pop()

    def test_reference_binding(self):
        for path, name, required in (
            ("runner/batch.py", "prepare", {"check_support(plan, args.support, record)", "record['reference_digest']"}),
            (
                "runner/batch.py",
                "sealed_run",
                {
                    "check_support(plan, args.support, record)",
                    "validate_ticket(plan, ticket, args.freeze)",
                    "continuous(run, plan, args, locked, ticket['faults'], assessor=proc)",
                    "seal_receipt(run, plan)",
                },
            ),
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
                        ["record['reference_digest']"] * (1 if name == "sealed_run" else 2),
                    )


if __name__ == "__main__":
    unittest.main()
