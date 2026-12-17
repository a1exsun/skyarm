"""Static acceptance contracts. Parse only, including the intentional bad samples."""

import ast
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def read(path):
    return (ROOT / path).read_text(encoding="utf-8")


def station_errors(source):
    tree = ast.parse(source)
    methods = {
        fn.name: fn
        for cls in tree.body
        if isinstance(cls, ast.ClassDef) and cls.name == "Station"
        for fn in cls.body
        if isinstance(fn, ast.FunctionDef)
    }
    errors = []
    close = methods["_sk_item_done"]
    # Required guards must precede the only successful close. A later unreachable check does not count.
    if not all(
        isinstance(stmt, ast.If)
        and not stmt.orelse
        and len(stmt.body) == 1
        and ast.unparse(stmt.body[0]).startswith("return (False,")
        for stmt in close.body[:-2]
    ):
        errors.append("unexpected item close path")
    guards = {ast.unparse(stmt.test) for stmt in close.body[:-2] if isinstance(stmt, ast.If)}
    if not {"not self._placed", "not self._stop_armed"} <= guards:
        errors.append("placement and stop clearance must independently block closure")
    if [ast.unparse(n) for n in close.body[-2:]] != ["self._close_item('operator')", "return (True, 'closed')"]:
        errors.append("unexpected operator close")
    expected = """if ok and cmd['skill'] == 'place' and cmd['item_seq'] == self.item_seq:
        self._placed = True"""
    if ast.unparse(ast.parse(expected)) not in [
        ast.unparse(n) for n in ast.walk(methods["_execute"]) if isinstance(n, ast.If)
    ]:
        errors.append("placement must succeed on this item")
    updates = [ast.unparse(n) for n in ast.walk(methods["_items"])]
    for change in ("if not at_stop:\n    self._stop_armed = True", "self._stop_armed = False", "self._placed = False"):
        if change not in updates:
            errors.append("missing clearance edge or per-item latch reset")
    if "picking.confirm_extent(self._gauge, extent)" not in [
        ast.unparse(n) for n in ast.walk(methods["_sk_pick"]) if isinstance(n, ast.Call)
    ]:
        errors.append("pick missing gauge cross-check")
    for key, var in (("receipts", "r"), ("scans", "s")):
        fields = [
            value
            for node in ast.walk(methods["observe"])
            if isinstance(node, ast.Dict)
            for k, value in zip(node.keys, node.values, strict=True)
            if isinstance(k, ast.Constant) and k.value == key
        ]
        if len(fields) != 1 or not isinstance(fields[0], ast.ListComp) or len(fields[0].generators) != 1:
            errors.append(f"unexpected {key} projection")
            continue
        gen = fields[0].generators[0]
        required = set()
        for expr in gen.ifs:
            terms = expr.values if isinstance(expr, ast.BoolOp) and isinstance(expr.op, ast.And) else [expr]
            required.update(ast.unparse(t) for t in terms)
        if (
            ast.unparse(gen.iter) != f"self.{key}"
            or ast.unparse(gen.target) != var
            or ast.unparse(fields[0].elt) != var
            or f"{var}['item_seq'] == self.item_seq" not in required
        ):
            errors.append(f"{key} must belong to the open item")
    pick = {ast.unparse(n) for n in ast.walk(methods["_sk_pick"])}
    for required in (
        "thin = self.support and height < 0.026",
        "not align or yaw_deg != 0 or retry is not None",
        "est, off, yaw = (sens, 0.0, 0.0)",
        "self.cell.suction_pick(est, offset_x=off, yaw=yaw)",
        "self.offset = off",
    ):
        if required not in pick:
            errors.append(f"thin item alignment missing: {required}")
    return errors


def fault_errors(dataset, hook):
    expected = [
        {"kind": "leak", "leak_extra": 400.0, "rise_m": 0.10},
        {"kind": "air_cut", "rise_m": 0.10},
    ]
    actual = [
        ast.literal_eval(n.value)
        for n in ast.walk(ast.parse(dataset))
        if isinstance(n, ast.Assign) and ast.unparse(n.targets[0]) == "it['fault']"
    ]
    errors = [] if actual == expected else ["fault schedule changed"]
    statements = {ast.unparse(n) for n in ast.walk(ast.parse(hook)) if isinstance(n, ast.Assign)}
    for assignment in ("RESTORE_S = 0.5", "sim.leak_extra = f['leak_extra']", "sim.supply = False"):
        if assignment not in statements:
            errors.append(f"missing injection rule: {assignment}")
    return errors


def pressure_errors(source):
    watch = next(n for n in ast.parse(source).body if isinstance(n, ast.ClassDef) and n.name == "VacuumWatch")
    checks = {
        "len(ps) != 4",
        "min(ps) < 44",
        "self.slope < -10",
        "self.slope < -1",
        "self.reason = 'loss'",
        "self.reason = 'decay'",
        "return t - self.stable_since >= 0.3",
        "return self.reason == 'decay' and min(pressures) >= 44 and (min(pressures) + 3 * self.slope > 32.5)",
    }
    return checks - {ast.unparse(n) for n in ast.walk(watch)}


def bearing_errors(source):
    tree = ast.parse(source)
    sample = next(
        fn
        for cls in tree.body
        if isinstance(cls, ast.ClassDef) and cls.name == "Bearing"
        for fn in cls.body
        if isinstance(fn, ast.FunctionDef) and fn.name == "sample"
    )
    checks = {
        "len(loads) != 2",
        "dt != 0.002",
        "loaded = min(loads) >= 0.08 * self.weight and sum(loads) >= 0.65 * self.weight",
        "self.seconds = self.seconds + dt if loaded else 0.0",
        "self.failed |= required and (not loaded)",
        "return not self.failed and self.seconds >= 0.06",
    }
    return checks - {ast.unparse(n) for n in ast.walk(sample)}


def support_errors(source):
    tree = ast.parse(source)
    # Keep the reviewer thresholds independent from plant code and generated manifests.
    frozen = {
        "model": "support_stage/v2",
        "thin_m": 0.026,
        "spread_force_n": 40,
        "spread_tolerance_m": 0.0004,
        "each_mg": 0.08,
        "both_mg": 0.65,
        "preload_s": 0.05,
        "detached_s": 0.5,
        "rise_m": 0.10,
        "lift_m": 0.02,
        "stable_s": 0.5,
        "cut_samples": 5,
        "approach_m_s": 0.05,
    }
    rules = [n.value for n in tree.body if isinstance(n, ast.Assign) and ast.unparse(n.targets[0]) == "RULES"]
    if len(rules) != 1 or not isinstance(rules[0], ast.Dict):
        return ["missing independent support thresholds"]
    constants = {
        k.value: v.value
        for k, v in zip(rules[0].keys, rules[0].values, strict=True)
        if isinstance(k, ast.Constant) and isinstance(v, ast.Constant)
    }
    errors = [f"support threshold changed: {k}" for k, v in frozen.items() if constants.get(k) != v]
    funcs = {n.name: n for n in tree.body if isinstance(n, ast.FunctionDef)}
    for name, critical in {
        "model_errors": (
            "m.body_parentid[slide] != stage",
            "m.geom_bodyid[g] != slide",
            "m.sensor_objid[sensor] != site",
            "m.sensor_objid[s] != j",
            "m.actuator_trnid[a, 0] != j",
            "not np.array_equal(m.jnt_axis[j], axis)",
            "not np.array_equal(m.jnt_range[j], travel)",
        ),
        "loads": ("nz >= 0.95",),
        "evaluate": (
            "load.shape != (count, 2)",
            "pull.shape != (count, 4)",
            "load[~contact].any()",
            "dt != 0.002",
            "not bearing[rise - pre:rise + 1].all()",
            "not bearing[rise:grip + 1].all()",
            "fault.get('leak_extra') != 400.0",
            "outcome.get('final_outlet') != 'Q'",
        ),
    }.items():
        expressions = {
            ast.unparse(n) for n in ast.walk(funcs[name]) if isinstance(n, (ast.Compare, ast.Call, ast.UnaryOp))
        }
        errors.extend(f"support check removed: {expr}" for expr in critical if expr not in expressions)
    return errors


class Contracts(unittest.TestCase):
    def test_pressure_release_limits(self):
        source = ast.unparse(ast.parse(read("sim/interlocks.py")))
        self.assertFalse(pressure_errors(source), pressure_errors(source))
        for before, after in (
            ("min(ps) < 44", "max(ps) < 44"),
            ("self.slope < -10", "self.slope < -100"),
            ("self.stable_since >= 0.3", "self.stable_since >= 0.03"),
            ("self.reason == 'decay'", "self.reason != 'invalid'"),
        ):
            with self.subTest(before=before):
                self.assertIn(before, source)
                self.assertTrue(pressure_errors(source.replace(before, after)))

    def test_dual_bearing_latch(self):
        source = ast.unparse(ast.parse(read("sim/support.py")))
        self.assertFalse(bearing_errors(source), bearing_errors(source))
        for before, after in (
            ("min(loads)", "max(loads)"),
            ("self.seconds >= 0.06", "self.seconds >= 0.002"),
            ("dt != 0.002", "dt != 0.004"),
            ("if loaded else 0.0", "if loaded else self.seconds"),
        ):
            with self.subTest(before=before):
                self.assertIn(before, source)
                self.assertTrue(bearing_errors(source.replace(before, after)))

    def test_support_requires_physical_load(self):
        source = ast.unparse(ast.parse(read("evaluation/support_audit.py")))
        self.assertEqual(support_errors(source), [])
        for before, after in (
            ("support_stage/v2", "support_stage/v1"),
            ("m.body_parentid[slide] != stage", "False"),
            ("m.sensor_objid[s] != j", "False"),
            ("m.sensor_objid[sensor] != site", "False"),
            ("'each_mg': 0.08", "'each_mg': 0.0"),
            ("'both_mg': 0.65", "'both_mg': 0.1"),
            ("'detached_s': 0.5", "'detached_s': 0.0"),
            ("nz >= 0.95", "nz >= -1"),
            ("load[~contact].any()", "False"),
            ("not bearing[rise:grip + 1].all()", "False"),
            ("outcome.get('final_outlet') != 'Q'", "False"),
        ):
            with self.subTest(before=before):
                self.assertIn(before, source)
                self.assertTrue(support_errors(source.replace(before, after)))

    def test_item_boundaries(self):
        source = read("cockpit/station.py")
        self.assertEqual(station_errors(source), [])
        for before, after in (
            ("height < 0.026", "height < 0.020"),
            ("if not align or yaw_deg != 0", "if yaw_deg != 0"),
            ("offset_x=off, yaw=yaw", "offset_x=0.025, yaw=yaw"),
            ("self.offset = off", "self.offset = 0.025"),
            ("if not at_stop:", "if True:"),
            ("self._placed = False", "self._placed = True"),
            ("self._stop_armed = False", "self._stop_armed = True"),
            ("if not self._placed:", "if False:"),
            ("if not self._stop_armed:", "if False:"),
            ('if ok and cmd["skill"] == "place"', 'if cmd["skill"] == "place"'),
            ('if r["item_seq"] == self.item_seq', "if True"),
            ('if s["item_seq"] == self.item_seq', "if True"),
            ('if r["item_seq"] == self.item_seq', 'if r["item_seq"] == self.item_seq or True'),
            ("picking.confirm_extent(self._gauge, extent)", "pass"),
        ):
            with self.subTest(before=before):
                self.assertIn(before, source)
                self.assertTrue(station_errors(source.replace(before, after)))

    def test_fault_parameters(self):
        dataset, hook = read("evaluation/dataset.py"), read("evaluation/faults.py")
        self.assertEqual(fault_errors(dataset, hook), [])
        for before, after in (("400.0", "40.0"), ('"rise_m": 0.10', '"rise_m": 0.15')):
            self.assertTrue(fault_errors(dataset.replace(before, after), hook))
        for before, after in (("RESTORE_S = 0.5", "RESTORE_S = 0.1"), ("sim.supply = False", "sim.supply = True")):
            self.assertTrue(fault_errors(dataset, hook.replace(before, after)))


if __name__ == "__main__":
    unittest.main()
