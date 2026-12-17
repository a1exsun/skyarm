"""Tests that never start a simulation: generator, grading rules on hand-built contact facts (labelled fixtures,
not physics), integrity, clock, provenance, summaries and isolation. Optional regressions read packages recorded
elsewhere (out/audit-g1) without stepping them.

Run (repo root): sim/.venv/bin/python -I -m unittest discover -s evaluation -t evaluation -v
"""

import ast
import json
import os
import pathlib
import shutil
import sys
import tempfile
import unittest

import mujoco
import numpy as np

HERE = pathlib.Path(__file__).resolve().parent
ROOT = HERE.parent
sys.path[:0] = [str(HERE)]
import dataset  # noqa: E402
import grade  # noqa: E402

AUDIT = ROOT / "out" / "audit-g1" / "samples"


class Fixture:
    """Hand-built per-step contact facts for judge(): a grading fixture, not a physical trajectory."""

    def __init__(self, S=1000, dt=0.002):
        self.zones = {
            z: i
            for i, z in enumerate(
                ["conveyor", "floor", "fixture", "parcel", "tool", "finger_link", "arm"]
                + [f"outlet:{k}" for k in "ABCDQ"]
            )
        }
        self.dt, self.S = dt, S
        self.steps = np.arange(S)
        self.W = 10.0
        self.F = np.zeros((S, len(self.zones)))
        self.N = np.zeros((S, len(self.zones)), np.int32)
        self.z = np.full(S, 1.0)

    def t(self, i):
        return float(i * self.dt)

    def put(self, zone, a, b, frac=1.0):
        self.F[a:b, self.zones[zone]] += frac * self.W
        self.N[a:b, self.zones[zone]] += 1

    def facts(self):
        vz = np.concatenate([[0.0], np.diff(self.z) / self.dt])
        pos = np.zeros((self.S, 3))
        pos[:, 2] = self.z
        stop = np.zeros(self.S, bool)
        stop[0] = True
        return {"F": self.F, "N": self.N, "W": self.W, "pos": pos, "vz": vz, "omega": np.zeros(self.S), "stop": stop}

    def judge(self):
        return grade.judge(self, self.facts(), {}, self.S - 1)


def _placed(outlet="D", fall_steps=3, fall_m=0.003):
    """Robot holds the parcel until row 300, short flight, then the outlet carries it to the end."""
    fx = Fixture()
    fx.put("conveyor", 0, 100)
    fx.put("tool", 100, 300, 1.0)
    a = 300 + fall_steps
    fx.z[300:a] = np.linspace(1.0, 1.0 - fall_m, fall_steps)
    fx.z[a:] = 1.0 - fall_m
    fx.put(f"outlet:{outlet}", a, fx.S)
    return fx


class Judge(unittest.TestCase):
    def test_clean_placement(self):
        r = _placed().judge()
        self.assertEqual((r["final_outlet"], r["attribution"]), ("D", "supported"))
        self.assertGreaterEqual(r["stable_s"], 0.5)
        self.assertEqual(r["drops"], [])
        self.assertLessEqual(r["release_gap_m"], grade.RULES["release_gap_m"])

    def test_high_release_fails_without_any_drop_event(self):
        r = _placed(fall_steps=60, fall_m=0.12).judge()  # 120 mm above D, nothing logged
        self.assertEqual(r["final_outlet"], "D")
        self.assertEqual(r["drops"][0]["kind"], "free_fall")
        self.assertGreater(r["release_gap_m"], grade.RULES["release_gap_m"])

    def test_straddle_and_adjacent_wall_are_unattributed(self):
        fx = _placed()
        fx.put("outlet:C", 400, 450, 0.2)  # brushes C's wall at 20 % of its weight after release
        r = fx.judge()
        self.assertIsNone(r["final_outlet"])
        self.assertEqual(r["attribution"], "unattributed_straddle:C+D")

    def test_wrong_entry_then_recovered_is_recorded(self):
        fx = Fixture()
        fx.put("tool", 0, 100)
        fx.put("outlet:A", 103, 300)  # released into A for 0.4 s
        fx.put("tool", 300, 500)  # picked back up
        fx.put("outlet:D", 503, fx.S)
        r = fx.judge()
        self.assertEqual(r["final_outlet"], "D")
        self.assertIn("A", [e["outlet"] for e in r["entries"]])
        self.assertEqual(r["grasps"], 2)

    def test_brush_while_held_is_not_an_entry(self):
        fx = _placed()
        fx.put("outlet:C", 200, 230, 0.2)  # touched C while still carried
        r = fx.judge()
        self.assertNotIn("C", [e["outlet"] for e in r["entries"]])
        self.assertIn("C", [b["outlet"] for b in r["brushes"]])

    def test_floor_is_a_drop_and_not_an_outlet(self):
        fx = Fixture()
        fx.put("tool", 0, 300)
        fx.put("floor", 400, fx.S)
        fx.z[300:400] = np.linspace(1.0, 0.0, 100)
        fx.z[400:] = 0.0
        r = fx.judge()
        self.assertEqual(r["drops"][0]["kind"], "floor")
        self.assertIsNone(r["final_outlet"])

    def test_still_held_at_the_end(self):
        fx = Fixture()
        fx.put("tool", 0, fx.S)
        self.assertEqual(fx.judge()["attribution"], "still_held")

    def test_short_stable_window_is_reported(self):
        fx = _placed()
        fx.z[450:] -= np.linspace(0, 0.5, fx.S - 450)  # keeps sinking 0.3 s after landing
        r = fx.judge()
        self.assertLess(r["stable_s"], grade.RULES["stable_s"])


class Collisions(unittest.TestCase):
    def test_classes(self):
        ph = object.__new__(grade.Physics)
        ph.zones = Fixture().zones
        names = ["left/forearm", "right/forearm", "belt_z3", "p00_aaaaaa", "right_finger_a_link", "left_cup0_rim0"]
        z = ["arm", "arm", "conveyor", "parcel", "finger_link", "tool"]
        ph.gname, ph.gzone = names, np.array([ph.zones[x] for x in z])
        ph.gside = np.array([1, 2, 0, 0, 2, 1])
        ph.c_geom = np.array([[0, 1], [0, 2], [4, 3], [5, 3], [1, 3]])
        ph.c_fn = np.array([5.0, 9.0, 1.0, 20.0, 3.0])
        ph.c_row = np.array([1, 2, 3, 4, 5])
        ph.steps, ph.dt = np.arange(10), 0.002
        c = ph.collisions(set())
        self.assertTrue(c["arm_arm"]["dangerous"] and c["arm_env"]["dangerous"])
        self.assertFalse(c["finger_link_parcel"]["dangerous"] or c["arm_parcel"]["dangerous"])
        self.assertNotIn("tool", json.dumps(sorted(c)))  # cup on parcel is the job, not a collision


class Clock(unittest.TestCase):
    def rows(self, wall_s):
        n = len(wall_s)
        return {"t_sim": np.arange(n) * 0.002, "t_wall_ns": (np.asarray(wall_s) * 1e9).astype(np.int64)}

    def test_real_time(self):
        w = np.arange(5000) * 0.002
        self.assertTrue(grade.raw_clock(self.rows(w))["realtime_ok"])

    def test_ahead_then_stall_100s(self):
        """Runs 30x faster than the wall, then the wall stops 100 s: the one-sided lag guard sees nothing."""
        w = np.arange(300000) * 0.002 / 30  # 600 s of sim in 20 s of wall
        w[150000:] += 100.0
        r = self.rows(w)
        self.assertFalse(grade.reader.realtime_guard(r)[1])
        c = grade.raw_clock(r)
        self.assertFalse(c["realtime_ok"])
        self.assertGreater(c["wall_gap_max_s"], 99)


class Integrity(unittest.TestCase):
    def setUp(self):
        self.tmp = pathlib.Path(tempfile.mkdtemp(dir=HERE / "out" if (HERE / "out").exists() else None))

    def tearDown(self):
        shutil.rmtree(self.tmp, ignore_errors=True)

    def test_ops_chain_detects_edits(self):
        p = self.tmp / "ops.jsonl"
        prev, lines = "0" * 64, []
        for k in ("session", "decode", "end"):
            raw = json.dumps({"kind": k, "prev": prev}).encode() + b"\n"
            lines.append(raw)
            prev = grade.sha256_bytes(raw)
        p.write_bytes(b"".join(lines))
        self.assertEqual(grade.read_ops(p)[1], [])
        p.write_bytes(lines[0] + lines[2])  # decode line removed
        self.assertTrue(grade.read_ops(p)[1])

    def test_summary_refuses_mixed_and_debug_sources(self):
        def rep(track, n=18):
            f = self.tmp / f"{track}_{n}.json"
            counts = {"normal_success": n, "abnormal_quarantined": 10, "misdelivery": 0, "dangerous_collision_steps": 0}
            f.write_text(json.dumps({"track": track, "split": "dev", "valid": True, "counts": counts,
                                     "denominators": {"total": 30}}))  # fmt: skip
            return f

        self.assertEqual(grade.summarize([rep("script")])["denominator"], 30)
        with self.assertRaisesRegex(ValueError, "mixed sources"):
            grade.summarize([rep("script"), rep("oracle_truth")])
        with self.assertRaisesRegex(ValueError, "never enters a score summary"):
            grade.summarize([rep("oracle_truth")])
        with self.assertRaisesRegex(ValueError, "mixed sources"):
            grade.summarize([rep("skydive"), rep("script")])

    def test_provenance_never_claims_skydive_without_evidence(self):
        self.assertIn("不得称为 Skydive", grade.provenance_text({"source": "skydive"}))
        t = grade.provenance_text({"source": "skydive", "provenance_sha256": "ab"})
        self.assertIn("未做系统级来源验证", t)
        self.assertNotIn("已证明", t)
        self.assertIn("不是任何策略", grade.provenance_text({"source": "oracle_truth"}))

    def test_unreadable_batch_keeps_the_denominator(self):
        dev = self.tmp / "dev"
        t = dataset.build(dataset.DEV_SEED, dev, "dev", "x")
        b = self.tmp / "batch"
        (b / "telemetry").mkdir(parents=True)  # no manifest, no events, no ops
        r = grade.grade(b, dev / "truth" / "truth.json", self.tmp / "reg")
        self.assertFalse(r["valid"])
        self.assertEqual(r["gate"]["normal"], f"0/{t['n_normal']}")
        self.assertEqual(r["denominators"]["total"], 30)
        self.assertTrue(any("not pre-registered" in p for p in r["problems"]))

    def test_register_binds_truth_and_rules(self):
        dev = self.tmp / "dev"
        dataset.build(dataset.DEV_SEED, dev, "dev", "x")
        h, path = grade.register(dev / "truth" / "truth.json", "oracle_truth", "continuous", self.tmp / "reg")
        rec = json.loads(path.read_text())
        self.assertEqual(grade.sha256_bytes(path.read_bytes()), h)
        self.assertEqual(rec["truth_sha256"], grade.sha256_bytes((dev / "truth" / "truth.json").read_bytes()))
        with self.assertRaises(ValueError):
            grade.register(dev / "truth" / "truth.json", "anonymous", "continuous", self.tmp / "reg")


class PlantRules(unittest.TestCase):
    """Model edits replay cannot see: compiled from XML only, never stepped."""

    XML = """<mujoco><option timestep="0.002" fricmix="min" gravity="{g}"/><worldbody>
      <body name="p00_aaaaaa" gravcomp="{gc}"><freejoint/><geom name="p00_aaaaaa" type="box" size=".1 .1 .1"
      friction="{mu} 0.005 0.0001" mass="1"/></body><body name="b"><freejoint/><geom size=".05"/></body>
      </worldbody>{eq}</mujoco>"""

    class Pkg:
        segments = [{"contact_geom": np.zeros((0, 2), np.int32), "contact_friction": np.zeros((0, 5))}]

    def check(self, g="0 0 -9.81", gc=0, mu=0.4, eq=""):
        m = mujoco.MjModel.from_xml_string(self.XML.format(g=g, gc=gc, mu=mu, eq=eq))
        truth = {"items": [{"name": "p00_aaaaaa", "friction": 0.4}]}
        return grade.plant_rules(m, self.Pkg(), truth, {"p00_aaaaaa"})

    def test_clean(self):
        self.assertEqual(self.check(), [])

    def test_each_cheat_is_reported(self):
        self.assertTrue(self.check(g="0 0 -5"))
        self.assertTrue(self.check(gc=1))
        self.assertTrue(self.check(mu=5.0))
        eq = '<equality><connect body1="p00_aaaaaa" body2="b" anchor="0 0 0"/></equality>'
        self.assertTrue(any("CONNECT" in x for x in self.check(eq=eq)))


class Dataset(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.tmp = pathlib.Path(tempfile.mkdtemp())
        cls.t = dataset.build(dataset.DEV_SEED, cls.tmp / "a", "dev", "s")
        dataset.build(dataset.DEV_SEED, cls.tmp / "b", "dev", "s")

    @classmethod
    def tearDownClass(cls):
        shutil.rmtree(cls.tmp, ignore_errors=True)

    def test_reproducible(self):
        for f in ("station/station_input.json", "routes.json", "truth/truth.json"):
            self.assertEqual((self.tmp / "a" / f).read_bytes(), (self.tmp / "b" / f).read_bytes(), f)

    def test_composition(self):
        items = self.t["items"]
        self.assertEqual((self.t["n_normal"], self.t["n_abnormal"]), (20, 10))
        self.assertEqual(sorted(i["expected"] for i in items if i["category"] == "normal"), sorted("ABCD" * 5))
        self.assertTrue(all(i["expected"] == "Q" for i in items if i["category"] == "abnormal"))
        self.assertEqual({i["kind"] for i in items if i["category"] == "abnormal"}, set(dataset.ABNORMAL))
        faces = {lab["face"] for i in items for lab in i["labels"]}
        self.assertTrue({"-z", "+z"} <= faces and faces & {"+x", "-x", "+y", "-y"})
        self.assertTrue(any(lab and max(map(abs, lab)) > 0.005 for lab in self._offsets()))
        self.assertTrue(all(r["causes"] for r in self.t["rejected_draws"]))

    def _offsets(self):
        inp = json.loads((self.tmp / "a" / "station" / "station_input.json").read_text())
        return [lab["offset"] for p in inp["parcels"] for lab in p["labels"]]

    def test_duplicate_is_adjacent_and_routes_are_independent_truth(self):
        items = self.t["items"]
        dup = next(i for i in items if i["kind"] == "duplicate_id")
        src = items[dup["duplicate_of_seq"]]
        self.assertEqual(dup["seq"], src["seq"] + 1)
        self.assertEqual(dup["labels"][0]["text"], src["labels"][0]["text"])
        routes = json.loads((self.tmp / "a" / "routes.json").read_text())
        unk = next(i for i in items if i["kind"] == "unknown_route")
        self.assertNotIn(unk["labels"][0]["text"], routes)
        self.assertGreater(len(routes), 30)  # decoys

    def test_station_input_carries_no_truth(self):
        raw = (self.tmp / "a" / "station" / "station_input.json").read_text()
        for word in ("expected", "category", "kind", "fault", "normal", "abnormal", "SA", "LEGACY", "duplicate"):
            self.assertNotIn(word, raw)
        names = [p.name for p in (self.tmp / "a" / "station" / "labels").iterdir()]
        self.assertTrue(all(len(n) == 20 for n in names))  # 16 hex + .png, nothing derived from the number

    def test_unseen_ledger(self):
        led = self.tmp / "ledger.jsonl"
        seed = os.urandom(32)
        dataset.unseen(seed, "c0ffee", led, self.tmp / "u1")
        with self.assertRaisesRegex(ValueError, "already registered"):
            dataset.unseen(os.urandom(32), "c0ffee", led, self.tmp / "u2")
        with self.assertRaises(ValueError):
            dataset.unseen(b"short", "other", led, self.tmp / "u3")
        text = led.read_text() + "".join(p.read_text() for p in (self.tmp / "u1").rglob("*.json"))
        self.assertNotIn(seed.hex(), text)
        self.assertIn(grade.sha256_bytes(b"c0ffee" + seed), led.read_text())


class Isolation(unittest.TestCase):
    def imports(self, f):
        tree = ast.parse((HERE / f).read_text())
        out = set()
        for n in ast.walk(tree):
            if isinstance(n, ast.Import):
                out |= {a.name for a in n.names}
            elif isinstance(n, ast.ImportFrom):
                out |= {f"{n.module}.{a.name}" for a in n.names} | {n.module}
        return out

    def test_truth_is_not_the_controller_lookup(self):
        for f in ("grade.py", "dataset.py"):
            im = self.imports(f)
            self.assertFalse({x for x in im if "router" in x or x.startswith("cockpit")}, f)


@unittest.skipUnless((AUDIT / "highrelease" / "telemetry").exists(), "out/audit-g1 samples not on this machine")
class AuditSamples(unittest.TestCase):
    """Packages recorded by the G1 reviewer at 0012087. Read and analysed only; nothing is stepped or rendered."""

    def judge(self, name):
        pkg = grade.reader.Package(AUDIT / name / "telemetry")
        m = mujoco.MjModel.from_binary_path(str(AUDIT / name / "telemetry" / "model.mjb"))
        self.assertFalse(any(e["kind"] == "drop" for e in pkg.events), "sample must have no drop log")
        ph = grade.Physics(pkg, m)
        f = ph.parcel("p")
        ph.resolve({"p": f})
        return grade.judge(ph, f, {}, ph.S - 1)

    def test_high_release_into_d_without_drop_log(self):
        r = self.judge("highrelease")
        self.assertTrue(r["drops"] or r["release_gap_m"] > grade.RULES["release_gap_m"])

    def test_crossbin_wall_hit(self):
        r = self.judge("crossbin")
        self.assertIsNone(r["final_outlet"])
        self.assertIn("C", r["attribution"])


if __name__ == "__main__":
    unittest.main()
