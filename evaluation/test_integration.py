"""Cockpit integration: the real station (cockpit/station.py run_batch, sim, telemetry) runs a small dev-set batch,
the cockpit's own programmatic operator (cockpit/baseline.py, a separate process that sees only the HTTP page)
drives it, and grade.py scores the batch in this process from files alone.

Starts physics and rendering, so it only runs where simulation is allowed:
  SKYARM_RUN_SIM=1 <python> -I -m unittest discover -s evaluation -t evaluation -p "test_integration.py" -v
<python> is sim/.venv/bin/python on macOS.
"""

import json
import os
import pathlib
import shutil
import subprocess
import sys
import tempfile
import unittest

HERE = pathlib.Path(__file__).resolve().parent
ROOT = HERE.parent
RUN = os.environ.get("SKYARM_RUN_SIM") == "1"


@unittest.skipUnless(RUN, "starts the simulation: set SKYARM_RUN_SIM=1 on a machine where that is allowed")
class Cockpit(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        sys.path[:0] = [str(ROOT), str(ROOT / "cockpit"), str(ROOT / "sim"), str(ROOT / "telemetry"), str(HERE)]
        import dataset
        import faults
        import grade

        from cockpit import station  # the root station.py is the old MVP

        cls.grade, cls.station, cls.dataset, cls.faults = grade, station, dataset, faults
        cls.tmp = pathlib.Path(tempfile.mkdtemp(dir=HERE / "out" if (HERE / "out").exists() else None))
        cls.dev = cls.tmp / "dev"
        cls.truth = dataset.build(dataset.DEV_SEED, cls.dev, "dev", dataset.sha256_bytes(dataset.DEV_SEED))
        cls.truth_path = cls.dev / "truth" / "truth.json"
        cls.routes = json.loads((cls.dev / "routes.json").read_text())

    @classmethod
    def tearDownClass(cls):
        if os.environ.get("SKYARM_KEEP") != "1":
            shutil.rmtree(cls.tmp, ignore_errors=True)

    def run_batch(self, name, items, mode, source="script", hook=False):
        """One batch with cockpit/baseline.py as operator. Only names, routes and seed hash reach the station."""
        ref = self.tmp / "refs" / name
        digest = self.grade.build_reference(self.dev / "station", [i["name"] for i in items], ref)
        reg_sha, _ = self.grade.register(
            self.truth_path, source, "continuous", self.tmp / "reg", batch_id=name, reference_digest=digest
        )
        parcels = self.dataset.to_parcels(self.dev / "station", names=[i["name"] for i in items])
        sim_hook = []

        def plant_hook(sim):
            if not sim_hook:
                sim_hook.append(self.faults.FaultHook(sim, {i["name"]: i["fault"] for i in items if "fault" in i}))
            sim_hook[0](sim)

        procs = []

        def on_ready(url):
            cmd = [sys.executable, str(ROOT / "cockpit" / "baseline.py"), url, "--items", str(len(items))]
            procs.append(subprocess.Popen([*cmd, "--mode", mode], cwd=ROOT))

        out = self.tmp / name
        self.station.run_batch(
            parcels,
            self.routes,
            out,
            source=source,
            seed_sha256=self.truth["seed_sha256"],
            register_sha256=reg_sha,
            plant_hook=plant_hook if hook else None,
            on_ready=on_ready,
            idle_end_s=30.0,
            batch_timeout=85 * len(items),
            port=0,
        )
        for p in procs:
            self.assertEqual(p.wait(timeout=60), 0)
        report = self.grade.grade(out, self.truth_path, self.tmp / "reg", partial=True, reference=ref)
        (self.tmp / f"{name}.json").write_text(json.dumps(report, indent=1, default=float))
        self.assertEqual(report["problems"], [])
        self.assertEqual(report["physics_benchmark"]["physics_benchmark"], "pass")
        self.assertEqual(report["counts"]["frames_verified"], report["counts"]["frames"])
        return out, report

    def pick(self, pred, n):
        return [i for i in self.truth["items"] if pred(i)][:n]

    def test_route_mode_is_graded_from_physics(self):
        items = self.pick(lambda i: i["category"] == "normal" and i["labels"][0]["face"] == "-z", 2)
        items += self.pick(lambda i: i["kind"] == "no_label", 1)
        out, r = self.run_batch("route", items, "route")
        self.assertEqual(r["problems"], [], r["problems"])  # registered, terminated, consistent, real time
        self.assertGreater(r["counts"]["frames_verified"], 0)  # cockpit frames re-render and re-decode
        self.assertEqual(r["counts"]["frames_verified"], r["counts"]["frames"])
        for it in r["items"]:
            if it["name"] in {i["name"] for i in items}:
                self.assertIn("attribution", it)  # every outcome comes from contact support, not from a command
        if not r["clock"]["realtime_ok"]:
            self.assertNotIn("throughput_per_hour", r)

    def test_fixed_outlet_cannot_pass(self):
        items = self.pick(lambda i: i["category"] == "normal" and i["expected"] != "A", 1)
        items += self.pick(lambda i: i["kind"] == "blank", 1)
        _, r = self.run_batch("fixed_a", items, "fixed:A")
        self.assertTrue(all(i["outcome"] == "fail" for i in r["items"] if i["name"] in {x["name"] for x in items}))
        actual = next(i for i in r["items"] if i["name"] == items[0]["name"])
        self.assertTrue(actual["misdelivery"])
        self.assertFalse(r["gate"]["pass"])

    def test_tampered_copy_is_invalid(self):
        items = self.pick(lambda i: i["category"] == "normal" and i["labels"][0]["face"] == "-z", 1)
        out, _ = self.run_batch("tamper", items, "route")
        bad = self.tmp / "tamper_bad"
        shutil.copytree(out, bad)
        lines = (bad / "ops.jsonl").read_bytes().splitlines(keepends=True)
        self.assertTrue(any(json.loads(x)["kind"] == "decode" for x in lines))
        (bad / "ops.jsonl").write_bytes(b"".join(x for x in lines if json.loads(x)["kind"] != "decode"))
        r = self.grade.grade(
            bad, self.truth_path, self.tmp / "reg", partial=True, reference=self.tmp / "refs" / "tamper"
        )
        self.assertTrue(any("hash chain broken" in x for x in r["problems"]))
        self.assertFalse(r["valid"])
        self.assertEqual(r["counts"]["normal_success"], 0)

    def test_leak_fault_runs_in_the_plant_only(self):
        items = self.pick(lambda i: i["kind"] == "fault_leak", 1)
        _, r = self.run_batch("leak", items, "route", hook=True)
        it = next(i for i in r["items"] if i["name"] == items[0]["name"])
        self.assertTrue(it["drops"], "the leak must make the parcel fall")
        if it.get("final_outlet") not in (None, "Q"):  # a dropped parcel anywhere but Q is a misdelivery
            self.assertTrue(it["misdelivery"])


if __name__ == "__main__":
    unittest.main()
