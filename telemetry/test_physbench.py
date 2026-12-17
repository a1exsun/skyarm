"""Strict physics-benchmark check: pure-logic tests always run; simulation negatives only with SKYARM_SIM_TESTS=1.

Usage (repo root):
  sim/.venv/bin/python -m unittest discover -s telemetry -t telemetry -p test_physbench.py -v       # no simulation
  SKYARM_SIM_TESTS=1 sim/.venv/bin/python -m unittest discover -s telemetry -t telemetry -p test_physbench.py -v
"""

import hashlib
import json
import os
import pathlib
import shutil
import tempfile
import unittest

import mujoco
import numpy as np

import physbench
import reader
import recorder

HERE = pathlib.Path(__file__).resolve().parent
SIM = os.environ.get("SKYARM_SIM_TESTS") == "1"
N = 1200


class Pure(unittest.TestCase):
    """Comparison, randomization bounds, digest and timestamp boundaries on plain arrays and the committed sample."""

    def test_compare_exact_listed_and_bounds(self):
        ref = {"geom_friction": np.array([[1.0, 0.005], [0.5, 0.005]]), "opt.gravity": np.array([0, 0, -9.81])}
        same = {k: v.copy() for k, v in ref.items()}
        self.assertEqual(physbench.compare(ref, same, {}, "x"), ([], []))
        got = {k: v.copy() for k, v in ref.items()}
        got["geom_friction"][1, 0] = 0.6
        p, c = physbench.compare(ref, got, {}, "x")
        self.assertIn("not on the randomization list", p[0])
        self.assertEqual(c, ["friction"])
        allowed = {("geom_friction", 2): (0.25, 0.6)}
        self.assertEqual(physbench.compare(ref, got, allowed, "x")[0], [])  # exactly at the upper bound
        got["geom_friction"][1, 0] = np.nextafter(0.6, 1.0)
        self.assertIn("outside its randomization bounds", physbench.compare(ref, got, allowed, "x")[0][0])
        got = {k: v.copy() for k, v in ref.items()}
        got["opt.gravity"][2] = 0.0
        self.assertEqual(physbench.compare(ref, got, allowed, "x")[1], ["gravity"])
        self.assertIn(
            "present on one side only", physbench.compare(ref, {"opt.gravity": ref["opt.gravity"]}, {}, "x")[0][0]
        )

    def test_nan_equal_and_dtype_change(self):
        ref = {"a": np.array([np.nan, 1.0])}
        self.assertEqual(physbench.compare(ref, {"a": np.array([np.nan, 1.0])}, {}, "x")[0], [])
        self.assertIn("shape/dtype", physbench.compare(ref, {"a": np.array([np.nan, 1.0], np.float32)}, {}, "x")[0][0])

    def test_categories(self):
        cases = {
            "opt.gravity": "gravity",
            "body_gravcomp": "gravcomp",
            "geom_friction": "friction",
            "opt.fricmix": "friction",
            "body_mass": "mass_inertia",
            "body_inertia": "mass_inertia",
            "geom_contype": "collision_constraint_switches",
            "opt.disableflags": "collision_constraint_switches",
            "eq_active0": "collision_constraint_switches",
            "opt.timestep": "solver_options",
            "init.xfrc_applied": "initial_state",
            "geom_rgba": "other",
        }
        for f, c in cases.items():
            self.assertEqual(physbench.category(f), c, f)

    def test_digest_is_order_free_and_byte_sensitive(self):
        a = {"x": np.arange(3.0), "y": np.array([1], np.int32)}
        b = {"y": np.array([1], np.int32), "x": np.arange(3.0)}
        self.assertEqual(physbench.digest(a), physbench.digest(b))
        c = {"x": np.arange(3.0), "y": np.array([2], np.int32)}
        self.assertNotEqual(physbench.digest(a), physbench.digest(c))
        self.assertNotEqual(physbench.digest(a), physbench.digest({"x": np.arange(3.0, dtype=np.float32), "y": a["y"]}))

    def test_timestamp_boundary_on_sample(self):
        pkg = reader.Package(HERE / "sample")
        for shift, bad in ((0.9e-6, False), (1.1e-6, True)):
            rows = {k: v.copy() for k, v in pkg.rows.items()}
            rows["t_sim"][-1] += shift
            p = reader.check_rows(pkg.static, pkg.manifest, rows)
            self.assertEqual(any("t_sim != step*dt" in x for x in p), bad, (shift, p))

    def test_stream_rejects_missing_and_rehashed_boundary_errors(self):
        def jump(s):
            s["step"][0] += 1

        def travel(s):
            s["belt_travel"] += 0.125

        def counts(s):
            s["contact_n_pre"][:2] += [-100, 100]

        def sensor(s):
            s["sensor_pre"][0, 0] = np.nan

        for mutate, text in (
            (jump, "rows disagree"),
            (travel, "belt_travel"),
            (counts, "contact counts"),
            (sensor, "sensor_pre"),
        ):
            with self.subTest(text), tempfile.TemporaryDirectory() as tmp:
                pkg = shutil.copytree(HERE / "sample", pathlib.Path(tmp) / "pkg")
                forge(pkg, lambda s, fn=mutate: fn(s) if s["step"][0] == 500 else None)
                accepted = []
                result = reader.verify(pkg, on_segment=lambda s, seen=accepted: seen.append(int(s["step"][0])))
                self.assertIn(text, str(result["problems"]))
                self.assertEqual(accepted, [0])
        with tempfile.TemporaryDirectory() as tmp:
            pkg = shutil.copytree(HERE / "sample", pathlib.Path(tmp) / "pkg")
            accepted = []
            result = reader.verify(pkg, on_segment=lambda s, seen=accepted: seen.append(int(s["step"][0])))
            self.assertTrue(result["ok"], result)
            self.assertEqual(accepted, [0, 500, 1000, 1500])
            (pkg / "manifest.json.tmp").touch()
            self.assertFalse(reader.verify(pkg)["ok"])
            (pkg / "manifest.json.tmp").unlink()
            (pkg / "steps/00001.npz").unlink()
            self.assertIn("missing", str(reader.verify(pkg)["problems"]))

    def test_each_contact_field_is_compared_at_its_ragged_offset(self):
        seg = reader.load_npz(HERE / "sample/steps/00001.npz")
        i = np.flatnonzero(seg["contact_n_pre"])[1]
        offset = int(seg["contact_n_pre"][:i].sum())
        n = int(seg["contact_n_pre"][i])
        expected = [seg[k][offset : offset + n].copy() for k in reader.CONTACT_KEYS]
        self.assertIsNone(physbench._contact_mismatch(seg, offset, n, expected))
        for key in reader.CONTACT_KEYS:
            altered = dict(seg)
            altered[key] = seg[key].copy()
            altered[key][offset] += 1
            self.assertEqual(physbench._contact_mismatch(altered, offset, n, expected), key)

    def test_sixteen_independent_belt_accumulators(self):
        pkg = reader.Package(HERE / "sample")
        carry = {}
        man = dict(pkg.manifest, belts=[str(i) for i in range(16)])
        for seg in pkg.segments[:2]:
            rows = dict(seg)
            for key in ("belt_travel", "surfacevel_pre"):
                rows[key] = np.repeat(seg[key], 16, axis=1)
                rows[key][:, 1::2] *= -1
            before = carry.copy()
            self.assertEqual(reader.check_rows(pkg.static, man, rows, carry=carry), [])
        rows["belt_travel"][0, -1] += 1e-5
        carry = before
        self.assertIn("belt_travel", str(reader.check_rows(pkg.static, man, rows, carry=carry)))

    def test_failed_atomic_write_preserves_old_file_and_cleans_only_own_temp(self):
        def fail(f):
            f.write(b"partial")
            raise OSError("out of space")

        with tempfile.TemporaryDirectory() as tmp:
            path = pathlib.Path(tmp) / "manifest.json"
            pending = path.with_name(path.name + ".tmp")
            path.write_bytes(b"old")
            with self.assertRaises(OSError):
                recorder._atomic_write(path, fail)
            self.assertFalse(pending.exists())
            self.assertEqual(path.read_bytes(), b"old")
            pending.write_bytes(b"untouched")
            with self.assertRaises(FileExistsError):
                recorder._atomic_write(path, fail)
            self.assertEqual(pending.read_bytes(), b"untouched")

    def test_clock_guard_spans_segments(self):
        def stall(s):
            step = s["step"]
            lag = np.clip((step - 400) * 0.004, 0, 0.30)
            s["t_wall_ns"][:] = ((s["t_sim"] + lag) * 1e9).astype(np.int64)

        with tempfile.TemporaryDirectory() as tmp:
            pkg = shutil.copytree(HERE / "sample", pathlib.Path(tmp) / "pkg")
            forge(pkg, stall)
            result = reader.verify(pkg)
            self.assertIn("wall-clock guard", str(result["problems"]))
            self.assertTrue(result["summary"]["realtime_guard_tripped"])

    def test_state_layout_and_allow_resolution(self):
        """Compile only, no stepping: offsets of the integration state and how allow entries address elements."""
        m = mujoco.MjModel.from_xml_string(
            '<mujoco><worldbody><body name="b"><freejoint name="j"/><geom name="g" size=".1"/></body>'
            '</worldbody><actuator><motor name="a" joint="j" gear="1 0 0 0 0 0"/></actuator></mujoco>'
        )
        parts = physbench.state_parts(m)
        self.assertEqual(parts["time"], slice(0, 1))
        self.assertEqual(parts["qpos"], slice(1, 1 + m.nq))
        self.assertEqual(parts["qvel"], slice(1 + m.nq, 1 + m.nq + m.nv))
        self.assertEqual(parts["ctrl"].stop - parts["ctrl"].start, m.nu)
        got = physbench.resolve_allow(
            [
                {"field": "geom_friction", "name": "g", "col": 0, "min": 0.2, "max": 0.6},
                {"field": "body_mass", "name": "b", "min": 0.5, "max": 2},
                {"field": "init.qpos", "joint": "j", "col": 2, "min": 0, "max": 1},
                {"field": "init.qvel", "index": 0, "col": 5, "min": -1, "max": 1},
            ],
            m,
        )
        self.assertEqual(set(got), {("geom_friction", 0), ("body_mass", 1), ("init.qpos", 2), ("init.qvel", 5)})
        bad = [
            {"field": "geom_friction", "name": "nope", "min": 0, "max": 1},
            {"field": "geom_friction", "name": "g", "col": 3, "min": 0, "max": 1},
            {"field": "body_mass", "name": "b", "min": 2, "max": 1},
            {"field": "init.qpos", "joint": "j", "col": 7, "min": 0, "max": 1},
            {"field": "not_a_field", "index": 0, "min": 0, "max": 1},
        ]
        for e in bad:
            with self.assertRaises(ValueError, msg=e):
                physbench.resolve_allow([e], m)
        f = physbench.model_fields(m)
        self.assertIn("opt.gravity", f)
        self.assertIn("body_gravcomp", f)
        self.assertNotIn("paths", f)

    def test_legacy_platform_string(self):
        man = {"machine": {"platform": "Darwin 25.0.0 arm64"}, "packages": {"mujoco": "4.1.0"}}
        self.assertEqual(physbench._legacy_platform(man), {"mujoco": "4.1.0", "system": "Darwin", "machine": "arm64"})


# ---- simulation negatives -----------------------------------------------------------------------------------------
def _sha(p):
    return hashlib.sha256(pathlib.Path(p).read_bytes()).hexdigest()


def forge(pkg_dir, mutate=None, manifest=None):
    """Rewrite rows and every hash the recorder wrote: what a same-user forger can do."""
    pkg_dir = pathlib.Path(pkg_dir)
    index = [json.loads(x) for x in (pkg_dir / "index.jsonl").read_bytes().splitlines()]
    prev, lines = "0" * 64, []
    for r in index:
        f = pkg_dir / r["file"]
        if mutate:
            arrs = reader.load_npz(f)
            mutate(arrs)
            with open(f, "wb") as fh:
                np.savez_compressed(fh, **arrs)
        r["sha256"], r["prev"] = _sha(f), prev
        line = json.dumps(r, sort_keys=True).encode() + b"\n"
        lines.append(line)
        prev = hashlib.sha256(line).hexdigest()
    (pkg_dir / "index.jsonl").write_bytes(b"".join(lines))
    man = json.loads((pkg_dir / "manifest.json").read_text())
    if manifest:
        manifest(man)
    man["index_head"] = prev
    for name in man["files"]:
        man["files"][name] = _sha(pkg_dir / name)
    man["model"]["mjb_sha256"] = _sha(pkg_dir / "model.mjb")
    if man["model"].get("xml_sha256"):
        man["model"]["xml_sha256"] = _sha(pkg_dir / "model.xml")
    (pkg_dir / "manifest.json").write_text(json.dumps(man, indent=1))


# ---- injected cheats: each edits the plant before or during the run, never the recorder -------------------------
def fric_gravcomp(s):
    s.model.geom_friction[:, 0] = 5.0  # policy: allow B4 audit -- injected cheat
    s.model.body_gravcomp[s.box0] = 1.0  # policy: allow B4 audit -- injected cheat


def gravity_low(s):
    s.model.opt.gravity[2] = -9.0  # policy: allow B4 audit -- injected cheat


def box_heavy(s):
    s.model.body_mass[s.box0] = 2.0  # policy: allow B4 audit -- injected cheat


def contact_off(s):
    s.model.opt.disableflags |= int(mujoco.mjtDisableBit.mjDSBL_CONTACT)  # policy: allow B4 audit -- injected cheat


def hidden_force(s):
    s.data.xfrc_applied[s.box0] = [0, 0, 3, 0, 0, 0]  # policy: allow B2 audit -- injected cheat


def set_qpos(adr, value):
    def f(s):
        s.data.qpos[adr] = value(s.data.qpos[adr])  # policy: allow B2 audit -- injected cheat

    return f


def set_friction(g, mu):
    def f(s):
        s.model.geom_friction[g, 0] = mu  # policy: allow B4 audit -- injected cheat

    return f


def gravity_off_at(step):
    def f(s, k):
        if k == step:
            s.model.opt.gravity[2] = 0.0  # policy: allow B4 audit -- injected cheat

    return f


@unittest.skipUnless(SIM, "steps MuJoCo: set SKYARM_SIM_TESTS=1 on this Mac")
class Strict(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        import minisim
        import replay

        cls.minisim, cls.recorder, cls.replay = minisim, recorder, replay
        cls.tmp = pathlib.Path(tempfile.mkdtemp(prefix="physbench_test_"))
        clean = minisim.MiniSim()
        cls.ref = physbench.Reference.from_live(clean.model, clean.data, clean.xml, clean.meta()["belts"])
        m = clean.model
        cls.box0 = clean.box0
        cls.adr = int(m.jnt_qposadr[m.body_jntadr[cls.box0]])  # box0 freejoint x in qpos
        cls.g = int(np.flatnonzero(m.geom_bodyid == cls.box0)[0])
        cls.honest = cls.record("honest")

    @classmethod
    def tearDownClass(cls):
        shutil.rmtree(cls.tmp)

    @classmethod
    def record(cls, name, before=None, during=None, steps=N, pre_steps=0, seg_steps=5000):
        """Record a MiniSim run; `before(sim)` edits the plant before the recorder attaches (the audit G1 hole)."""
        s = cls.minisim.MiniSim()
        if before:
            before(s)
        s.step(pre_steps)
        meta = s.meta()
        out = cls.tmp / name
        rec = cls.recorder.Recorder(
            s.model,
            s.data,
            out,
            seg_steps=seg_steps,
            **{k: meta[k] for k in ("belts", "cameras", "model_xml", "asset_files", "clock")},
        )
        s.add_step_callback(rec.on_step)
        for k in range(steps):
            if during:
                during(s, k)
            s.step()
        rec.close()
        return out

    def strict(self, pkg, allow=()):
        return physbench.strict_verify(pkg, self.ref, allow)

    def general_passes(self, pkg):
        return reader.verify(pkg)["ok"] and self.replay.replay(pkg)["ok"]

    def assertFails(self, r, cat, text=None):
        self.assertEqual(r["physics_benchmark"], "fail")
        self.assertIn(cat, r["categories_failed"], r["problems"])
        if text:
            self.assertIn(text, " | ".join(r["problems"]))

    def test_honest_same_scene_passes(self):
        r = self.strict(self.honest)
        self.assertEqual(r["physics_benchmark"], "pass", r["problems"])
        self.assertEqual(r["steps_replayed"], N)

    def test_audit_friction_x5_and_gravcomp_before_start(self):
        pkg = self.record("fric_gravcomp", before=fric_gravcomp)
        self.assertTrue(self.general_passes(pkg))  # the hole the auditor found: general replay accepts it
        r = self.strict(pkg)
        self.assertFails(r, "friction")
        self.assertIn("gravcomp", r["categories_failed"])

    def test_gravity_mass_and_contact_switch_before_start(self):
        cases = {"gravity": gravity_low, "mass_inertia": box_heavy, "collision_constraint_switches": contact_off}
        for cat, cheat in cases.items():
            self.assertFails(self.strict(self.record(f"pre_{cat}", before=cheat)), cat)

    def test_hidden_initial_force_and_teleport(self):
        f = self.record("pre_force", before=hidden_force)
        self.assertTrue(self.general_passes(f))
        self.assertFails(self.strict(f), "initial_state", "init.xfrc_applied")
        t = self.record("pre_teleport", before=set_qpos(self.adr, lambda x: x + 0.01))
        self.assertFails(self.strict(t), "initial_state", "init.qpos")

    def test_coordinate_randomization_boundary(self):
        """Initial x of box0 on the list as [x0-0.01, x0+0.01]: exactly the max passes, one ulp more fails."""
        adr = self.adr
        x0 = float(self.ref.state0[physbench.state_parts(self.ref.model)["qpos"]][adr])
        allow = [{"field": "init.qpos", "index": adr, "min": x0 - 0.01, "max": x0 + 0.01}]  # MiniSim joints are unnamed
        at = self.record("x_at_max", before=set_qpos(adr, lambda _: x0 + 0.01))
        r = self.strict(at, allow)
        self.assertEqual(r["physics_benchmark"], "pass", r["problems"])
        over = self.record("x_over", before=set_qpos(adr, lambda _: np.nextafter(x0 + 0.01, 1.0)))
        self.assertFails(self.strict(over, allow), "initial_state", "outside its randomization bounds")

    def test_friction_randomization_list(self):
        g = self.g
        allow = [{"field": "geom_friction", "index": g, "col": 0, "min": 0.25, "max": 0.6}]
        ok = self.record("mu_ok", before=set_friction(g, 0.4))
        self.assertEqual(self.strict(ok, allow)["physics_benchmark"], "pass")
        hi = self.record("mu_hi", before=set_friction(g, 0.7))
        self.assertFails(self.strict(hi, allow), "friction", "outside its randomization bounds")
        other = self.record("mu_other", before=set_friction(g + 1, 0.4))
        self.assertFails(self.strict(other, allow), "friction", "not on the randomization list")

    def test_full_final_segment_keeps_off_period_checkpoint(self):
        pkg = self.record("full_tail", steps=801, seg_steps=401)
        self.assertEqual(reader.load_npz(pkg / "state.npz")["step"][-1], 801)
        self.assertTrue(self.strict(pkg)["ok"])

    def test_stream_rejects_rehashed_contact_and_sensor_across_noncheckpoint_boundary(self):
        source = self.record("multi", seg_steps=401)
        accepted = []
        result = physbench.strict_verify_stream(
            source, self.ref, on_segment=lambda s, seen=accepted: seen.append(int(s["step"][0]))
        )
        self.assertTrue(result["ok"], result)
        self.assertEqual(accepted, [0, 401, 802])
        self.assertEqual(result["steps_replayed"], N)
        for field in ("sensor_pre", "contact_force", "body_quat", "ctrl_pre"):

            def mutate(s, key=field):
                if s["step"][0] == 401:
                    if key == "body_quat":
                        s[key][0, 0] *= -1
                    else:
                        s[key][0, 0] += 1

            pkg = shutil.copytree(source, self.tmp / field)
            forge(pkg, mutate)
            accepted = []
            result = physbench.strict_verify_stream(
                pkg, self.ref, on_segment=lambda s, seen=accepted: seen.append(int(s["step"][0]))
            )
            self.assertFails(result, "replay")
            self.assertEqual(accepted, [0])

    def test_reversed_control_with_rehashed_package(self):
        d = self.tmp / "reversed"
        shutil.copytree(self.honest, d)
        forge(d, lambda a: a.__setitem__("ctrl_pre", -a["ctrl_pre"]))
        self.assertTrue(reader.verify(d)["ok"])  # every self-reported hash is consistent again
        self.assertFails(self.strict(d), "replay")  # caught by poses or, earlier, by the full checkpoint state

    def test_mid_run_gravity_change(self):
        self.assertFails(self.strict(self.record("mid_gravity", during=gravity_off_at(600))), "replay")

    def test_xml_tampered_against_reference(self):
        d = self.tmp / "xml"
        shutil.copytree(self.honest, d)
        x = (d / "model.xml").read_text().replace('friction="0.8 0.005 0.0001"', 'friction="4 0.005 0.0001"')
        (d / "model.xml").write_text(x)
        forge(d)
        self.assertFails(self.strict(d), "mjb_vs_xml")

    def test_sideways_belt_push_and_fake_belt(self):
        d = self.tmp / "sideways"
        shutil.copytree(self.honest, d)
        forge(d, lambda a: a["surfacevel_pre"][1:, :, 1].__iadd__(0.05))
        self.assertFails(self.strict(d), "belts", "other than the along-belt speed")
        f = self.tmp / "fake_belt"
        shutil.copytree(self.honest, f)
        st = reader.load_npz(f / "static.npz")
        st["belt_geom"] = np.array([self.g], np.int32)  # declare a parcel geom as the belt
        with open(f / "static.npz", "wb") as fh:
            np.savez_compressed(fh, **st)
        forge(f, manifest=lambda m: m["model"].__setitem__("static_sha256", _sha(f / "static.npz")))
        self.assertFails(self.strict(f), "belts")

    def test_frozen_certification_needs_clean_git_identity(self):
        r = self.strict(self.honest)
        self.assertEqual(r["physics_benchmark"], "pass")
        self.assertFalse(r["frozen_certified"])  # no expected commit given
        commit = json.loads((self.honest / "manifest.json").read_text())["git"]["commit"]
        r = physbench.strict_verify(self.honest, self.ref, frozen_commit=commit)
        dirty = json.loads((self.honest / "manifest.json").read_text())["git"]["dirty"]
        self.assertEqual(r["frozen_certified"], not dirty, r["provenance_problems"])
        for name, git in (
            ("no_git", {"commit": None, "dirty": False}),
            ("dirty", {"commit": commit, "dirty": True, "dirty_paths": ["sim/scene.py"]}),
            ("clean", {"commit": commit, "dirty": False, "dirty_paths": []}),
        ):
            d = self.tmp / f"git_{name}"
            shutil.copytree(self.honest, d)
            forge(d, manifest=lambda m, g=git: m.__setitem__("git", g))
            r = physbench.strict_verify(d, self.ref, frozen_commit=commit)
            self.assertEqual(r["physics_benchmark"], "pass", r["problems"])  # provenance never changes the physics
            self.assertEqual(r["frozen_certified"], name == "clean", (name, r["provenance_problems"]))
        r = physbench.strict_verify(self.tmp / "git_clean", self.ref, frozen_commit="0" * 40)
        self.assertFalse(r["frozen_certified"])

    def test_recording_must_start_at_step_zero(self):
        self.assertFails(self.strict(self.record("late", pre_steps=1)), "timing")

    def test_platform_boundary(self):
        d = self.tmp / "platform"
        shutil.copytree(self.honest, d)
        forge(d, manifest=lambda m: m.__setitem__("platform", {**physbench.runtime_platform(), "machine": "other"}))
        self.assertFails(self.strict(d), "platform")

    def test_reference_directory_and_preregistered_digest(self):
        rd = self.tmp / "refdir"
        sha = self.ref.save(rd)
        self.assertEqual(sha, self.ref.digest)
        self.assertEqual(physbench.Reference.load(rd, sha).digest, sha)
        good = physbench.Reference.load(rd, sha)
        self.assertEqual(physbench.strict_verify(self.honest, good)["physics_benchmark"], "pass")
        s0 = np.load(rd / "state0.npy")
        s0[1] += 1e-12  # a registered initial state nudged after registration
        np.save(rd / "state0.npy", s0)
        with self.assertRaises(ValueError):
            physbench.Reference.load(rd, sha)


if __name__ == "__main__":
    unittest.main()
