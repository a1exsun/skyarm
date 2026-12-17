"""Recorder, offline reader and replay tests on a real local MuJoCo scene.

Usage (from the repo root): sim/.venv/bin/python -m unittest discover -s telemetry -t telemetry -v
"""

import json
import pathlib
import shutil
import subprocess
import sys
import tempfile
import unittest
import zipfile

import mujoco
import numpy as np
from PIL import Image

import minisim
import reader
import recorder
import replay

HERE = pathlib.Path(__file__).resolve().parent
N = 1600  # 3.2 s: ramp, steady run, photo-eye stop, step change, stop, reverse


def record(out, steps=N, cls=recorder.Recorder, seg_steps=500, close=True, **kw):
    s = minisim.MiniSim(**kw)
    meta = s.meta()
    rec = cls(
        s.model,
        s.data,
        out,
        belts=meta["belts"],
        cameras=meta["cameras"],
        model_xml=meta["model_xml"],
        asset_files=meta["asset_files"],
        seg_steps=seg_steps,
    )
    s.add_step_callback(rec.on_step)
    s.qlog = [s.data.qpos.copy()]  # independent ground truth from the live run, for the timing tests
    s.add_step_callback(lambda m, d: s.qlog.append(d.qpos.copy()))
    s.add_event_sink(rec.sink)
    s.event("command", arm="left", plan_id="p1", phase_id=0, frame_id=0, data={"skill": "noop"})
    s.step(steps)
    s.event("receipt", arm="left", plan_id="p1", phase_id=0, frame_id=0, data={"ok": True})
    if close:
        rec.close()
    return s, rec


class LiveKinematicsRecorder(recorder.Recorder):
    """Forbidden variant: refreshes kinematics on the live MjData the controller reads."""

    def _kinematics(self, m, d):
        mujoco.mj_kinematics(m, d)
        mujoco.mj_camlight(m, d)
        return d


class LaggingRecorder(recorder.Recorder):
    """Forbidden variant: reads d.xpos right after mj_step, which is one step stale."""

    def _kinematics(self, m, d):
        return d


# four colours, one per quadrant: row 0 is the printed top
QUAD = np.zeros((64, 96, 3), np.uint8)
QUAD[:32, :48], QUAD[:32, 48:], QUAD[32:, :48], QUAD[32:, 48:] = [255, 0, 0], [0, 255, 0], [0, 0, 255], [255, 255, 0]


class Base(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.tmp = pathlib.Path(tempfile.mkdtemp(prefix="telemetry_test_"))
        cls.pkg_dir = cls.tmp / "pkg"
        cls.src = cls.tmp / "src"
        cls.src.mkdir()
        cls.label_png = cls.src / "label.png"
        Image.fromarray(QUAD).save(cls.label_png)
        cls.sim, cls.rec = record(cls.pkg_dir, label_png=str(cls.label_png))
        cls.pkg = reader.Package(cls.pkg_dir)
        cls.qpos = np.array(cls.sim.qlog)  # policy: allow B2 audit -- test-local copy

    @classmethod
    def tearDownClass(cls):
        shutil.rmtree(cls.tmp)

    def copy(self, name):
        dst = self.tmp / name
        shutil.copytree(self.pkg_dir, dst)
        return dst


class RoundTrip(Base):
    def test_verify_and_replay(self):
        v = reader.verify(self.pkg_dir)
        self.assertTrue(v["ok"], v["problems"])
        self.assertEqual(v["summary"]["steps"], N + 1)
        self.assertEqual(v["summary"]["segments"], 4)
        r = replay.replay(self.pkg_dir)
        self.assertTrue(r["ok"], r["problems"])
        self.assertEqual(r["steps_replayed"], N)

    def test_model_loads_back_from_package(self):
        m, problems = replay.load_model(self.pkg)
        self.assertEqual(problems, [])
        self.assertEqual((m.nbody, m.ncam, m.nq), (self.sim.model.nbody, self.sim.model.ncam, self.sim.model.nq))

    def test_belt_profile_and_travel(self):
        r = self.pkg.rows
        v = r["surfacevel_pre"][1:, 0, 0]
        t_pre = r["t_sim"][:-1]  # d.time the controller saw before each step
        trip = self.sim.tripped
        expect = np.array([minisim.belt_speed(t) for t in t_pre])
        # photo-eye stop: steps trip+1 .. trip+150 used v=0 (controller runs before step n+1)
        expect[trip : trip + 150] = 0.0
        np.testing.assert_array_equal(v, expect)
        self.assertEqual(r["belt_travel"][0, 0], 0.0)
        self.assertAlmostEqual(r["belt_travel"][-1, 0], float(np.sum(v * self.pkg.dt)), places=12)
        self.assertTrue({0.0, 0.3, -0.15} <= set(np.round(v, 6)))
        belt_ev = [e for e in self.pkg.events if e["kind"] == "belt"]
        self.assertEqual(belt_ev[0]["step"], trip)
        self.assertEqual(belt_ev[0]["belt"], "stopped")
        # the boxes really ride the belt: box0 x velocity tracks 0.3 m/s in the steady window before the stop
        i = np.flatnonzero((t_pre > 0.9) & (t_pre < 1.2)) + 1
        vx = np.diff(r["body_pos"][i, self.sim.box0, 0]) / self.pkg.dt
        self.assertLess(abs(np.median(vx) - 0.3), 0.01)

    def test_sample_interpolation(self):
        r, dt = self.pkg.rows, self.pkg.dt
        k = 700
        a = self.pkg.sample(k * dt)
        np.testing.assert_array_equal(a["body_pos"], r["body_pos"][k].astype(np.float64))
        b = self.pkg.sample((k + 0.5) * dt)
        mid = (r["belt_travel"][k] + r["belt_travel"][k + 1]) / 2
        np.testing.assert_allclose(b["belt_travel"], mid, atol=1e-12)
        np.testing.assert_allclose(np.linalg.norm(b["body_quat"], axis=-1), 1, atol=1e-12)
        # 30 fps frame k samples t = k/30 between two neighbouring 2 ms steps; physics step is untouched
        f = self.pkg.sample(37 / 30)
        self.assertEqual(f["t"], 37 / 30)
        with self.assertRaises(KeyError):
            self.pkg.sample((N + 1) * dt)


def fresh_kinematics(m, qpos):
    d = mujoco.MjData(m)
    d.qpos[:] = qpos  # policy: allow B2 audit -- test-local copy
    mujoco.mj_kinematics(m, d)
    mujoco.mj_comPos(m, d)
    mujoco.mj_camlight(m, d)
    return d


class Timing(Base):
    """Poses and cameras are the post-integration state; contacts and sensors belong to the instant before."""

    def test_pose_and_camera_not_one_step_late(self):
        m, r = self.sim.model, self.pkg.rows
        cq = np.empty(4)
        moving = 0
        for k in range(1, N + 1, 37):
            d = fresh_kinematics(m, self.qpos[k])
            np.testing.assert_array_equal(r["body_pos"][k], d.xpos.astype(np.float32))
            np.testing.assert_array_equal(r["cam_pos"][k], d.cam_xpos.astype(np.float32))
            for c in range(m.ncam):
                mujoco.mju_mat2Quat(cq, d.cam_xmat[c])
                np.testing.assert_array_equal(r["cam_quat"][k, c], cq.astype(np.float32))
            prev = fresh_kinematics(m, self.qpos[k - 1])
            moving += not np.array_equal(r["cam_pos"][k], prev.cam_xpos.astype(np.float32))
        self.assertGreater(moving, 30)  # the wrist camera moves, so a one-step lag would be visible

    def test_vectorised_contact_forces_match_mujoco(self):
        s = minisim.MiniSim(n_boxes=12)
        s.step(300)
        m, d = s.model, s.data
        self.assertGreater(d.ncon, 10)
        f = recorder.contact_forces(m, d, d.contact)
        ref = np.zeros_like(f)
        for j in range(d.ncon):
            mujoco.mj_contactForce(m, d, j, ref[j])
        np.testing.assert_array_equal(f, ref)

    def test_geom_world_derived_offline(self):
        m = self.sim.model
        g_pos, g_quat = self.pkg.geom_world(slice(1000, 1001))
        d = fresh_kinematics(m, self.qpos[1000])
        np.testing.assert_allclose(g_pos[0], d.geom_xpos, atol=2e-6)
        q = np.empty((m.ngeom, 4))
        for g in range(m.ngeom):
            mujoco.mju_mat2Quat(q[g], d.geom_xmat[g])
        err = np.minimum(np.abs(g_quat[0] - q).max(-1), np.abs(g_quat[0] + q).max(-1))
        self.assertLess(err.max(), 2e-6)

    def test_contacts_and_sensors_belong_to_previous_state(self):
        m, r = self.sim.model, self.pkg.rows
        box0, checked = self.sim.box0, 0
        for k in range(400, 1200, 50):
            c = self.pkg.contacts(k)
            pre = mujoco.MjData(m)
            pre.qpos[:] = self.qpos[k - 1]  # policy: allow B2 audit -- test-local copy
            mujoco.mj_fwdPosition(m, pre)
            self.assertEqual(pre.ncon, len(c["contact_geom"]))
            np.testing.assert_array_equal(c["contact_geom"], pre.contact.geom)
            np.testing.assert_array_equal(c["contact_pos"], pre.contact.pos.astype(np.float32))
            post = mujoco.MjData(m)
            post.qpos[:] = self.qpos[k]  # policy: allow B2 audit -- test-local copy
            mujoco.mj_fwdPosition(m, post)
            if r["surfacevel_pre"][k, 0, 0] != 0 and post.ncon == pre.ncon:
                self.assertFalse(np.array_equal(post.contact.pos.astype(np.float32), c["contact_pos"]))
                checked += 1
            # framepos sensor of box0 equals the PREVIOUS row's body position
            np.testing.assert_array_equal(r["sensor_pre"][k, :3], r["body_pos"][k - 1, box0])
            self.assertTrue(np.all(np.abs(c["contact_friction"][:, 0] - 0.8) < 1e-6))  # max(0.5 box, 0.8 belt)
        self.assertGreater(checked, 5)
        self.assertTrue(np.isnan(r["sensor_pre"][0]).all())  # row 0 has no step behind it


class NonInterference(unittest.TestCase):
    """Recording must not change the solution: the step-by-step state sequence is bitwise identical."""

    def run_sim(self, cls=None):
        s = minisim.MiniSim()
        tmp = None
        if cls:
            tmp = pathlib.Path(tempfile.mkdtemp())
            rec = cls(s.model, s.data, tmp / "p", belts=["belt"], seg_steps=500)
            s.add_step_callback(rec.on_step)
        size = mujoco.mj_stateSize(s.model, mujoco.mjtState.mjSTATE_FULLPHYSICS)
        seq = np.empty((N, size))
        s.add_step_callback(lambda m, d: mujoco.mj_getState(m, d, seq[s.n - 1], mujoco.mjtState.mjSTATE_FULLPHYSICS))
        s.step(N)
        if cls:
            rec.close()
            shutil.rmtree(tmp)
        return s.tripped, seq

    def test_with_and_without_recorder_identical(self):
        trip0, seq0 = self.run_sim()
        trip1, seq1 = self.run_sim(recorder.Recorder)
        self.assertEqual(trip0, trip1)
        np.testing.assert_array_equal(seq0, seq1)

    def test_detects_a_recorder_that_writes_live_kinematics(self):
        trip0, seq0 = self.run_sim()
        trip1, seq1 = self.run_sim(LiveKinematicsRecorder)
        self.assertNotEqual(trip0, trip1)  # the photo-eye now fires a step early
        self.assertFalse(np.array_equal(seq0, seq1))


class Reprojection(Base):
    """Recorded camera pose + manifest intrinsics put the marker where MuJoCo's renderer draws it (G1 groundwork)."""

    def test_marker_reprojects_within_one_pixel(self):
        m, r = self.sim.model, self.pkg.rows
        cams = self.pkg.manifest["cameras"]
        seen = {"top": 0, "wrist": 0}
        with mujoco.Renderer(m, minisim.H, minisim.W) as ren:
            ren.enable_segmentation_rendering()
            for k in range(0, N + 1, 100):
                d = mujoco.MjData(m)
                d.qpos[:] = self.qpos[k]  # policy: allow B2 audit -- test-local copy
                mujoco.mj_forward(m, d)
                g_pos, _ = self.pkg.geom_world(slice(k, k + 1))
                for name, gname in (("top", "marker"), ("wrist", "target")):  # moving target, moving camera
                    c, g = m.camera(name).id, m.geom(gname).id
                    ren.update_scene(d, name)
                    seg = ren.render()
                    ys, xs = np.nonzero((seg[..., 0] == g) & (seg[..., 1] == mujoco.mjtObj.mjOBJ_GEOM))
                    if (
                        len(xs) < 20
                        or xs.min() == 0
                        or ys.min() == 0
                        or xs.max() == minisim.W - 1
                        or ys.max() == minisim.H - 1
                    ):
                        continue  # clipped blobs bias the centroid
                    K = np.array(cams[name]["K"])
                    q = r["cam_quat"][k, c].astype(np.float64)
                    p = g_pos[0, g] - r["cam_pos"][k, c]
                    pc = reader.quat_rot(q * [1, -1, -1, -1], p)  # world -> camera; camera looks along -z, y up
                    u = K[0, 2] + K[0, 0] * pc[0] / -pc[2]
                    v = K[1, 2] - K[1, 1] * pc[1] / -pc[2]
                    err = np.hypot(u - (xs.mean() + 0.5), v - (ys.mean() + 0.5))
                    self.assertLess(err, 1.0, f"{name} step {k}: {err:.2f} px")
                    seen[name] += 1
        self.assertGreater(min(seen.values()), 3, seen)


class Tamper(Base):
    def problems(self, d, **kw):
        return " | ".join(reader.verify(d, **kw)["problems"])

    def test_flipped_byte_in_segment(self):
        d = self.copy("flip")
        f = d / "steps/00001.npz"
        b = bytearray(f.read_bytes())
        b[len(b) // 2] ^= 1
        f.write_bytes(bytes(b))
        self.assertIn("steps/00001.npz: sha256 mismatch", self.problems(d))

    def test_missing_last_segment(self):
        d = self.copy("trunc")
        (d / "steps/00003.npz").unlink()
        self.assertIn("steps/00003.npz: missing", self.problems(d))

    def test_dropped_event_line(self):
        d = self.copy("ev_drop")
        f = d / "events.jsonl"
        f.write_bytes(b"".join(f.read_bytes().splitlines(keepends=True)[:-1]))
        self.assertIn("events.jsonl: missing or sha256 mismatch", self.problems(d))

    def test_edited_event_breaks_chain_even_with_rehashed_manifest(self):
        d = self.copy("ev_edit")
        f = d / "events.jsonl"
        lines = f.read_bytes().splitlines(keepends=True)
        ev = json.loads(lines[0])
        ev["arm"] = "right"
        lines[0] = json.dumps(ev, sort_keys=True).encode() + b"\n"
        f.write_bytes(b"".join(lines))
        man = json.loads((d / "manifest.json").read_text())
        man["files"]["events.jsonl"] = reader.sha256_file(f)
        (d / "manifest.json").write_text(json.dumps(man))
        self.assertIn("hash chain broken", self.problems(d))

    def test_injected_segment_file(self):
        d = self.copy("inject")
        shutil.copy(d / "steps/00000.npz", d / "steps/00004.npz")
        self.assertIn("unindexed files", self.problems(d))

    def test_model_swapped(self):
        d = self.copy("model")
        with open(d / "model.mjb", "ab") as f:
            f.write(b"x")
        self.assertIn("model.mjb: missing or sha256 mismatch", self.problems(d))
        self.assertIn("model hash differs", self.problems(self.pkg_dir, model_sha="0" * 64))
        with self.assertRaises(ValueError):
            replay.load_model(reader.Package(d))

    def test_pickle_is_refused(self):
        p = self.tmp / "obj.npz"
        np.savez(p, x=np.array([{"a": 1}], dtype=object))
        with self.assertRaises(ValueError):
            reader.load_npz(p)

    def test_unclosed_recording_is_flagged_but_readable(self):
        d = self.tmp / "crash"
        _, rec = record(d, steps=1200, close=False)
        rec._q.put(None)  # simulate the process dying: writer drains, close() never runs
        rec._writer.join()
        self.assertIn("package not closed", self.problems(d))
        v = reader.verify(d, allow_incomplete=True)
        self.assertTrue(v["ok"], v["problems"])
        self.assertEqual(v["summary"]["last_step"], 999)  # two full 500-row segments survived
        self.assertEqual(len(reader.Package(d, allow_incomplete=True).rows["step"]), 1000)
        with self.assertRaises(ValueError):
            reader.Package(d)

    def test_semantic_checks_catch_forgeries_with_valid_hashes(self):
        st, man, pkg = self.pkg.static, self.pkg.manifest, self.pkg
        ck_step = np.concatenate([s["ckpt_step"] for s in pkg.segments])
        ck_state = np.concatenate([s["ckpt_state"] for s in pkg.segments])
        self.assertEqual(reader.check_all(st, man, pkg.rows, ck_step, ck_state), [])
        cases = {
            "belt_travel != cumulative": lambda r: r["belt_travel"].__setitem__(
                (900, 0), r["belt_travel"][900, 0] + 1e-3
            ),
            "step gap": lambda r: r["step"].__setitem__(slice(800, None), r["step"][800:] + 1),
            "t_sim != step*dt": lambda r: r["t_sim"].__setitem__(slice(800, None), r["t_sim"][800:] - 1.0),
            # paced run that stalls 0.6 s at step 800 (unpaced test runs are far ahead of the wall clock)
            "wall-clock guard tripped": lambda r: r["t_wall_ns"].__setitem__(
                slice(None), (r["t_sim"] * 1e9).astype(np.int64) + np.where(r["step"] >= 800, 600_000_000, 0)
            ),
            "lag": lambda r: r["body_pos"].__setitem__(slice(1, None), r["body_pos"][:-1].copy()),
        }
        for want, mutate in cases.items():
            rows = {k: v.copy() for k, v in self.pkg.rows.items()}
            mutate(rows)
            self.assertIn(want, " | ".join(reader.check_all(st, man, rows, ck_step, ck_state)), want)

    def test_lagging_recorder_is_caught(self):
        d = self.tmp / "lag"
        record(d, cls=LaggingRecorder)
        self.assertIn("lag", self.problems(d))

    def test_refuses_to_overwrite(self):
        with self.assertRaises(FileExistsError):
            record(self.pkg_dir, steps=1)

    def test_writer_failure_stops_the_batch(self):
        s = minisim.MiniSim()
        rec = recorder.Recorder(s.model, s.data, self.tmp / "werr", belts=["belt"], seg_steps=10)
        rec.out = self.tmp / "does" / "not" / "exist"
        s.add_step_callback(rec.on_step)
        with self.assertRaises(RuntimeError):
            s.step(100)

    def test_reader_runs_without_mujoco(self):
        code = (
            f"import sys; sys.path.insert(0, {str(HERE)!r}); import reader; "
            f"r = reader.verify({str(self.pkg_dir)!r}); reader.Package({str(self.pkg_dir)!r}).sample(1.0); "
            "assert r['ok'], r; assert 'mujoco' not in sys.modules; print('ok')"
        )
        out = subprocess.run([sys.executable, "-I", "-c", code], capture_output=True, text=True)
        self.assertEqual(out.stdout.strip(), "ok", out.stderr)

    def test_no_pickle_in_package(self):
        for f in [self.pkg_dir / "static.npz", self.pkg_dir / "state.npz", *self.pkg_dir.glob("steps/*.npz")]:
            with zipfile.ZipFile(f) as z:
                for name in z.namelist():
                    with z.open(name) as a:
                        self.assertFalse(np.lib.format.read_array(a, allow_pickle=False).dtype.hasobject)


class SelfContained(Base):
    """A copied package replays and renders with nothing but its own files."""

    def test_independent_copy_replays_without_sources(self):
        d = self.copy("indep")
        hidden = self.tmp / "src_hidden"
        self.src.rename(hidden)  # the recorded asset source path no longer exists
        try:
            self.assertTrue(reader.verify(d)["ok"])
            r = replay.replay(d)
            self.assertTrue(r["ok"], r["problems"])
        finally:
            hidden.rename(self.src)

    def test_missing_asset_is_caught(self):
        d = self.copy("no_asset")
        (d / "assets" / "label.png").unlink()
        self.assertIn("assets/label.png: missing", " | ".join(reader.verify(d)["problems"]))
        r = replay.replay(d)
        self.assertFalse(r["ok"])
        self.assertIn("asset label.png missing from package", " | ".join(r["problems"]))

    def test_render_from_package_matches_live(self):
        pm, problems = replay.load_model(reader.Package(self.pkg_dir))
        self.assertEqual(problems, [])
        frames = []
        for m in (self.sim.model, pm):
            d = mujoco.MjData(m)
            d.qpos[:] = self.qpos[900]  # policy: allow B2 audit -- test-local copy
            mujoco.mj_forward(m, d)
            with mujoco.Renderer(m, minisim.H, minisim.W) as ren:
                for cam in ("top", "label_cam"):
                    ren.update_scene(d, cam)
                    frames.append(ren.render())
        np.testing.assert_array_equal(frames[0], frames[2])
        np.testing.assert_array_equal(frames[1], frames[3])

    def test_label_texture_orientation_from_package_only(self):
        """README convention: on a label geom's +z face, image columns run along local +x and row 0 is at local +y."""
        pkg = reader.Package(self.pkg_dir)
        st, man, r = pkg.static, pkg.manifest, pkg.rows
        g = int(np.flatnonzero(st["geom_name"] == "box0_label")[0])
        tex = man["model"]["textures"][str(st["tex_name"][st["mat_texid"][st["geom_matid"][g]][1]])]
        img = np.asarray(Image.open(pkg.path / "assets" / tex).convert("RGB"))
        hx, hy, hz = st["geom_size"][g]
        c = int(np.flatnonzero(st["cam_name"] == "label_cam")[0])
        K = np.array(man["cameras"]["label_cam"]["K"])
        pm, _ = replay.load_model(pkg)
        d = mujoco.MjData(pm)
        k = int(pkg.segments[1]["ckpt_step"][0])  # state from the package's own checkpoint, mid-run
        state = pkg.segments[1]["ckpt_state"][0]
        mujoco.mj_setState(pm, d, state, recorder.STATE_SPEC)  # policy: allow B2 audit -- offline package copy
        mujoco.mj_forward(pm, d)
        g_pos, g_quat = pkg.geom_world(slice(k, k + 1))
        with mujoco.Renderer(pm, minisim.H, minisim.W) as ren:
            ren.update_scene(d, "label_cam")
            im = ren.render()
        colours = QUAD[[0, 0, 63, 63], [0, 95, 0, 95]].astype(float)
        for fx, fy in ((-0.5, 0.5), (0.5, 0.5), (-0.5, -0.5), (0.5, -0.5)):
            local = np.array([fx * hx, fy * hy, hz])
            w = g_pos[0, g] + reader.quat_rot(g_quat[0, g].astype(np.float64), local)
            pc = reader.quat_rot(r["cam_quat"][k, c].astype(np.float64) * [1, -1, -1, -1], w - r["cam_pos"][k, c])
            u = K[0, 2] + K[0, 0] * pc[0] / -pc[2]
            v = K[1, 2] - K[1, 1] * pc[1] / -pc[2]
            seen = im[int(v), int(u)].astype(float)
            col = int((fx * hx + hx) / (2 * hx) * img.shape[1])
            row = int((hy - fy * hy) / (2 * hy) * img.shape[0])
            want = img[row, col].astype(float)
            nearest = colours[np.argmin(np.linalg.norm(colours - seen, axis=1))]
            np.testing.assert_array_equal(nearest, want, f"quadrant ({fx}, {fy}) rendered {seen}")


if __name__ == "__main__":
    unittest.main()
