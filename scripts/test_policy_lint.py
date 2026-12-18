"""Each policy rule rejects its bad sample and leaves the legal neighbour alone; exemptions are exact."""

import json
import sys
import tempfile
import unittest
from pathlib import Path
from unittest import mock

sys.path.insert(0, str(Path(__file__).resolve().parent))
import policy_lint as pl  # noqa: E402


def rules(path, src):
    return [(rule, msg) for _, rule, msg in pl.check_source(path, src)]


class StaticRules(unittest.TestCase):
    def test_mix_sensor_and_readback_boundaries(self):
        for src in ("layout(41)", "item['mass']", "raw.get('print_id')", "from sim import mix_trial", "data.qpos[2]"):
            self.assertTrue(rules(pl.MIX_FLOW, src), src)
        for src in (
            "station.step()",
            "mix_trial.run(41)",
            "mj.mj_step(m,d)",
            "d.ctrl[0]=1",
            "import socket",
            "station.belt(0.15)",
            "np.load(path)",
        ):
            self.assertTrue(rules(pl.MIX_VIEWS, src), src)
        self.assertFalse(rules(pl.MIX_FLOW, "decode(view['associated'])"))
        self.assertFalse(rules(pl.MIX_VIEWS, "panel_views.pose(model,data,q)"))

    def test_panel_views_only_reconstruct_private_poses(self):
        for src in ("mj.mj_step(m, d)", "d.ctrl[0] = 1", "import socket", "import subprocess", "np.load(path)"):
            self.assertTrue(rules(pl.PANEL_VIEWS, src), src)
        self.assertTrue(rules(pl.PANEL_VIEWS, "data.qpos[:] = q  # policy: allow B2 private -- outside pose"))
        self.assertFalse(rules(pl.PANEL_VIEWS, "np.load(stream, allow_pickle=False)"))

    def test_b1_truth_reads_only_in_policy_role(self):
        self.assertEqual(rules("perception/decoder.py", "x = d.xpos[3]\n"), [("B1", "reads xpos")])
        self.assertEqual(rules("perception/router.py", "y = getattr(d, 'contact')\n"), [("B1", "getattr contact")])
        self.assertEqual(rules("sim/runtime.py", "x = d.xpos[3]\n"), [])
        self.assertEqual(rules("perception/decoder.py", "d.ctrl[0] = 1\n"), [])

    def test_hidden_labels_and_flex_geometry(self):
        for expr in (
            "parcel.private_label",
            "item.labels",
            "record.get('label')",
            "sample['private_labels']",
            "record.get('label_truth')",
            "getattr(item, 'true_label')",
            "data.flexvert_xpos[0]",
        ):
            with self.subTest(expr=expr):
                self.assertEqual([r for r, _ in rules("cockpit/picking.py", expr)], ["B1"])
        self.assertEqual(rules("cockpit/picking.py", "read(obs['scans'])"), [])

    def test_labels_only_in_inventory(self):
        src = (
            "def _parcel_spec(p): return [{'face': lab.face, 'size': list(lab.size), 'offset': list(lab.offset), "
            "'png_sha256': sha256_file(lab.png)} for lab in p.labels]"
        )
        self.assertFalse(rules("cockpit/station.py", src))
        for bad in (
            src.replace("_parcel_spec", "_sk_pick"),
            src.replace("sha256_file(lab.png)", "lab.payload"),
            "def _parcel_spec(p): return p.labels",
        ):
            self.assertIn("B1", [r for r, _ in rules("cockpit/station.py", bad)])

    def test_unclassified_file_fails_closed_to_policy(self):
        self.assertEqual(rules("gateway/server.py", "x = d.geom_xpos\n"), [("B1", "reads geom_xpos")])
        self.assertEqual(rules("perception/test_perception.py", "x = d.geom_xpos\n"), [])

    def test_b2_writes_aliases_and_teleports(self):
        for src in (
            "d.eq_active[i] = 1\n",
            "d.qpos[:] = q\n",
            "d.mocap_pos += 1\n",
            "def step(d):\n    q = d.qpos\n    q[0] = 1\n",
            "def step(d):\n    q = d.qvel[3:6]\n    q *= 0\n",
            "np.copyto(d.qpos, q)\n",
            "d.xfrc_applied.fill(0)\n",
            "setattr(d, 'qpos', q)\n",
            "mujoco.mj_setState(m, d, s, spec)\n",
        ):
            with self.subTest(src=src):
                self.assertEqual([r for r, _ in rules("sim/runtime.py", src)], ["B2"])
        self.assertEqual(rules("sim/runtime.py", "q = d.qpos.copy()\nq[0] = 1\nd.ctrl[:] = 0\n"), [])

    def test_b2_weld_in_code_and_mjcf_not_in_docstrings(self):
        skydivetolab = "spec.add_equality(type=mujoco.mjtEq.mjEQ_WELD)\n"  # policy: allow B2 audit -- negative sample
        assist = "grasp_assist = 'weld'\n"  # policy: allow B2 audit -- negative sample
        doc = '"""Grasping is contact only: no weld."""\n'  # policy: allow B2 audit -- legal sample
        mjcf = "<equality>\n  <weld body1='a'/>\n</equality>\n"  # policy: allow B2 audit -- negative sample
        self.assertEqual([r for r, _ in rules("sim/skills.py", skydivetolab)], ["B2"])
        self.assertEqual([r for r, _ in rules("sim/skills.py", assist)], ["B2"])
        self.assertEqual(rules("sim/skills.py", doc), [])
        self.assertEqual([r for r, _ in rules("sim/cell.xml", mjcf)], ["B2"])


class PixelIsolation(unittest.TestCase):
    def test_single_frame_has_no_access_to_pairing(self):
        self.assertFalse(rules(pl.SINGLE, "from perception import decoder, unwrap"))
        self.assertFalse(rules(pl.PAIR, "from perception import mixed_sensor, drum_calibration"))
        for src in (
            "from perception import drum_pair",
            "from perception import drum_calibration",
            "from perception import mixed_sensor",
            "from perception import visibility",
            "def infer(gray, depth, focal, angle): pass",
            "def infer(gray, depth, focal): return index",
            "unwrap.instances.assign()",
            "decoder.decode(strip, None, expected)",
            "np.load(path, allow_pickle=False)",
            "path.read_text()",
        ):
            self.assertTrue(rules(pl.SINGLE, src), src)
        for src in (
            "from perception import drum_unwrap",
            "m.decode_pixels(gray)",
            "d.run()",
            "np.savez_compressed(packet,gray=gray,angle=angle)",
        ):
            self.assertTrue(rules(pl.PAIR, src), src)
        for path in (pl.DRUM, pl.UNWRAP, pl.SENSOR, "evaluation/grade.py", "cockpit/station.py"):
            for name in ("drum_unwrap", "drum_pair"):
                self.assertTrue(rules(path, f"from perception import {name}"))

    def test_independent_drum_frame(self):
        src = """for angle in angles:
    gray, texel = capture(angle, focal, texture)
    read = m.decode_pixels(gray)
"""
        self.assertFalse(rules(pl.DRUM, src))
        for change in (
            "read = m.decode_pixels(texel)",
            "gray *= 2; read = m.decode_pixels(gray)",
            "read = m.decode_pixels(gray[:20])",
            "read = m.decode_pixels(gray, m.CODES)",
        ):
            self.assertTrue(rules(pl.DRUM, src.replace("read = m.decode_pixels(gray)", change)))
        self.assertTrue(rules(pl.DRUM, src + "OUT = m.DUAL"))
        for path in (pl.SENSOR, pl.VIS, pl.UNWRAP, pl.INSTANCES, "evaluation/grade.py", "perception/decoder.py"):
            self.assertTrue(rules(path, "from perception import drum_calibration"))

    def test_visibility_is_one_way(self):
        self.assertFalse(rules(pl.VIS, "from perception import mixed_sensor as m"))
        self.assertFalse(rules(pl.VIS_TEST, "from perception import visibility"))
        for path in (pl.UNWRAP, pl.INSTANCES, pl.SENSOR, "perception/decoder.py", "cockpit/station.py"):
            self.assertTrue(rules(path, "from perception import visibility"), path)
        for src in (
            "from perception import decoder",
            "from perception import unwrap",
            "m.decoder.decode(frame, None, None)",
            "m.decode_pixels(frame)",
            "from perception.mixed_sensor import decode_pixels",
            "alias = m",
            "m.dual_capture(key)",
            "m.run(key)",
            "OUT = m.DUAL / 'unwrap'",
            "record.write_bytes(raw)",
            "np.savez(path, **predictions)",
            "open(path, 'w')",
        ):
            self.assertTrue(rules(pl.VIS, src), src)

    def test_instance_assignment(self):
        self.assertFalse(rules(pl.INSTANCES_TEST, "from perception import instances"))
        self.assertFalse(rules(pl.INSTANCES, "from perception import decoder"))
        for src in (
            "from perception import mixed_sensor",
            "from perception.decoder import decode",
            "from render import feed",
            "import sim.mixed_feed",
            "import subprocess",
            "import cv2",
            "import urllib.request",
            "def assign(top, top_depth, side, side_depth, expected): pass",
            "read = decoder.decode(side, expected, None)",
            "expected = 'SA12345678'",
            "x = packet['owner']",
            "video = 'shot.mp4'",
            "np.load(private, allow_pickle=False)",
            "p.read_text()",
        ):
            self.assertTrue(rules(pl.INSTANCES, src), src)
        for path in (pl.SENSOR, "perception/decoder.py", "cockpit/station.py", pl.MESH_SCENE):
            self.assertTrue(rules(path, "from perception import instances"))

    def test_unwrap_cannot_choose_by_case_or_answer(self):
        self.assertFalse(rules(pl.UNWRAP, "from perception import instances, decoder"))
        for src in (
            "from perception import mixed_sensor",
            "import csv",
            "np.load(path, allow_pickle=False)",
            "instances.read_packet(other)",
            "from numpy import load as fetch",
            "load(private, allow_pickle=False)",
            "if index == 13: special()",
            "def infer(top, top_depth, side, side_depth, index): pass",
            "decoder.decode(strip, expected, None)",
            "inputs = 'dual_scores.csv'",
            "x = packet['entities']",
            "x = instances.ROOT / 'audit'",
        ):
            self.assertTrue(rules(pl.UNWRAP, src), src)
        self.assertTrue(rules(pl.INSTANCES, "from perception import unwrap"))

    def test_image_only(self):
        sample = """from perception import decoder, labels
def decode_pixels(rgb):
    return decoder.decode(rgb, None, None)
for step in frames:
    rgb, visible, projected = capture(xml, faces, data, step, paper, control)
    read = decode_pixels(rgb)
"""
        self.assertFalse(rules(pl.SENSOR, sample))
        for change in (
            sample.replace("None, None", "CODES, None"),
            sample.replace("pixels(rgb)", "pixels(rgb, expected)"),
            sample.replace("read = ", "rgb = truth\n    read = "),
            "decoder.decode(rgb, None, None)",
            "Image.open(video_frame)",
            "frame = Path('render/out/shot.png').read_bytes()",
            "import subprocess",
            "np.savez_compressed(stream, top=top, top_depth=entities, side=side, side_depth=side_depth)",
            "from perception import decoder as d",
            "from perception.decoder import decode",
            "import sim.runtime",
        ):
            self.assertTrue(rules(pl.SENSOR, change), change)
        for path in ("perception/decoder.py", "sim/skills.py"):
            self.assertTrue(rules(path, "from perception import mixed_sensor"))


class CellIsolation(unittest.TestCase):
    def test_parallax_capture(self):
        for src in (
            "def survey(): m.mj_ray(model, data, point, ray, None, False, -1, None)",
            "def run(): watch.speed = samples[0]",
            "def update(): self.latch.observe(k, data.qpos, ranges)",
            "def run(): model.flg_surfacevel = 1",
            "def run(): optics.classify(line)",
        ):
            self.assertTrue(rules(pl.FAN_RUN, src), src)
        self.assertTrue(rules(pl.FAN_SCORE, "from sim import feed_parallax_trial"))

    def test_witness_boundary(self):
        for src in (
            "from evaluation import nero_three",
            "import three_binding",
            "os.open(name, CREATE, 0o644, dir_fd=fd)",
            "os.remove(name)",
            "os.mkdir(commit, 0o700)",
        ):
            self.assertTrue(rules(pl.RECEIPT_LOG, src), src)
        self.assertTrue(rules(pl.RECEIPT_CASE, "tempfile.TemporaryDirectory()"))

    def test_yaw_public_only(self):
        self.assertTrue(rules(pl.YAW_DRIFT, "def observed(): return trace['xpos']"))
        self.assertTrue(rules(pl.YAW_DRIFT, "yaw.compare(trace['qpos'])"))
        self.assertTrue(rules(pl.YAW_PLAN, "drum.photo()"))
        self.assertTrue(rules(pl.YAW_PLAN, "from sim import nero_round_drift"))

    def test_station_release(self):
        src = (pl.ROOT / pl.BOUND_STATION).read_text()
        self.assertFalse(rules(pl.BOUND_STATION, src))
        for change in (
            "plant.trial.build(0)",
            "from telemetry import three_binding",
            "import evaluation.nero_three",
            "j02_cell.launch(t,mode,a,f)",
            "x = d.qpos",
        ):
            self.assertTrue(rules(pl.BOUND_STATION, change), change)
        self.assertTrue(rules(pl.BOUND_STATION, src.replace("self._binding.consume", "unchecked")))
        self.assertTrue(rules(pl.BOUND_CASE, "pending.run(reply,fd)"))

    def test_flag_isolation(self):
        for src in (
            "def run(): station.model.vis.map.znear = 0.003",
            "def observe(): station.model.vis.map.znear = 0.01",
            "def run(): command = d.geom_xpos",
            "from perception import flag_score",
        ):
            self.assertTrue(rules(pl.P04_CAPTURE, src), src)
        self.assertTrue(rules(pl.P04_SCORE, "from perception import flag_capture"))
        self.assertTrue(rules(pl.P03_CAPTURE, "def run(): command = d.geom_xpos"))

    def test_axial_gate(self):
        for src in (
            "original.run()",
            "parallel.plan(pose)",
            "parallel.checked(data.qpos)",
            "def run(): receiver = model.geom('receive_B').id",
        ):
            self.assertTrue(rules(pl.AXIAL_RUN, src), src)
        self.assertTrue(rules(pl.AXIAL, "from sim import nero_round_parallel_audit"))

    def test_capsule_initial(self):
        src = (pl.ROOT / pl.CAPSULE_PROBE).read_text()
        self.assertFalse(rules(pl.CAPSULE_PROBE, src))
        for old, new in (("qvel[:9]", "qvel[:10]"), ("model.nv != 15", "False"), ("range(100)", "range(200)")):
            self.assertIn(("B2", "write to qvel"), rules(pl.CAPSULE_PROBE, src.replace(old, new)))

    def test_compilation_signature(self):
        for path in (pl.BINDING, pl.BOUND_STATION, pl.MJB_READ, pl.MJB_PIPE, pl.MJB_CHILD):
            for src in (
                "model.signature = saved",
                "del model.signature",
                "setattr(model, 'signature', 0)",
                "model.__setattr__('signature', saved)",
            ):
                self.assertIn(("B2", "preserve the original compilation signature"), rules(path, src))
            self.assertFalse(rules(path, "same = model.signature == original"))

    def test_launcher_handoff(self):
        for path in (pl.HANDOFF, pl.PANEL_RUN):
            src = (pl.ROOT / path).read_text()
            self.assertFalse(rules(path, src))
            for old, new in (
                ("FIXED[HOST]", "other"),
                ("FIXED[BACKDROP]", "other"),
                ("--supervised", "--silent"),
                ("child is self.host", "True"),
                ('"yield_requested_ns" not in self.diagnostics', "True"),
                ('"host_prepared_ns" in self.diagnostics', "True"),
            ):
                self.assertIn(old, src)
                self.assertTrue(rules(path, src.replace(old, new)))
            for bad in ("from runner import j02_preview", "os.system(cmd)", "s.click()", "dict(source='human')"):
                self.assertTrue(rules(path, src + "\n" + bad))

    def test_preview_isolation(self):
        self.assertFalse(rules(pl.PREVIEW, "HTTPServer(('127.0.0.1', 18762), Handler)"))
        for src in (
            "HTTPServer(('0.0.0.0', 18762), Handler)",
            "HTTPServer(('127.0.0.1', 0), Handler)",
            "from http.client import HTTPConnection",
            "from http.server import SimpleHTTPRequestHandler",
            "import os as other",
            "os.system(cmd)",
            "os.open(name, os.O_WRONLY)",
            "os.open(part, os.O_RDONLY | os.O_NONBLOCK, dir_fd=fd)",
            "os.open(part, 1, dir_fd=fd)",
            "opener = os.open",
            "os.listdir(path)",
            "path.write_bytes(blob)",
            "path.read_bytes()",
            "from runner import j02_station",
            "from cockpit import j02_gateway",
            "import mujoco",
            "import subprocess",
            "import socket",
            "x = data.qpos",
        ):
            self.assertTrue(rules(pl.PREVIEW, src), src)
        self.assertTrue(rules(pl.PREVIEW_TEST, "j02_preview.main()"))
        self.assertTrue(rules(pl.J02_STATION, "from runner import j02_preview"))

    def test_static_pipe(self):
        for src in (
            "nero_printed_trial.build(1)",
            "subprocess.Popen(argv)",
            "from perception import private_fixture",
            "m.mj_step(model,data)",
        ):
            self.assertTrue(rules(pl.MJB_PIPE, src), src)
        self.assertTrue(rules(pl.MJB_CHILD, "j02_bound.Pending(a,b,c,d)"))
        self.assertTrue(rules(pl.MJB_READ, "m.MjModel.from_binary_path(path)"))
        self.assertTrue(rules(pl.MJB_PIPE_CASE, "pipe.transfer(raw,pin)"))

    def test_public_intent(self):
        for src in (
            "dict(source='human')",
            "{'click': True}",
            "from cockpit import j02_gateway",
            "from sim import nero_operator",
        ):
            self.assertTrue(rules(pl.SCRIPT_INTENT, src), src)
        self.assertTrue(rules(pl.SHUTTLE, "import mujoco"))

    def test_h08_normal_only(self):
        for line in (
            "program = prior.Delivery('late', phases, profile.plan(rows))",
            "prior.run()",
            "packet = data.qpos",
            "data.ctrl[:] = packet",
            "command = data.sensordata",
        ):
            self.assertTrue(rules(pl.H08_RUN, "def run():\n    " + line), line)

    def test_local_film_velocity_only(self):
        src = (pl.ROOT / pl.IMPULSE).read_text()
        self.assertFalse(rules(pl.IMPULSE, src))
        for before, after in (
            ("qvel[:9]", "qvel[:10]"),
            ("data.time != 0", "False"),
            ("range(100)", "range(101)"),
            ("film{i}", "roll{i}"),
        ):
            self.assertIn(("B2", "write to qvel"), rules(pl.IMPULSE, src.replace(before, after)))
        self.assertTrue(rules(pl.IMPULSE_TEST, "m.mj_step(model,data)"))

    def test_outline_isolation(self):
        for src in (
            "from perception import private_fixture",
            "pose = d.geom_xpos",
            "from perception import outline_score",
        ):
            self.assertTrue(rules(pl.P03_READ, src))
        for line in ("command = d.qpos", "station.data.ctrl[:] = d.ctrl", "lens = d.geom_xmat"):
            self.assertTrue(rules(pl.P03_CAPTURE, "def run():\n    " + line))
        self.assertTrue(rules(pl.P03_TEST, "outline_capture.batch(0)"))
        self.assertTrue(rules(pl.P03_SCORE, "(ROOT / 'audit.json').open('w')"))

    def test_h08_no_plant(self):
        for src in (
            "data.ctrl[:] = command",
            "from sim import nero_handover_h07_run",
            "np.load('trace',allow_pickle=False)",
        ):
            self.assertTrue(rules(pl.H08, src), src)

    def test_latched_ranges_only(self):
        for src in (
            "load = data.sensordata",
            "import mujoco",
            "np.load('truth',allow_pickle=False)",
            "from sim import feed_slope_trial",
        ):
            self.assertTrue(rules(pl.PARALLAX, src), src)

    def test_custody_callbacks(self):
        for src in (
            "from perception import private_fixture",
            "from sim import nero_press",
            "import evaluation.nero_three",
            "replay.project(folder)",
            "replay.integrate(model)",
            "np.load(path)",
        ):
            self.assertTrue(rules(pl.BINDING, src), src)
        self.assertTrue(rules(pl.BINDING_TEST, "audit.replay.project(folder)"))
        self.assertTrue(rules(pl.THREE_VERIFY, "import three_binding"))

    def test_garment_position_only(self):
        for expr in ("m.mj_step(model, data)", "station.step()", "data.ctrl[:] = speed"):
            self.assertTrue(rules(pl.ROLL_QUERY, "def position(model):\n    " + expr))
        self.assertTrue(rules(pl.ROLL_QUERY, "def local():\n    m.mj_fwdPosition(model, data)"))

    def test_round_public_and_offset(self):
        for line in (
            "receiver = model.geom('receive_B').id",
            "data.ctrl[:] = data.qpos",
            "station.trigger('other', 1280, 800)",
            "model.geom_surfacevel[0, 0] = speed",
        ):
            self.assertTrue(rules(pl.ROUND_RUN, "def run():\n    " + line))
        self.assertTrue(rules(pl.ROUND_MOTION, "drum.arrival()"))
        self.assertTrue(rules(pl.OUTLINE, "np.load('hidden.npz')"))
        self.assertTrue(rules(pl.OFFSET_MOUNT, "m.mj_step(model, data)"))

    def test_no_private_client_inputs(self):
        for path in (pl.CLIENT, pl.LIVE, pl.PICK_AUDIT):
            for code in ("from sim import nero", "from runner import nero_station", "import mujoco"):
                self.assertTrue(rules(path, code), (path, code))
        self.assertTrue(rules(pl.STATION, "from validation import pick"))

    def test_isolated_interactive_and_static_paths(self):
        self.assertTrue(rules(pl.INTERACTIVE, "from runner import nero_client"))
        self.assertTrue(rules(pl.INTERACTIVE_TEST, "from sim import nero"))
        self.assertTrue(rules(pl.SOFT, "def path():\n    m.mj_step(model, data)"))
        self.assertTrue(rules(pl.HANDOVER_RUN, "def run():\n    model.flg_surfacevel = 1"))

    def test_transfer_replay_only_uses_recorded_rows(self):
        code = """def integrate():
    belt = m.geom("receive_C").id
    m.flg_surfacevel = 1
    d.ctrl[:] = z["ctrl"][k]
    m.geom_surfacevel[belt, 0] = z["speed"][k]
    mj.mj_step(m, d)
"""
        self.assertFalse(rules(pl.TRANSFER_VERIFY, code))
        for old, new in (
            ("receive_C", "parcel"),
            ("= 1", "= 0"),
            ("[k]", "[k + 1]"),
            ("belt, 0", "belt, 1"),
            ('"speed"', '"goal"'),
            ("integrate", "measure"),
            ("d.ctrl", "d.qpos"),
        ):
            with self.subTest(change=new):
                self.assertTrue(rules(pl.TRANSFER_VERIFY, code.replace(old, new)))
        self.assertTrue(rules(pl.TRANSFER_VERIFY, "from sim import nero_transfer"))
        self.assertTrue(rules(pl.TRANSFER_VERIFY_TEST, "import mujoco"))

    def test_bag_trial_inputs(self):
        self.assertTrue(rules(pl.SOFT_SCORE, "from sim.pb_live import probe"))
        self.assertTrue(rules(pl.SOFT_RUN, "def capture():\n    station.command(side, data.qpos, width)"))
        self.assertTrue(rules(pl.SOFT_RUN, "from sim import nero_soft_grip_score"))

    def test_inlet_feedback(self):
        self.assertTrue(rules(pl.INLET_RUN, "def advance():\n    station.belt(data.time)"))
        self.assertTrue(rules(pl.INLET_RUN, "def sample():\n    return data.xpos"))
        self.assertTrue(rules(pl.INLET, "np.load(path)"))
        self.assertTrue(rules(pl.INLET_RUN, "from sim import feed_transfer_score"))

    def test_transfer_observations(self):
        for code in ("from sim import nero", "from perception import f01_score", "np.load(path)"):
            self.assertTrue(rules(pl.FEED_READ, code))
        self.assertTrue(rules(pl.F01_SCORE, "from perception import feed_read"))
        for code in (
            "cell.step()",
            "cell.data.xpos",
            "cell.trigger(private, 1280, 800)",
            "feed_transfer_trial.advance(cell, gate)",
        ):
            self.assertTrue(rules(pl.F01_CAPTURE, f"def observe():\n    {code}"))

    def test_handover_observations(self):
        self.assertTrue(rules(pl.H03_CAPTURE, "def integrate():\n    d.ctrl[:] = z['ctrl'][k + 1]"))
        self.assertTrue(rules(pl.H03_PREDICT, "from perception import h03_score"))
        self.assertTrue(rules(pl.TOP_READ, "np.load(path)"))

    def test_single_external_rack_drive(self):
        code = (Path(__file__).resolve().parents[1] / pl.RACK).read_text()
        self.assertFalse(rules(pl.RACK, code))
        for old, new in (
            ('target="rack_y"', 'target="left_joint1"'),
            ("forcelimited=True", "forcelimited=False"),
            ("ctrlrange=[-1.20, 1.20]", "ctrlrange=[-2, 2]"),
            ("motor.set_to_position(", "assembly.add_actuator()\n    motor.set_to_position("),
            ("model.geom_surfacevel[receivers, 0]", "model.geom_surfacevel[item, 0]"),
            ("data.ctrl[:] = command", "data.ctrl[:] = data.xpos"),
        ):
            with self.subTest(change=old):
                self.assertIn(old, code)
                self.assertTrue(rules(pl.RACK, code.replace(old, new, 1)))
        self.assertTrue(rules(pl.ARM, 'def spec():\n    assembly.add_actuator(target="rack_y")'))

    def test_journal_reader(self):
        self.assertFalse(rules(pl.CUSTODY, "def checkpoint(self):\n    load(self.fd)"))
        self.assertTrue(rules(pl.CUSTODY, "def checkpoint(self):\n    np.load(self.fd)"))
        self.assertTrue(rules(pl.CUSTODY, "def checkpoint(self):\n    load(path)"))

    def test_slope_inputs(self):
        for line in (
            "arm = data.qpos",
            "watch.update(k,data.qvel,ranges)",
            "station.trigger()",
            "data.ctrl[:] = ctrl",
            "model.geom_surfacevel[0, 0] = 1",
        ):
            self.assertTrue(rules(pl.SLOPE_RUN, "def run():\n    " + line))
        self.assertTrue(rules(pl.SLOPE, "from sim import feed_slope_score"))

    def test_latched_brake(self):
        for code in (
            "decide(data.qpos)",
            "decide(data.sensordata)",
            "self.tick(arm, position, lane, speed=1)",
            "self.cell.step()",
        ):
            self.assertTrue(rules(pl.BRAKE_RUN, "def stop():\n    " + code))
        self.assertTrue(rules(pl.BRAKE, "from sim import feed_isolated_trial"))

    def test_fixed_paper_home(self):
        for code in (
            "command = d.qpos",
            "station.data.ctrl[:] = chosen",
            "command[0] = 1",
            "station.step()",
            "decide(d.sensordata)",
        ):
            self.assertTrue(rules(pl.P01_CAPTURE, "def run():\n    " + code))
        self.assertTrue(rules(pl.P01, "from perception import private_fixture"))
        self.assertTrue(rules(pl.P01_SCORE, "from perception import paper_read"))

    def test_layout_replacements(self):
        code = (pl.ROOT / pl.COMPACT).read_text()
        self.assertTrue(rules(pl.COMPACT, code.replace("base.canonical(NEW_CSS), 1", "other, 2")))
        self.assertTrue(rules(pl.COMPACT, code + "\nsubprocess.Popen(args)"))

    def test_supervised_camera_mode(self):
        source = (pl.ROOT / pl.DUAL_SUP).read_text()
        for old in ('base.read(self.snapshot / "mode.json", base.digest(self.mode))', "base.read(binary, FIXED[HOST])"):
            self.assertIn(old, source)
            self.assertTrue(rules(pl.DUAL_SUP, source.replace(old, "pass")))

    def test_film_decode_only(self):
        self.assertFalse(rules(pl.FILM, "def batch_frames():\n    Image.open(io.BytesIO(raw))"))
        for expr in ("Image.open(path)", "open(path)", "Image.open(io.BytesIO(other))", "import subprocess"):
            self.assertTrue(rules(pl.FILM, "def batch_frames():\n    " + expr))

    def test_h07_sensor_boundary(self):
        for line in (
            "program = plant.Commands('normal')",
            "packet = data.qpos",
            "gate(data.contact)",
            "data.ctrl[:] = next_row",
        ):
            self.assertTrue(rules(pl.H07_RUN, "def run():\n    " + line))
        self.assertTrue(rules(pl.H06_RUN, "def run():\n    program = Delivery(case, *plant.plan())"))

    def test_h06_previous_packet(self):
        for code in (
            "packet = data.qpos",
            "command = data.sensordata",
            "data.ctrl[:] = other",
            "m.mj_step(model, data, 2)",
            "program = plant.Commands('late')",
            "gate(data.contact)",
        ):
            self.assertTrue(rules(pl.H06_RUN, "def run():\n    " + code))
        self.assertFalse(rules(pl.H06_RUN, "def run():\n    packet = reader.read(step, data.sensordata)"))

    def test_round_pose_is_local(self):
        source = (pl.ROOT / pl.ROUND_PLAN).read_text()
        for old, new in (
            ("m.MjData(model)", "station.data"),
            ("m.mj_fwdPosition", "m.mj_step"),
            ("path.fixture(0.64)", "path.fixture(0.6)"),
        ):
            self.assertIn(old, source)
            self.assertTrue(rules(pl.ROUND_PLAN, source.replace(old, new)))

    def test_three_replay_controls(self):
        for line in (
            "data.ctrl[:] = chosen",
            "mj.mj_step(model, data, 2)",
            "model.geom_surfacevel[feed, 0] = speed",
            "model.flg_surfacevel = 0",
            "from sim import nero_operator",
        ):
            self.assertTrue(rules(pl.THREE_VERIFY, "def integrate():\n    " + line))
        self.assertTrue(rules(pl.THREE_VERIFY, "def project():\n    mj.mj_step(model, data)"))
        self.assertFalse(rules(pl.THREE_VERIFY, "def integrate():\n    data.ctrl[:] = z['ctrl'][k]"))

    def test_passive_assembly(self):
        for path in (pl.H06, pl.H06_STATIC, pl.H06_TEST, pl.PRIVATE_FIXTURE, pl.PRIVATE_CASE):
            for code in (
                "data.qpos[:] = start",
                "read(data.sensordata)",
                "m.MjData(model)",
                "m.mj_step(m, d)",
                "station.step()",
            ):
                self.assertTrue(rules(path, code))
        self.assertTrue(rules(pl.FEED_READ, "from perception import private_fixture"))

    def test_strip_trace_only(self):
        for name in ("qpos", "qvel", "sensordata"):
            self.assertTrue(rules(pl.STRIP, f"return_value = data.{name}"))
            self.assertTrue(rules(pl.STRIP_RUN, f"def record():\n    decide(data.{name})"))
        for code in ("decide(final_qpos=data.qpos)", "home = data.ctrl", "data.ctrl[:] = chosen", "station.belt(1)"):
            self.assertTrue(rules(pl.STRIP_RUN, "def record():\n    " + code))
        self.assertFalse(rules(pl.STRIP_RUN, "def record():\n    arrays.update(final_qpos=data.qpos)"))

    def test_strip_rigid_ids(self):
        field = "isolated.body_" + pl.B2_WORD.pattern + "id[ids]"
        read = f"def compare():\n    return list(map(int, ids)), {field}.tolist()"
        self.assertFalse(rules(pl.STRIP_BUILD, read))
        self.assertTrue(rules(pl.STRIP_BUILD, read.replace("compare", "build")))
        self.assertTrue(rules(pl.STRIP_BUILD, f"def compare():\n    {field} = 0"))
        self.assertTrue(rules(pl.STRIP_BUILD, "def build():\n    m.MjData(model)"))

    def test_wait_is_passive(self):
        for code in (
            "command[0] = v",
            "data.ctrl[:] = other",
            "model.geom_surfacevel[:] = v",
            "trial.build(0)",
            "operator.Operator()",
            "station.step()",
        ):
            self.assertTrue(rules(pl.WAIT_RUN, "def run():\n    " + code))

    def test_h05_plan_only(self):
        for code in ("h04.run()", "h04.trial.path()", "import mujoco", "np.load(path, allow_pickle=False)"):
            self.assertTrue(rules(pl.H05, code), code)
        self.assertFalse(rules(pl.H05, "h04.plan()"))

    def test_h04_controls(self):
        for code in (
            "data.ctrl[:] += delta",
            "model.flg_surfacevel = 1",
            "m.mj_step(model, data)",
            "data.ctrl[:] = other",
        ):
            self.assertTrue(rules(pl.H04, "def run():\n    " + code))
        self.assertTrue(rules(pl.H04_CASE, "def test_static():\n    h04.run()"))

    def test_v4_observation(self):
        code = (Path(__file__).resolve().parents[1] / pl.OBSERVE).read_text()
        self.assertFalse(rules(pl.OBSERVE, code))
        for old, new in (
            ("runner.nero_v4_cell", "runner.nero_session"),
            ("base.read(binary, nero_v4.BINARIES[HOST])", "pass"),
            ("score=False", "score=True"),
            ("start_new_session=True", "shell=True"),
        ):
            self.assertIn(old, code)
            self.assertTrue(rules(pl.OBSERVE, code.replace(old, new)))
        self.assertTrue(rules(pl.OBS_CELL, "self.select()"))

    def test_v4_manifest_only(self):
        self.assertFalse(rules(pl.V4_TEST, "v4.main(args)"))
        for code in (
            "nero_foreground.main(args)",
            "nero_supervisor.Local()",
            "p.write_bytes(data)",
            "import subprocess",
        ):
            self.assertTrue(rules(pl.V4, code))
            self.assertTrue(rules(pl.V4_TEST, code))

    def test_intent_is_not_permission(self):
        for path, code in (
            (pl.J02, "HTTPServer(('0.0.0.0', 0), Handler)"),
            (pl.J02, "from sim import nero_operator"),
            (pl.J02_TEST, "j02_gateway.gateway(station, assets)"),
            (pl.J02_STATION, "dict(operator='human')"),
            (pl.J02_STATION_TEST, "import threading"),
            (pl.OPERATOR, "def select():\n    station.step()"),
            (pl.OPERATOR, "def advance():\n    data.ctrl[:] = requested"),
            (pl.OPERATOR_TEST, "import mujoco"),
        ):
            self.assertTrue(rules(path, code), code)

    def test_only_original_papers(self):
        code = "def printed_paper(index):\n    bpy.data.images.load(str(nr.paper_file(index)))"
        self.assertFalse(rules(pl.NERO_SCENE, code))
        for bad in (
            code.replace("printed_paper", "other"),
            code.replace("nr.paper_file(index)", "path"),
            code.replace("index)))", "index)), allow_pickle=False)"),
        ):
            self.assertTrue(rules(pl.NERO_SCENE, bad))
        self.assertTrue(rules(pl.RAW, code))

    def test_pair_transport(self):
        self.assertTrue(rules(pl.PAIR_RUN, "def build():\n    spec.add_sensor(type=other)"))
        self.assertTrue(rules(pl.PAIR_RUN, "def sample():\n    m.mj_ray(model,data,p,ray,group,True,-1,ids)"))
        for code in (
            "self.cell.step()",
            "parcel.pos = new",
            "data.ctrl[:] = other",
            "model.geom_surfacevel[ids, 0] = speeds",
        ):
            self.assertTrue(rules(pl.PAIR_RUN, "def build_other():\n    " + code))
        self.assertTrue(rules(pl.PAIR_POLICY, "from sim import feed_pair_score"))
        self.assertFalse(rules(pl.PAIR_RUN, "def tick():\n    self.cell.belt(feed)"))

    def test_seam_isolation(self):
        for code in (
            "data.ctrl[:] = other",
            "model.geom_surfacevel[all_ids, 0] = speed",
            "parcel.pos = initial",
            "m.mj_ray(model, data, p, ray, group, True, -1, None)",
        ):
            self.assertTrue(rules(pl.DOCK_RUN, "def run():\n    " + code))
        self.assertTrue(rules(pl.DOCK, "from sim import feed_dock_score"))
        self.assertTrue(rules(pl.DOCK_RUN, "from sim import feed_dock_score"))
        self.assertTrue(rules(pl.DOCK_SCORE, "import mujoco"))

    def test_paired_read_isolation(self):
        self.assertFalse(rules(pl.PRINT_RUN, "def build():\n    mesh.uservert = vertices.ravel()"))
        for path, code in (
            (pl.PRINT_PLAN, "from sim import nero_printed_score"),
            (pl.PRINT_PLAN, "planner.run()"),
            (pl.PRINT_RUN, "def run():\n    mesh.uservert = vertices.ravel()"),
            (pl.PRINT_RUN, "def build():\n    model.dof_length[4:7] = radius"),
            (pl.PRINT_CASE, "def test_run():\n    station.step()"),
            (pl.PRINT_SCORE, "tr.run()"),
            (pl.J_GATE, "HTTPServer(('0.0.0.0', 0), Handler)"),
            (pl.J_GATE, "dict(source='trusted')"),
            (pl.J_GATE, "nero_panel.gateway()"),
            (pl.J_GATE_TEST, "server.serve_forever()"),
        ):
            with self.subTest(path=path, code=code):
                self.assertTrue(rules(path, code))

    def test_integrated_audit(self):
        for code in (
            "from sim import nero_integrated_trial",
            "tr.run(name)",
            "file.write_bytes(raw)",
            "np.save(path, data)",
        ):
            self.assertTrue(rules(pl.JOIN_SCORE, code))
        self.assertTrue(rules(pl.JOIN_RUN, "from sim import nero_integrated_score"))
        self.assertFalse(rules(pl.JOIN_SCORE, "from sim import nero_transfer as tr\ntr.nero_trial.rotations(q)"))

    def test_integrated_plan(self):
        self.assertFalse(
            rules(
                pl.JOIN_PLAN,
                "from sim import nero_press as press\narm = press.Arm()\nlow, high = arm.model.actuator_ctrlrange.T",
            )
        )
        for code in (
            "from sim import nero_index",
            "press.run(name)",
            "station.data",
            "np.load(path)",
            "row['expected']",
            "arm.model.body_mass",
        ):
            with self.subTest(code=code):
                self.assertTrue(rules(pl.JOIN_PLAN, code))

    def test_integrated_writes(self):
        for change in (
            "data.ctrl[:] = data.qpos",
            "data.ctrl[:] += delta",
            "model.geom_surfacevel[item, 0] = speeds",
            "parcel.pos = x",
            "model.qpos0[:] = pose",
            "station.command(side, q, opening)",
            "assembly.add_actuator()",
        ):
            with self.subTest(change=change):
                self.assertTrue(rules(pl.JOIN_RUN, f"def run():\n    {change}"))
        self.assertFalse(rules(pl.JOIN_RUN, "def run():\n    data.ctrl[:] = command"))
        self.assertTrue(rules(pl.JOIN_TEST, "def test_motion():\n    station.step()"))

    def test_bag_native_prefix(self):
        code = (Path(__file__).resolve().parents[1] / pl.BAG_NATIVE).read_text()
        self.assertFalse(rules(pl.BAG_NATIVE, code))
        for old, new in (
            ("targets[:250]", "targets[:251]"),
            ("program(3.0)", "program(0)"),
            ("row[7]", "0"),
            ("station.step()", "data.ctrl[:] = target"),
        ):
            with self.subTest(change=old):
                self.assertIn(old, code)
                self.assertTrue(rules(pl.BAG_NATIVE, code.replace(old, new, 1)))
        self.assertTrue(rules(pl.BAG_NATIVE_TEST, "def test_run():\n    native.capture(station)"))

    def test_bag_probe(self):
        self.assertFalse(rules(pl.BAG_PROBE, "from sim.pb_live import face_distance"))
        for code in (
            "from sim.pb_live import probe",
            "from sim import nero_soft_grip_trial",
            "station.step()",
            "np.save(path, q)",
        ):
            self.assertTrue(rules(pl.BAG_PROBE, code))

    def test_fixed_background(self):
        code = (Path(__file__).resolve().parents[1] / pl.FOREGROUND).read_text()
        self.assertFalse(rules(pl.FOREGROUND, code))
        for old, new in (
            ("[str(binary)]", "[str(binary), arg]"),
            ("base.read(binary, BACKDROP_SHA)", "pass"),
            ("start_new_session=True", "shell=True"),
        ):
            with self.subTest(change=old):
                self.assertIn(old, code)
                self.assertTrue(rules(pl.FOREGROUND, code.replace(old, new, 1)))

    def test_no_foreground_identity_upgrade(self):
        for file in (pl.INTERACTIVE, pl.SESSION, pl.SUPERVISOR, pl.FOREGROUND, pl.CLICK):
            for value in ("source='native'", "operator='verified'", "score=True", "certified=True"):
                self.assertTrue(any(rule == "B1" for rule, _ in rules(file, f"dict({value})")), (file, value))
        self.assertTrue(rules(pl.FOREGROUND_TEST, "from runner import nero_client"))
        self.assertTrue(rules(pl.FOREGROUND, "os.system(command)"))

    def test_supervised_children(self):
        self.assertTrue(rules(pl.SESSION, "from runner import nero_client"))
        self.assertTrue(rules(pl.SUPERVISOR, "subprocess.Popen(other)"))
        self.assertTrue(rules(pl.SUPERVISOR_TEST, "from runner import nero_session"))

    def test_archive_analysis_only(self):
        self.assertTrue(rules(pl.SOFT_AUDIT, "from validation.enclosure import main"))
        self.assertTrue(rules(pl.SOFT_AUDIT, "from sim import nero_soft_grip_trial"))
        self.assertTrue(rules(pl.HANDOVER_VERIFY, "def integrate():\n    d.ctrl[:] = z['qpos'][k]"))
        self.assertTrue(rules(pl.HANDOVER_VERIFY, "def integrate():\n    m.geom_surfacevel[belt, 0] = z['speed'][k]"))

    def test_receiver_drive(self):
        for call in ("measure(name)", "analyze(batch, name)", "np.load(trace)"):
            self.assertTrue(rules(pl.TRANSFER, "def run():\n    " + call))
        for code in ("data.ctrl[:] = data.xpos", "model.geom_surfacevel[item, 0] = speed", "model.flg_surfacevel = 0"):
            self.assertTrue(rules(pl.TRANSFER, "def run():\n    " + code))
        self.assertTrue(rules(pl.TRANSFER, "def plan():\n    return data.xpos"))
        self.assertTrue(rules(pl.REALTIME, "from runner import nero_station"))
        self.assertTrue(rules(pl.DRUM_BATCH, "from sim import feed_drum_score"))

    def test_layer_occlusion(self):
        ray = "def ranges(model, data):\n    return m.mj_ray(model, data, start, ray, None, True, -1, None)"
        self.assertFalse(rules(pl.P03, ray))
        for change in ("mask, True, -1, None", "None, False, -1, None", "None, True, 7, None", "None, True, -1, ids"):
            self.assertTrue(rules(pl.P03, ray.replace("None, True, -1, None", change)))
        self.assertTrue(rules(pl.P03, ray.replace("start", "data.xpos[0]")))
        self.assertTrue(rules(pl.LAYERS, "from sim import nero_pick_p03"))
        self.assertTrue(rules(pl.HANDOVER, "def pose():\n    m.mj_step(model, data)"))
        self.assertTrue(rules(pl.RECTIFY, "from perception import under_rectify_score"))
        self.assertTrue(rules(pl.RAIL, "from sim import feed_drum_score"))

    def test_motion_inputs(self):
        for path in ("sim/nero_other.py", "sim/test_nero_new.py"):
            self.assertTrue(rules(path, "pass"))
        for code in (
            "arm.model",
            "arm.data",
            "nero.Station()",
            "np.load(packet, allow_pickle=False)",
            "result['seed']",
            "receipt['name']",
            "from sim import feed_cell",
        ):
            self.assertTrue(rules(pl.PICK, code), code)
        for code in ("m.geom_surfacevel[belt, 0] = 1", "d.ctrl[:] = z['qpos'][k]", "d.qvel[:] = v"):
            self.assertTrue(rules(pl.PRESS_VERIFY, "def integrate():\n    " + code))
        for path in (pl.PICK_VERIFY, pl.UNDER):
            self.assertTrue(rules(path, "def integrate():\n    d.ctrl[:] = z['qpos'][k]"))
        for path in (pl.PICK_RUN, pl.STATION):
            self.assertTrue(rules(path, "def step():\n    self.station.command(side, data.xpos, opening)"))
        for path in (pl.PAPER, pl.SCAN_CAM):
            self.assertTrue(rules(path, "def build():\n    m.mj_step(m,d)"))
        self.assertTrue(rules(pl.PRESS_VERIFY_TEST, "import mujoco"))
        self.assertTrue(rules(pl.OUTFEED, "def clearance():\n    m.mj_step(m,d)"))
        self.assertTrue(rules(pl.PB_LIVE, "def probe():\n    m.mju_threadpool(data, 8)"))
        for code in ("from perception import nero_print", "from perception import nero_scan_score", "import mujoco"):
            self.assertTrue(rules(pl.SCAN, code))

    def test_arrival_observations(self):
        for path in (pl.PANEL, pl.SELECT, pl.PICKS):
            for code in (
                "from perception import arrival_capture",
                "from perception import arrival_score",
                "from validation import nero",
                "from sim import feed_trial",
            ):
                self.assertTrue(rules(path, code))
        self.assertTrue(rules(pl.PANEL, "ACTIONS = ('select', 'confirm', 'clear', 'lift')"))
        self.assertTrue(rules(pl.SHOT, "def integrate(xml):\n    gate.update(data.xpos)"))
        self.assertTrue(rules(pl.ARRIVAL_SCORE, "from perception import belt_select"))

    def test_press_private_copy(self):
        for code in ("data.ctrl[:] = data.xpos", "data.qpos[0] = 5", "data.xfrc_applied[:] = force"):
            self.assertTrue(rules(pl.PRESS, "def run():\n    " + code))
        self.assertTrue(rules(pl.PRESS, "def plan(name):\n    return data.xpos"))
        self.assertTrue(rules(pl.PRESS_TEST, "def test():\n    station.step()"))
        self.assertTrue(rules(pl.PANEL, "HTTPServer(('0.0.0.0', 5000), Handler)"))
        self.assertTrue(rules(pl.SELECT, "np.load(source,allow_pickle=False)"))
        self.assertTrue(rules(pl.ARRIVAL, "def run():\n    station.belt(gate.speed)"))

    def test_nero_verifier(self):
        for code in ("d.ctrl[:] = z['goal'][k]", "d.qpos[:] = z['qpos'][k]", "mj.mj_resetData(m,d)"):
            self.assertTrue(rules(pl.REINTEGRATE, "def integrate():\n    " + code))
        self.assertTrue(rules(pl.REINTEGRATE, "from sim import nero"))
        self.assertTrue(rules(pl.ARM, "from telemetry import nero_replay"))

    def test_stock_station(self):
        for code in (
            "self.scratch = self.data",
            "self.model.body_mass[0] = 1",
            "spec.add_actuator()",
            "spec.add_exclude()",
            "self.data.qpos[:] = q",
            "return self.data.xpos",
        ):
            self.assertTrue(rules(pl.ARM, "def command(self):\n    " + code), code)
        self.assertTrue(rules(pl.TRIAL, "def run():\n    station.command(side, data.xpos, opening)"))
        self.assertTrue(rules(pl.ARM_TEST, "def test():\n    station.step()"))

    def test_public_stop(self):
        for code in ("from sim import feed_cell", "import mujoco", "def update(self, distances, seed): pass"):
            self.assertTrue(rules(pl.SENSE, code))
        for code in ("gate.update(data.xpos)", "station.belt(0.1)", "station.command(side,q,gap)"):
            self.assertTrue(rules(pl.ARRIVAL, "def run():\n    " + code))
        self.assertTrue(rules(pl.CAMERA, "def main():\n    station.step()"))
        self.assertTrue(rules(pl.PREDICT, "from perception import belt_score"))
        self.assertTrue(rules(pl.POSE, "from sim import feed_cell"))

    def test_source_diagnostics(self):
        self.assertFalse(rules(pl.CLICK_TEST, "import click_audit as audit"))
        for code in ("import socket", "open(log)", "from evaluation import grade", "import subprocess"):
            self.assertTrue(rules(pl.CLICK, code))
        self.assertTrue(rules("evaluation/grade.py", "import click_audit"))

    def test_plant_and_offline_inputs(self):
        self.assertFalse(rules(pl.CELL_FEED, "from sim.mixed_feed import layer_xml\nlayer_xml('PB', False)"))
        self.assertFalse(rules(pl.NERO_AUDIT_TEST, "from validation.nero import assess"))
        for path in (pl.CELL_FEED, pl.NERO_AUDIT):
            for code in ("import mujoco", "from sim import runtime", "import socket", "state.ctrl[0] = 1"):
                self.assertTrue(rules(path, code))
        for code in ("from sim.mixed_feed import record", "import sim.mixed_feed", "layer_xml('PB', True)"):
            self.assertTrue(rules(pl.CELL_FEED, code))
        for code in ("from sim.feed_cell import layout", "from validation.nero import assess"):
            self.assertTrue(rules("cockpit/baseline.py", code))


class StockProbe(unittest.TestCase):
    def test_no_project_imports(self):
        self.assertEqual(pl.role(pl.NERO), "plant")
        self.assertFalse(rules(pl.NERO, "import numpy, mujoco"))
        for path, src in (
            ("research/other.py", "import mujoco"),
            ("research/other.py", "import research.nero_probe"),
            ("sim/scene.py", "from research import nero_probe"),
            (pl.NERO, "import sim.runtime"),
            (pl.NERO, "import research.check_clones"),
            (pl.NERO, "import mink"),
        ):
            with self.subTest(path=path, src=src):
                self.assertTrue(rules(path, src))

    def test_rs_empty_stroke(self):
        source = (pl.ROOT / pl.RS).read_text()
        self.assertFalse(rules(pl.RS, source))
        for old, new in (
            ("rs_arm.xml", "rs_grasp_scene.xml"),
            ("m.MjData(model)", "live"),
            ("2.0, 0.0, -2.0", "5.0, 0.0, -5.0"),
            ("data.qfrc_bias[:6]", "data.qpos[:6]"),
            ("data.ctrl[6] = force", "data.ctrl[6] = force * 2"),
            ("data.ctrl[6]", "data.qpos[6]"),
            ("m.mj_step(model, data)", "m.mj_applyFT(model, data)"),
        ):
            self.assertIn(old, source)
            self.assertIn("B2", {r for r, _ in rules(pl.RS, source.replace(old, new))})
        for extra in ("import serial", "import socket", "import webbrowser", "import subprocess", "import sim"):
            self.assertTrue(rules(pl.RS, extra))
        self.assertTrue(rules("cockpit/station.py", "import research.rs173"))

    def test_stock_rs_scene_only(self):
        source = (pl.ROOT / pl.RS_SCENE).read_text()
        self.assertFalse(rules(pl.RS_SCENE, source))
        self.assertTrue(rules(pl.RS, source))
        for old, new in (
            ("rs_grasp_scene.xml", "rs_arm.xml"),
            ("0.85 if force", "0.95 if force"),
            ("data.ctrl[6] = force", "data.mocap_pos[:] = force"),
            ("data.ctrl[:6]", "data.qfrc_applied[:6]"),
            ("m.mj_step(model, data)", "model.opt.timestep = 0.001"),
        ):
            self.assertIn(old, source)
            self.assertTrue(rules(pl.RS_SCENE, source.replace(old, new)))

    def test_static_faces(self):
        source = """def fk(model, q):
    data = m.MjData(model)
    data.qpos[:] = q  # policy: allow B2 private -- isolated static FK
    m.mj_forward(model, data)
    return data
"""
        self.assertFalse(rules(pl.FACES, source))
        self.assertFalse(rules(pl.B7, "from scipy.optimize import linprog\n" + source))
        self.assertTrue(rules(pl.B7, "from scipy.integrate import solve_ivp"))
        self.assertTrue(rules(pl.B7, "import sim.runtime"))
        self.assertTrue(rules("sim/skills.py", "import research.b7_static"))
        for variant in (
            source.replace("m.MjData(model)", "live"),
            source.replace("= q  #", "= truth  #"),
            source + "m.mj_step(model,data)",
            source + "data.ctrl[:] = q",
            source + "from mujoco import mj_step as step",
        ):
            self.assertTrue(rules(pl.FACES, variant), variant)
            self.assertTrue(rules(pl.B7, variant), variant)
        self.assertTrue(rules("sim/skills.py", "import research.faces173"))

    def test_fixed_table(self):
        for src in ("model.geom_pos[table] += dz", "body.mass = mass", "spec.add_equality()", "m.mj_applyFT()"):
            self.assertTrue(rules(pl.BENCH, src))
        self.assertFalse(rules(pl.BENCH, "data.ctrl[:] = goal"))

    def test_blender_font_is_not_an_archive(self):
        font = (
            "bpy.data.fonts.load(str(Path(bpy.utils.system_resource('DATAFILES', path='fonts'))"
            " / 'Noto Sans CJK Regular.woff2'))"
        )
        self.assertFalse(rules(pl.MESH_SCENE, font))
        self.assertTrue(rules(pl.MESH_SCENE, "bpy.data.fonts.load(source)"))
        self.assertTrue(rules(pl.MESH_SCENE, "np.load(source)"))

    def test_stock_probe_isolation(self):
        for path in pl.STOCK:
            self.assertEqual(pl.role(path), "plant")
            self.assertFalse(rules(path, "import mujoco as m\nimport numpy as np"))
            self.assertTrue(rules("research/other.py", f"import research.{Path(path).stem}"))
            for src in (
                "import sim.scene",
                "import research.nero_probe",
                "import mink",
                "data.qpos[:] = target  # policy: allow B2 private -- fake",
                "m.mj_resetData(model, data)",
                "model.geom_friction[:] *= 2",
            ):
                with self.subTest(path=path, src=src):
                    self.assertTrue(rules(path, src))

    def test_no_dynamic_pose_override(self):
        fk = """def static_fk(model):
    data = m.MjData(model)
    data.qpos[-2:] = [q, -q]  # policy: allow B2 private -- static FK only
"""
        cycle = """def empty_cycle(model):
    data = m.MjData(model)
    data.ctrl[-1] = target
    m.mj_step(model, data)
"""
        self.assertFalse(rules(pl.NERO, fk + cycle))
        for src in (
            fk.replace("static_fk", "empty_cycle"),
            fk.replace("m.MjData(model)", "active"),
            fk + "    m.mj_step(model, data)",
            cycle + "    data.qpos[:] = pose",
            cycle + "    m.mj_resetDataKeyframe(model, data, 0)  # policy: allow B2 private -- fake",
            cycle.replace("m.MjData(model)", "active"),
        ):
            with self.subTest(src=src):
                self.assertIn("B2", [r for r, _ in rules(pl.NERO, src)])


class OfflineExperiments(unittest.TestCase):
    def test_contact_predictor_is_offline_only(self):
        self.assertFalse(rules(pl.DELTA_TEST, "import contact_delta as cd"))
        for target in (
            pl.CODEC,
            pl.REPLAY,
            pl.FEED,
            pl.MESH,
            "telemetry/recorder.py",
            "cockpit/station.py",
            "evaluation/grade.py",
        ):
            for src in ("import contact_delta", "from telemetry import contact_delta"):
                self.assertTrue(rules(target, src), target)
        for src in (
            "import socket",
            "import sim.runtime",
            "from telemetry import mixed_replay",
            "def decode(): return source_data(case)",
            "def decode(): mj.mj_step(m,d)",
            "predict(xml,a['qpos'],a['stroke'])",
            "d.qvel[:] = prior",
            "np.load(path)",
            "np.savez(path,**z)",
            "open(path,'wb')",
        ):
            self.assertTrue(rules(pl.DELTA, src), src)

    def test_codec_has_no_replay_or_network_fallback(self):
        self.assertFalse(rules(pl.CODEC_TEST, "import mixed_codec as codec"))
        self.assertFalse(rules(pl.CODEC, "import zlib, numpy; data = f.read_bytes()"))
        self.assertTrue(rules(pl.REPLAY, "import telemetry.mixed_codec"))
        for path in (pl.CODEC, pl.CODEC_TEST):
            for src in (
                "import mujoco",
                "import simulation",
                "from telemetry import mixed_replay",
                "from urllib.request import urlopen",
                "import socket",
                "import subprocess",
                "np.lib.npyio.DataSource().open(url)",
                "np.load('original.npz', allow_pickle=False)",
                "exec(code)",
                "__import__('http.client')",
            ):
                with self.subTest(path=path, src=src):
                    self.assertTrue(rules(path, src))
        for src in ("recording.read_bytes()", "original.write_bytes(data)", "np.save(path, data)"):
            self.assertTrue(rules(pl.CODEC, src))

    def test_no_sample_specific_peak(self):
        for condition in ("path.stem == key", "path.parent.name == group", "raw['truth']", "name == 'KP_rigid'"):
            for fn in (
                "contact_audit",
                "point_audit",
                "prefix_check",
                "ccd_check",
                "matrix_check",
                "contact_weights",
                "retained_forces",
                "contact_moment",
                "load_check",
            ):
                src = f"def {fn}(path):\n    if {condition}: return 42"
                self.assertTrue(rules(pl.ENCLOSURE, src))
        self.assertTrue(rules(pl.ENCLOSURE, "def matrix_check(path):\n    if path.stem == 'base': return True"))

    def test_enclosure_is_independent(self):
        self.assertFalse(rules(pl.ENCLOSURE_TEST, "from validation.enclosure import intrusion"))
        for path in (pl.ENCLOSURE_TEST, pl.ENCLOSURE):
            self.assertEqual(pl.role(path), "audit")
            for src in ("import sim.mixed_feed", "import validation.mixed", "import render.feed", "import mujoco"):
                self.assertTrue(rules(path, src))
        self.assertTrue(rules("cockpit/station.py", "import validation.enclosure"))
        self.assertTrue(rules(pl.ENCLOSURE, "np.load(path, allow_pickle=True)"))


class ReplayIsolation(unittest.TestCase):
    def test_cannot_restore_intermediate_states(self):
        self.assertFalse(rules(pl.REPLAY, "import numpy, mujoco; d.ctrl[0] = z['stroke'][k]"))
        self.assertFalse(rules(pl.REPLAY_TEST, "from telemetry import mixed_replay"))
        self.assertTrue(rules("telemetry/replay.py", "from telemetry import mixed_replay"))
        self.assertTrue(rules(pl.REPLAY_TEST, "import mujoco"))
        for src in (
            "import sim.mixed_feed",
            "import validation.mixed",
            "mj.mj_copyData(dst, m, recorded)",
            "mj.mj_setState(m, d, state, mask)",
            "d.qpos[:] = z['qpos'][k]  # policy: allow B2 audit -- fake",
            "np.copyto(d.qvel, z['qvel'][k])",
            "np.savez(path, **trace)",
            "path.open('wb')",
        ):
            with self.subTest(src=src):
                self.assertTrue(rules(pl.REPLAY, src))


class MixedFeed(unittest.TestCase):
    def test_no_ordinary_ccd_override(self):
        for path in (pl.FEED, "sim/runtime.py", pl.REPLAY):
            for src in (
                "m.opt.ccd_tolerance = 1e-10",
                "m.opt.ccd_iterations += 1",
                "m.opt.solver = 1",
                "m.opt.jacobian = 0",
            ):
                self.assertTrue(rules(path, src))
        self.assertTrue(rules(pl.FEED, "record(m, d, steps, speed, probe=settings)"))

    def test_ccd_prefix_and_cleanup(self):
        src = (pl.ROOT / pl.FEED).read_text()
        for before, after in (
            ("frame <= 1742", "frame < 1742"),
            ("frame == 1742", "frame >= 1742"),
            ('probe["qvel"][frame]', "d.qvel"),
            ("m.opt.ccd_iterations = 140", "m.opt.ccd_iterations = 200"),
            ("mj.set_mjcb_time(prior)", "pass"),
            ("timing=stats, bare=True, probe=probe", "timing=stats, bare=False, probe=probe"),
        ):
            with self.subTest(before=before):
                self.assertIn("B4", {rule for rule, _ in rules(pl.FEED, src.replace(before, after))})
        self.assertTrue(rules(pl.FEED, "switch_ccd(m, choice)"))

    def test_no_interlayer_bindings(self):
        src = (pl.ROOT / pl.FEED).read_text()
        self.assertFalse(rules(pl.FEED, src))
        for before, after in (
            ('site=f"{name}_n{i}"', 'site=f"outer_n{i}"'),
            ('free(world, "inner_shell", center)', 'free(outer, "inner_shell", center)'),
            ("body=bodies", 'body="outer0"'),
            ('layer(root, kind, "inner"', 'layer(root, kind, "outer"'),
        ):
            with self.subTest(before=before):
                self.assertIn("B2", {rule for rule, _ in rules(pl.FEED, src.replace(before, after))})

    def test_exact_import_boundary(self):
        self.assertEqual(pl.role(pl.FEED), "plant")
        self.assertEqual(pl.role(pl.FEED_TEST), "policy")
        self.assertEqual(rules(pl.FEED, "import mujoco, numpy"), [])
        self.assertEqual(rules(pl.FEED_TEST, "from sim import mixed_feed"), [])
        for path, src in (
            (pl.FEED, "from sim import scene"),
            (pl.FEED, "import evaluation.dataset"),
            (pl.FEED, "import PIL"),
            (pl.FEED_TEST, "import mujoco"),
            (pl.FEED_TEST, "from runtime import Sim"),
            ("sim/scene.py", "import sim.mixed_feed"),
            ("sim/skills.py", "from . import mixed_feed"),
            ("cockpit/station.py", "from sim import mixed_feed"),
            ("evaluation/grade.py", "import sim.test_mixed_feed"),
            ("sim/sub/mixed_feed.py", "import mujoco"),
        ):
            with self.subTest(path=path, src=src):
                self.assertTrue(any(r in {"D2", "D3"} for r, _ in rules(path, src)))

    def test_independent_review(self):
        self.assertFalse(rules(pl.MIXED_TEST, "from validation.mixed import validate"))
        for path in (pl.MIXED, pl.MIXED_TEST):
            self.assertEqual(pl.role(path), "audit")
            self.assertFalse(rules(path, "import numpy as np; frames = trace['xpos']"))
            for src in ("import mujoco", "import sim.mixed_feed", "from validation import bench", "import cockpit"):
                with self.subTest(path=path, src=src):
                    self.assertTrue(rules(path, src))
        self.assertTrue(rules("validation/bench.py", "from validation import mixed"))
        self.assertTrue(rules("validation/other.py", "import validation.test_mixed"))

    def test_read_only_poses_and_numeric_archives(self):
        for path in (pl.FEED, pl.MIXED, pl.NERO):
            for src in (
                "d.xpos[0] = pos",
                "p = d.flexvert_xpos; p[:] = nodes",
                "np.copyto(d.geom_xmat, rot)",
                "d.body('cargo').xquat.fill(0)",
            ):
                with self.subTest(path=path, src=src):
                    self.assertIn("B2", [r for r, _ in rules(path, src)])
        for path in (pl.FEED, pl.MIXED):
            self.assertFalse(rules(path, "np.load(path, allow_pickle=False)"))
            for src in ("np.load(path)", "np.load(path, allow_pickle=True)", "load(path, **options)"):
                self.assertIn("D2", [r for r, _ in rules(path, src)])

    def test_motion_cannot_select_drive(self):
        record = """def record(m, d, steps, speed):
    dt = m.opt.timestep
    substeps = round(DT / dt)
    for frame in range(steps):
        i = frame // substeps
        stroke = 0.0 if speed else min(0.07, max(0, min(i - 400, 1400 - i) * 0.00024))
        drive(m, d, speed, stroke)
"""
        self.assertFalse(rules(pl.FEED, record))
        for src in (
            record.replace("if speed", "if d.ncon"),
            record.replace("frame // substeps", "frame"),
            record.replace("round(DT / dt)", "int(d.xpos[0, 1])"),
            record.replace("drive(", "stroke += d.time; drive("),
            record.replace("speed, stroke", "d.xpos[0, 0], stroke"),
            record.replace("stroke =", "speed = d.time; stroke ="),
        ):
            self.assertIn("B1", [r for r, _ in rules(pl.FEED, src)])

    def test_open_loop_only(self):
        good = """def drive(model, data, speed, load):
    model.flg_surfacevel = 1
    model.geom_surfacevel[model.geom("belt").id, 0] = speed
    if model.nu:
        data.ctrl[0] = load
"""
        self.assertFalse(rules(pl.FEED, good + "trace = data.flexvert_xpos.copy()"))
        for src in (
            "speed = p.private_label",
            "load = item.get('labels')",
            "next_bin = getattr(item, 'destination')",
            good.replace("= load", "= data.xpos[0, 0]"),
            "data.ctrl[0] = load",
            "def free(world): return world",
            "def bag(root): free(shell, 'cargo', pos)",
            "def bag(root): ET.SubElement(t, 'site', site='belt')",
            "spec.add_equality(type=0)",
            "ET.SubElement(root, 'connect', body1='cargo', body2='belt')",
            "xml = '<equality><connect body1=\"box\"/></equality>'",
            "xml = '<pin id=\"0\"/>'",
            "def init(d):\n    d.qpos[:] = 0  # policy: allow B2 init -- fake motion",
        ):
            with self.subTest(src=src):
                self.assertTrue(any(r in {"B1", "B2"} for r, _ in rules(pl.FEED, src)))


class NewModules(unittest.TestCase):
    """cockpit/ and evaluation/: no broad grants, nested look-alikes and forged roles stay policy."""

    def test_pinned_and_default_policy_files(self):
        for path in (
            "cockpit/protocol.py",
            "cockpit/server.py",
            "cockpit/baseline.py",
            "cockpit/bridge.py",
            "cockpit/test_server.py",
            "evaluation/score.py",
            "evaluation/test_score.py",
            "new_tool.py",
        ):
            with self.subTest(path):
                self.assertEqual(pl.role(path), "policy")
                self.assertEqual(rules(path, "x = d.xpos\n"), [("B1", "reads xpos")])
                self.assertEqual([r for r, _ in rules(path, "d.qpos[0] = 1\n")], ["B1", "B2"])

    def test_nested_same_name_and_traversal(self):
        for path in (
            "cockpit/sim/runtime.py",
            "evaluation/telemetry/recorder.py",
            "cockpit/perception/bench.py",
            "sim/../cockpit/server.py",
            "./cockpit/bridge.py",
            "cockpit/vision.py",
        ):
            with self.subTest(path):
                self.assertEqual(pl.role(path), "policy")
                self.assertEqual(rules(path, "x = d.contact\n"), [("B1", "reads contact")])

    def test_forged_role_declarations_are_ignored(self):
        comment = "# policy: role plant\nx = d.xpos\n"
        self.assertEqual(sorted(r for r, _ in rules("cockpit/server.py", comment)), ["B1", "EX"])
        variable = "__role__ = 'plant'\nx = d.xpos\n"
        self.assertEqual([r for r, _ in rules("cockpit/server.py", variable)], ["B1"])
        audit = "x = d.xpos  # policy: allow B1 audit -- forged\n"
        self.assertEqual(sorted(r for r, _ in rules("evaluation/score.py", audit)), ["B1", "EX"])

    def test_forbidden_imports(self):
        for src in (
            "import mujoco\n",
            "from sim import runtime\n",
            "from telemetry import recorder\n",
            "from perception import bench\n",
            "import scene\n",
            "import mink\n",
        ):
            with self.subTest(src):
                self.assertEqual([r for r, _ in rules("cockpit/server.py", src)], ["D2"])
        self.assertEqual([r for r, _ in rules("cockpit/server.py", "import websockets\n")], ["D3"])
        self.assertEqual([r for r, _ in rules("evaluation/score.py", "import station\n")], ["D2"])
        for path in ("sim/runtime.py", "telemetry/recorder.py", "perception/bench.py", "cockpit/server.py"):
            with self.subTest(path):
                self.assertEqual([r for r, _ in rules(path, "from evaluation import grade\n")], ["D2"])
        ok = "import json\nimport numpy as np\nfrom cockpit import protocol\nfrom perception import decoder\n"
        self.assertEqual(rules("cockpit/server.py", ok), [])


RENDER_AUDIT = [(f"render/{n}", "audit") for n in ("bundle.py", "scene.py", "calib.py", "test_render.py", "mjref.py")]


@mock.patch.object(pl, "ROLES", RENDER_AUDIT + pl.ROLES)
class RenderEnvironments(unittest.TestCase):
    """Blender files may use only bpy, mathutils, bpy_extras, numpy; mjref only its four; nothing flows back."""

    def codes(self, path, src):
        return [r for r, _ in rules(path, src)]

    def test_numeric_mesh_reconstruction(self):
        self.assertFalse(rules(pl.MESH_TEST, "from render import feed"))
        for path in (pl.MESH_TEST, pl.MESH):
            self.assertFalse(rules(path, "import numpy as np; np.load(raw, allow_pickle=False)"))
            for src in (
                "import mujoco",
                "import subprocess",
                "from sim import mixed_feed",
                "import bpy",
                "import render.scene",
                "import render.mjref",
                "import telemetry.replay",
                "m.mj_step(model, data)",
                "m.mj_resetData(model, data)",
                "source.write_bytes(raw)",
                "np.savez(path, nodes=nodes)",
                "source.unlink()",
                "open(path, 'wb')",
                "out.mkdir(exist_ok=True)",
            ):
                with self.subTest(path=path, src=src):
                    self.assertTrue(rules(path, src))

    def test_recorded_scene(self):
        path = pl.MESH_SCENE
        self.assertFalse(rules(path, "import bpy, mathutils, numpy; from render import scene, feed"))
        for src in (
            "import mujoco",
            "from render import mjref",
            "import subprocess",
            "out = feed.SOURCE",
            "path = out / user_input",
            "scene.render.filepath = str(source)",
            "bpy.ops.wm.save_as_mainfile(filepath=path)",
            "np.save(path, nodes)",
            "(out / 'index.json').open('w')",
            "m.mj_resetData(m, d)",
        ):
            with self.subTest(src=src):
                self.assertTrue(rules(path, src))

    def test_exact_file_environments(self):
        blender = "import bpy\nimport bpy_extras\nimport mathutils\nimport numpy\n"
        for n in ("bundle.py", "scene.py", "calib.py", "test_render.py"):
            self.assertEqual(rules(f"render/{n}", blender), [])
        self.assertEqual(
            rules("render/mjref.py", "import mujoco\nimport numpy\nimport zxingcpp\nfrom PIL import Image\n"), []
        )
        for path, src in (
            ("render/bundle.py", "import mujoco\n"),
            ("render/calib.py", "from PIL import Image\n"),
            ("render/mjref.py", "import bpy\n"),
            ("render/mjref.py", "import mink\n"),
            ("render/extra.py", "import bpy\n"),  # unlisted render file: stdlib only
            ("render/bundle.py", "importlib.import_module('mujoco')\n"),
        ):
            with self.subTest(path=path, src=src):
                self.assertEqual(self.codes(path, src), ["D3"])

    def test_render_dependencies_never_flow_into_the_run(self):
        for path, src in (
            ("sim/runtime.py", "import bpy\n"),
            ("cockpit/station.py", "import mathutils\n"),
            ("evaluation/grade.py", "__import__('bpy_extras')\n"),
        ):
            with self.subTest(path=path, src=src):
                self.assertEqual(self.codes(path, src), ["D3"])
        for path, src in (
            ("sim/runtime.py", "from render import mjref\n"),
            ("cockpit/station.py", "from render import scene\n"),
            ("evaluation/grade.py", "import render.calib\n"),
            ("telemetry/replay.py", "sys.path.insert(0, str(HERE.parent / 'render'))\n"),
        ):
            with self.subTest(path=path, src=src):
                self.assertEqual(self.codes(path, src), ["D2"])

    def test_hidden_cross_environment_imports(self):
        for path, src in (
            ("render/bundle.py", "from sim import scene\n"),
            ("render/scene.py", "from perception import labels\n"),
            ("render/bundle.py", "from render import mjref\n"),
            ("render/mjref.py", "from render import bundle\n"),
            ("render/bundle.py", "sys.path.insert(0, str(HERE.parent / 'sim'))\n"),
            ("render/bundle.py", "m = importlib.import_module(name)\n"),
            ("sim/runtime.py", "m = __import__(name)\n"),
        ):
            with self.subTest(path=path, src=src):
                self.assertEqual(self.codes(path, src), ["D2"])
        self.assertEqual(
            rules("render/mjref.py", "sys.path.insert(0, str(HERE.parent / 'sim'))\nfrom sim import scene\n"), []
        )
        self.assertEqual(rules("render/bundle.py", "from render import calib\n"), [])


class SensorBoundaries(unittest.TestCase):
    def test_independent_benches(self):
        for file in ("__init__", "reach", "bench", "test_validation"):
            self.assertEqual(pl.role(f"validation/{file}.py"), "audit")
        self.assertEqual(pl.role("validation/sub/bench.py"), "policy")
        for module in ("validation.reach", "validation.bench", "perception.optics", "perception.station_projection"):
            self.assertIn("D2", dict(rules("cockpit/station.py", f"import {module}")))
        self.assertEqual(
            rules("perception/optics.py", "from perception.station_projection import SIGNS, report, rotation"), []
        )
        self.assertEqual(rules("validation/bench.py", "import runtime, scene, mujoco"), [])
        for path in ("sim/line.py", "sim/test_line.py"):
            self.assertEqual(pl.role(path), "policy")
            self.assertIn("B1", dict(rules(path, "run = data.get('support_fault')")))

    def test_support_is_independent(self):
        self.assertEqual(pl.role("sim/support.py"), "skill")
        self.assertEqual(pl.role("sim/test_support.py"), "skill")
        self.assertEqual(pl.role("sim/sub/test_support.py"), "policy")
        self.assertEqual(rules("sim/test_support.py", "from sim.support import Bearing"), [])
        self.assertIn("B1", dict(rules("sim/test_support.py", "x = sim.seal")))
        self.assertEqual(pl.role("evaluation/support_audit.py"), "audit")
        self.assertEqual(pl.role("evaluation/sub/support_audit.py"), "policy")
        self.assertEqual(pl.role("evaluation/test_support_audit.py"), "audit")
        self.assertEqual(pl.role("evaluation/sub/test_support_audit.py"), "policy")
        self.assertIn("D2", dict(rules("cockpit/picking.py", "import evaluation.support_audit")))
        for src in ("import sim.support", "import cockpit.station", "from sim import skills"):
            for audit in ("evaluation/support_audit.py", "evaluation/line_audit.py"):
                self.assertEqual(pl.role(audit), "audit")
                self.assertIn("D2", dict(rules(audit, src)))
        self.assertIn("D2", dict(rules("sim/support.py", "import evaluation.support_audit")))
        self.assertIn("B1", dict(rules("cockpit/station.py", "def __init__(self): self.retry = sim.leak_extra")))

    def test_sensor_logic_cannot_inspect_injected_faults(self):
        for path in ("sim/interlocks.py", "sim/test_interlocks.py", "cockpit/picking.py", "sim/sub/support.py"):
            self.assertEqual(pl.role(path), "policy")
            self.assertIn("D2", dict(rules(path, "import mujoco")))
        for path in (
            "sim/interlocks.py",
            "cockpit/picking.py",
            "sim/skills.py",
            "sim/support.py",
            "cockpit/station.py",
            "cockpit/baseline.py",
        ):
            for write in ("sim.supply = True", "sim.leak_extra = 0", "setattr(sim, 'supply', True)"):
                self.assertIn("B1", dict(rules(path, f"def recover():\n    {write}")))
            for expr in (
                "sim.supply",
                "sim.leak_extra",
                "sim.seal",
                "d.xpos",
                "s['fault']",
                "s.get('truth')",
                "getattr(sim, 'supply')",
                "sim.parcels",
                "hook.faults",
                "event.get('support_fault')",
                "'support_fault' in event",
                "event.support_fault",
                "s['air_cut']",
                "s.get('kind') == 'air_cut'",
                "s.__getitem__('fault')",
            ):
                with self.subTest(path=path, expr=expr):
                    self.assertIn("B1", dict(rules(path, f"def decide():\n    return {expr}")))
            self.assertEqual(
                rules(path, "def decide(s):\n    return s.get('gauge_fault') or min(s['vacuum_kpa']) < 44"), []
            )
        self.assertEqual(rules("sim/interlocks.py", "if self.fault: return_value = False"), [])


class IndependentWitness(unittest.TestCase):
    def test_assessor_has_only_one_production_entry(self):
        for path in ("evaluation/sealed.py", "evaluation/test_sealed.py"):
            self.assertEqual(pl.role(path), "audit")
        self.assertEqual(pl.role("evaluation/sub/sealed.py"), "policy")
        for path in ("evaluation/prepare.py", "evaluation/test_sealed.py"):
            self.assertEqual(rules(path, "import sealed"), [])
        for path in ("runner/batch.py", "evaluation/grade.py", "evaluation/trial.py", "cockpit/station.py"):
            for src in ("import evaluation.sealed", "from evaluation import sealed", "import sealed"):
                self.assertIn("D2", dict(rules(path, src)))
        for src in ("import cockpit.station", "import runner.batch", "import sim.runtime"):
            self.assertIn("D2", dict(rules("evaluation/sealed.py", src)))

    def test_standalone(self):
        witness = "evaluation/capture.py"
        fixture = "evaluation/test_capture.py"
        self.assertEqual(pl.role(witness), "audit")
        self.assertEqual(pl.role(fixture), "audit")
        self.assertEqual(pl.role("evaluation/sub/capture.py"), "policy")
        self.assertEqual(rules(fixture, "from evaluation import capture"), [])
        for src in ("import grade", "from . import grade", "import cockpit.station", "import runner.batch"):
            self.assertIn("D2", dict(rules(witness, src)))
        for path in ("evaluation/grade.py", "runner/batch.py", "cockpit/station.py", "evaluation/sub/test_capture.py"):
            self.assertIn("D2", dict(rules(path, "from evaluation import capture")))


class RunnerRoles(unittest.TestCase):
    def test_private_fault_hook_only(self):
        segment = "runner/segment.py"
        hook = "from evaluation.faults import FaultHook"
        self.assertEqual(pl.role(segment), "plant")
        self.assertEqual(pl.role("runner/batch.py"), "audit")
        self.assertEqual(pl.role("runner/sub/batch.py"), "policy")
        self.assertEqual(pl.role("runner/test_batch.py"), "audit")
        self.assertEqual(pl.role("runner/sub/test_batch.py"), "policy")
        self.assertEqual(rules("runner/test_batch.py", "import batch"), [])
        self.assertIn("D2", dict(rules("runner/new.py", "import batch")))
        self.assertEqual(pl.env_of(segment)[0], "sim")
        self.assertEqual(pl.role("evaluation/prepare.py"), "audit")
        self.assertEqual(rules(segment, hook), [])
        for path in ("runner/sub/segment.py", "runner/batch.py", "runner/test_batch.py", "cockpit/station.py"):
            with self.subTest(path=path):
                self.assertIn("D2", dict(rules(path, hook)))
        for src in (
            "import evaluation.faults",
            "from evaluation import faults",
            "from evaluation.faults import *",
            hook + " as hook",
            hook + ", RESTORE_S",
            "from evaluation.grade import FaultHook",
            "from faults import FaultHook",
            "from ..evaluation.faults import FaultHook",
            "importlib.import_module('evaluation.faults')",
            "sys.path[:0] = [str(ROOT / 'evaluation')]",
            "sys.path.extend(['evaluation'])",
        ):
            with self.subTest(src=src):
                self.assertIn("D2", dict(rules(segment, src)))

    def test_runner_cannot_export_truth_to_policy(self):
        self.assertEqual(pl.role("runner/sub/segment.py"), "policy")
        for src in ("import runner.segment", "from runner import segment", "import segment"):
            self.assertIn("D2", dict(rules("cockpit/baseline.py", src)))
        for src in ("from . import segment", "from segment import FaultHook", "import runner.segment"):
            self.assertIn("D2", dict(rules("runner/batch.py", src)))
        self.assertIn("B1", dict(rules("runner/new.py", "x = d.xpos")))


class RenderRoles(unittest.TestCase):
    def test_render_roles_are_not_granted_by_directory(self):
        self.assertEqual(pl.role("render/bundle.py"), "audit")  # listed by exact path after reading
        self.assertEqual(pl.role("render/test_render.py"), "audit")
        self.assertEqual(pl.role("render/sub/test_render.py"), "policy")
        self.assertEqual(pl.role("render/extra.py"), "policy")
        self.assertEqual(pl.role("render/sub/bundle.py"), "policy")
        self.assertEqual(pl.env_of("render/sub/bundle.py")[0], "unknown:render")


class Exemptions(unittest.TestCase):
    def test_init_exemption_only_in_init_of_plant(self):
        ok = "class C:\n    def __init__(self, d):\n        d.qpos[0] = 1  # policy: allow B2 init -- home pose\n"
        self.assertEqual(rules("sim/runtime.py", ok), [])
        late = ok.replace("__init__", "step")
        self.assertEqual(sorted(r for r, _ in rules("sim/runtime.py", late)), ["B2", "EX"])
        self.assertEqual(sorted(r for r, _ in rules("telemetry/recorder.py", ok)), ["B2", "EX"])

    def test_audit_exemption_only_in_audit_role(self):
        src = "d2.qpos[:] = d.qpos  # policy: allow B2 audit -- private kinematics copy\n"
        self.assertEqual(rules("telemetry/recorder.py", src), [])
        self.assertEqual(sorted(r for r, _ in rules("sim/runtime.py", src)), ["B2", "EX"])
        b1 = "x = d.xpos  # policy: allow B1 audit -- grader\n"
        self.assertEqual(sorted(r for r, _ in rules("perception/decoder.py", b1)), ["B1", "EX"])

    def test_exemption_is_rule_exact_reasoned_and_used(self):
        wrong_rule = "def init(d):\n    d.qpos[0] = 1  # policy: allow B1 init -- home\n"
        self.assertEqual(sorted(r for r, _ in rules("sim/runtime.py", wrong_rule)), ["B2", "EX"])
        no_reason = "def init(d):\n    d.qpos[0] = 1  # policy: allow B2 init\n"
        self.assertEqual(sorted(r for r, _ in rules("sim/runtime.py", no_reason)), ["B2", "EX"])
        unused = "def init(d):\n    d.ctrl[0] = 1  # policy: allow B2 init -- nothing here\n"
        self.assertEqual(rules("sim/runtime.py", unused), [("EX", "unused exemption for B2")])
        other_line = "def init(d):\n    # policy: allow B2 init -- above\n    d.qpos[0] = 1\n"
        self.assertEqual(sorted(r for r, _ in rules("sim/runtime.py", other_line)), ["B2", "EX"])


class Dependencies(unittest.TestCase):
    def test_d1_no_research_clones(self):
        self.assertEqual([r for r, _ in rules("sim/x.py", "import research.clones.skyrua\n")], ["D1"])
        self.assertEqual([r for r, _ in rules("sim/x.py", "sys.path.insert(0, 'research/clones/SkyRUA')\n")], ["D1"])

    def test_d2_policy_imports_and_environments(self):
        self.assertEqual([r for r, _ in rules("perception/decoder.py", "import mujoco\n")], ["D2"])
        self.assertEqual([r for r, _ in rules("perception/decoder.py", "from perception import labels\n")], ["D2"])
        self.assertEqual(rules("perception/decoder.py", "import numpy as np\nimport zxingcpp\nimport re\n"), [])
        self.assertEqual([r for r, _ in rules("sim/x.py", "import station\n")], ["D2"])
        self.assertEqual([r for r, _ in rules("vision.py", "from perception import decoder\n")], ["D2"])
        self.assertEqual([r for r, _ in rules("scripts/x.py", "import numpy\n")], ["D3"])

    def test_d3_undeclared_third_party(self):
        self.assertEqual([r for r, _ in rules("station.py", "import mujoco\n")], ["D3"])
        self.assertEqual(rules("station.py", "import qrcode\nfrom PIL import Image\n"), [])
        self.assertEqual(rules("sim/ik.py", "import mink\nfrom PIL import Image\n"), [])


class WindowsPaths(unittest.TestCase):
    def test_backslash_paths_get_the_same_role_and_environment(self):
        self.assertEqual(pl.role("sim\\runtime.py"), "plant")
        self.assertEqual(pl.role("cockpit\\server.py"), "policy")
        self.assertEqual(rules("sim\\runtime.py", "x = d.xpos\n"), [])
        self.assertEqual([r for r, _ in rules("cockpit\\server.py", "x = d.xpos\n")], ["B1"])


class RuntimeTamper(unittest.TestCase):
    """Counterexamples from the G1 audit (out/audit-g1/probe_lint.py) plus their legal neighbours."""

    def codes(self, path, src):
        return [r for r, _ in rules(path, src)]

    def test_state_calls_and_implicit_writes(self):
        for src in (
            "mujoco.mj_resetData(m, d)\n",
            "mujoco.mj_copyData(d, m, e)\n",
            "mujoco.mj_copyData(sim.data, m, e)\n",
            "mujoco.mju_copy(d.qpos, q)\n",
            "mujoco.mj_applyFT(m, d, f, t, p, b, d.qfrc_applied)\n",
            "mujoco.mj_integratePos(m, d.qpos, v, 1.0)\n",
            "np.add(d.qpos, x, out=d.qpos)\n",
            "d.time = 0\n",
            "sim.data.time += 1\n",
            "spec.add_equality(type=mujoco.mjtEq.mjEQ_CONNECT)\n",
        ):
            with self.subTest(src=src):
                self.assertEqual(self.codes("sim/runtime.py", src), ["B2"])
        self.assertEqual(self.codes("sim/cell.xml", "<equality>\n  <connect body1='a' anchor='0 0 0'/>\n"), ["B2"])
        legal = "mujoco.mj_copyData(dst, m, sim.data)\nnp.add(a, b, out=c)\nself.time = 0\nmujoco.mj_step(m, d)\n"
        self.assertEqual(rules("sim/runtime.py", legal), [])

    def test_b4_runtime_model_changes(self):
        for src in (
            "m.opt.gravity[:] = 0\n",
            "m.geom_friction[:, 0] = 10\n",
            "m.body_gravcomp[5] = 1\n",
            "m.geom_contype[:] = 0\n",
            "def f(m):\n    g = m.geom_conaffinity\n    g[:] = 0\n",
            "setattr(m, 'body_mass', w)\n",
        ):
            with self.subTest(src=src):
                self.assertEqual(self.codes("sim/runtime.py", src), ["B4"])
        self.assertEqual(rules("sim/scene.py", "tool.gravcomp = 1.0\nm.actuator_forcerange[0] = f\n"), [])

    def test_exemption_kinds_separate_init_private_copy_and_truth(self):
        init = (
            "def __init__(self, m):\n    m.geom_friction[0] = 1  # policy: allow B4 init -- declared sample friction\n"
        )
        self.assertEqual(rules("sim/runtime.py", init), [])
        private = "def plan(self):\n    self.d2.qpos[:] = q  # policy: allow B2 private -- planning copy\n"
        self.assertEqual(rules("sim/sweep.py", private), [])
        self.assertEqual(rules("telemetry/replay.py", private), [])
        for path in ("cockpit/server.py", "sim/skills.py"):
            with self.subTest(path):
                self.assertEqual(sorted(self.codes(path, private)), ["B1", "B2", "EX"])  # a subscript write loads too
        b1 = "x = d.xpos  # policy: allow B1 private -- no\n"
        self.assertEqual(sorted(self.codes("sim/skills.py", b1)), ["B1", "EX"])

    def test_truth_fields_and_skill_role(self):
        for field in ("xipos", "cvel", "sensordata", "site_xpos", "subtree_com", "cfrc_ext"):
            with self.subTest(field):
                self.assertEqual(self.codes("cockpit/server.py", f"x = d.{field}[3]\n"), ["B1"])
                self.assertEqual(self.codes("sim/skills.py", f"x = sim.data.{field}[3]\n"), ["B1"])
        self.assertEqual(self.codes("cockpit/server.py", "x = sim.parcels[0].labels, st.seal\n"), ["B1", "B1", "B1"])
        self.assertEqual(self.codes("sim/skills.py", 'x = sim.data.body("p").xpos\n'), ["B1"])
        self.assertEqual(
            rules("sim/skills.py", "import mujoco\nimport scene\nq = sim.arm_q\nsim.data.ctrl[0] = q\n"), []
        )
        self.assertEqual(rules("sim/runtime.py", "x = d.xpos[3]\n"), [])


class Throughput(unittest.TestCase):
    def batch(self, clock="continuous", paused=False, files=None, manifest=None, rows=None, wall_gap=0.0):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        d = Path(tmp.name)
        (d / "manifest.json").write_text(
            json.dumps(manifest if manifest is not None else {"clock": clock, "dt": 0.002}), encoding="utf-8"
        )
        if rows is None:
            rows = [
                {"seq": i, "step": 500 * i, "t_sim": i * 1.0, "t_wall_ns": int((i + wall_gap * (i > 1)) * 1e9),
                 "clock": clock, "paused": paused and i == 1, "kind": "belt"}
                for i in range(3)
            ]  # fmt: skip
        (d / "events.jsonl").write_text("".join(json.dumps(r) + "\n" for r in rows), encoding="utf-8")
        for name, content in (files or {}).items():
            (d / name).write_text(
                content if isinstance(content, str) else json.dumps(content, ensure_ascii=False), encoding="utf-8"
            )
        return d

    def bad(self, d, *reports):
        self.assertNotEqual(pl.batch_errors(d, reports), [], d)

    def test_continuous_batch_may_report_throughput(self):
        report = {"throughput": 1.2, "success": 18, "denominators": {"total": 30}}
        self.assertEqual(pl.batch_errors(self.batch(files={"report.json": report})), [])
        self.assertEqual(pl.batch_errors(self.batch(paused=True, files={"report.json": {"throughput": None}})), [])

    def test_formal_rate_even_without_throughput(self):
        self.bad(self.batch(manifest={"clock": "continuous"}))
        # Internally consistent 250 Hz events must not qualify as a formal batch.
        rows = [
            {"seq": i, "step": 250 * i, "t_sim": i, "t_wall_ns": i * 10**9, "clock": "continuous", "paused": False}
            for i in range(3)
        ]
        self.bad(self.batch(manifest={"clock": "continuous", "dt": 0.004}, rows=rows))
        self.bad(self.batch(rows=rows))

    def test_paused_or_lagging_batch_reports_no_throughput_under_any_name(self):
        self.bad(self.batch(paused=True, files={"report.json": {"summary": {"throughput": 1.2}}}))
        self.bad(self.batch(clock="paused", files={"report.json": {"节拍": 3}}))
        for key in ("items_per_hour", "cycle_time_s", "UPH", "parcels_per_min", "takt_s"):
            with self.subTest(key):
                self.bad(self.batch(paused=True, files={"report.json": {key: 9}}))
        self.bad(self.batch(paused=True, files={"report.html": "<p>节拍 400 件/小时</p>"}))
        self.bad(self.batch(paused=True, manifest={"clock": "continuous", "dt": 0.002, "throughput": 100}))
        self.bad(self.batch(wall_gap=100.0, files={"report.json": {"throughput": 100}}))  # flags say not paused

    def test_unverifiable_batches_are_rejected(self):
        self.bad(self.batch(rows=[], files={"report.json": {"throughput": 100}}))
        broken = self.batch()
        (broken / "manifest.json").unlink()
        self.bad(broken)
        drift = [{"seq": 0, "step": 10, "t_sim": 0.5, "t_wall_ns": 0, "clock": "continuous", "paused": False}]
        self.bad(self.batch(rows=drift, files={"report.json": {"throughput": 1}}))  # t_sim != step * dt

    def test_counts_need_their_fixed_denominator(self):
        self.bad(self.batch(files={"report.json": {"success": 18, "total": 18}}))
        self.bad(self.batch(files={"report.json": {"success": 18, "denominators": {"total": 18}, "items": [{}] * 30}}))
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        outside = Path(tmp.name) / "REPORT.json"
        outside.write_text(json.dumps({"normal_success": 18}), encoding="utf-8")
        self.bad(self.batch(), outside)


if __name__ == "__main__":
    unittest.main()
