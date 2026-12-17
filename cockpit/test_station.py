"""Station bridge on the real MuJoCo cell (audit role: builds truth to grade the bridge).

Needs the simulator, about 75 s wall at low priority:
    nice -n 10 sim/.venv/bin/python -m unittest -v cockpit.test_station

Scenario on one batch, paced at 2x real time (unpaced, every 10 Hz frame would be stale).
Item 1 and item 2 carry the same code, item 3 has no label.
Checked: duplicate click, a command queued behind "item done" is dropped, a decode finishing after its item closed
never shows in the next item, frames and item_seq from a closed item are refused, a wrong outlet is executed for
real, an unlabelled item after a labelled one shows no carried-over text, emergency stop mid-skill, refusal while
stopped, reset voids every earlier frame, telemetry and ops log carry item and batch boundaries with matching hashes,
and the observation never names a parcel. Other paced batches check short-box regrasp and the heartbeat safe stop.
"""

import concurrent.futures
import io
import json
import os
import pathlib
import sys
import tempfile
import threading
import time
import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch

import numpy as np
from PIL import Image

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import baseline  # noqa: E402
import picking  # noqa: E402

import station  # noqa: E402

scene = station.scene

FINAL = {"rejected", "done", "failed", "dropped"}


def label(tmp, code):
    import zxingcpp

    png = pathlib.Path(tmp) / f"label_{os.urandom(8).hex()}.png"
    img = zxingcpp.create_barcode(code, zxingcpp.BarcodeFormat.QRCode).to_image(scale=8)
    Image.fromarray(np.asarray(img)).convert("RGB").save(png)
    return [scene.Label("-z", str(png), (0.08, 0.08))]


def parcels(tmp, codes):
    out = []
    for i, code in enumerate(codes):
        size = (0.24, 0.17, 0.09)
        x = -0.85 - 0.42 * i
        out.append(
            scene.Parcel(
                f"t{i}_{os.urandom(3).hex()}",
                size,
                1.0,
                (x, 0.0, scene.BELT_Z + size[2] / 2 + 1e-4),
                labels=label(tmp, code) if code else [],
            )  # fmt: skip
        )
    return out


class Op:
    """Debug operator on the in-process interface (tests only; formal baselines go through HTTP)."""

    def __init__(self, st):
        self.st = st

    def wait(self, cond, timeout=120.0):
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout:
            if cond():
                return True
            time.sleep(0.02)
        raise AssertionError("timeout")

    def item(self, n):
        self.wait(lambda: self.st.item_open and self.st.item_seq == n and self.st.observe()["frame_id"])
        return self.st.observe()

    def cmd(self, skill, args=None, **kw):
        o = self.st.observe()
        c = {
            "v": 1,
            "session": self.st.challenge,
            "cmd_id": "t-" + os.urandom(8).hex(),
            "item_seq": o["item_seq"],
            "frame_id": o["frame_id"],
            "skill": skill,
            "args": args or {},
            "client_ms": 0,
        }
        c.update(kw)
        return c

    def receipt(self, cmd_id):
        for r in self.st.receipts:
            if r["cmd_id"] == cmd_id:
                return r
        return None

    def run(self, skill, args=None, **kw):
        c = self.cmd(skill, args, **kw)
        r = self.st.submit(c)
        if r["status"] not in FINAL:
            self.wait(lambda: (self.receipt(c["cmd_id"]) or r)["status"] in FINAL, 180)
            r = self.receipt(c["cmd_id"])
        return c, r

    def pick(self):
        o = self.st.observe()
        rgb = np.asarray(Image.open(io.BytesIO(self.st.frame(o["frame_id"], "top"))).convert("RGB"))
        u, v = baseline.find_parcel(rgb)
        return self.run("pick", {"cam": "top", "u": u, "v": v, "yaw_deg": 0.0})[1]


def outlet_of(st, name):
    """Truth: outlet whose plate or bin holds the parcel centre (audit only)."""
    p = st.sim.data.body(name).xpos
    for k in scene.OUTLETS:
        b = st.sim.data.body(f"outlet_{k}")
        local = b.xmat.reshape(3, 3).T @ (p - b.xpos)
        if -scene.OUTLET_HALF[0] <= local[0] <= scene.OUTLET_HALF[0] + 0.52 and abs(local[1]) <= 0.2:
            return k
    return None


class TopEvidence(unittest.TestCase):
    """Synthetic arrays only. No camera, hardware or simulator startup."""

    def test_top_region_requires_a_clear_face_and_rear_gap(self):
        camera = (np.array([0.0, 0.0, 1.05]), np.eye(3), 20.0)
        size = (0.30, 0.20, 0.10)
        centre = (0.0, 0.0, 0.05)
        r, c = np.indices((360, 480))
        scale = 0.95 * np.tan(np.deg2rad(10)) / 180
        plane = (abs(c - 239.5) * scale < 0.15) & (abs(r - 179.5) * scale < 0.10)
        depth = np.where(plane, 0.95, 1.05)
        depth += np.random.default_rng(7).normal(0, 0.0005, depth.shape)
        region = picking.top_region(depth, camera, 0.0, centre, size)
        self.assertTrue(np.allclose(region, (0.164, 0.202, 0.836, 0.798), atol=0.001))
        with self.assertRaisesRegex(ValueError, "top_clipped"):
            picking.top_region(depth, camera, 0.0, (0.08, 0.0, 0.05), size)
        for target, z, error in (
            (np.s_[150:160, :80], 0.95, "top_not_separated"),
            (np.s_[120:135, 150:162], 0.8, "top_occluded"),
            (np.s_[120:135, 150:162], np.nan, "top_occluded"),
        ):
            sample = depth.copy()
            sample[target] = z
            with self.assertRaisesRegex(ValueError, error):
                picking.top_region(sample, camera, 0.0, centre, size)

    def test_quality_rejects_neighbor_symbols_errors_and_local_glare(self):
        rgb = np.full((256, 256, 3), 140, dtype=np.uint8)
        bounds = (0.25, 0.25, 0.75, 0.75)
        symbol = {"corners": [[80, 80], [120, 80], [120, 120], [80, 120]]}
        read = {"codes": [symbol], "errors": []}
        self.assertEqual(picking.scan_quality(rgb, read, bounds), "clear")
        foreign = {"corners": [[12, 80], [120, 80], [120, 120], [12, 120]]}
        self.assertEqual(picking.scan_quality(rgb, dict(read, codes=[symbol, foreign]), bounds), "outside")
        self.assertEqual(picking.scan_quality(rgb, dict(read, errors=[symbol]), bounds), "decode_error")
        rgb[128:160, 128:160] = 255
        self.assertEqual(picking.scan_quality(rgb, read, bounds), "glare")


class Interlocks(unittest.TestCase):
    """No simulator construction, only command responses and public sensor transitions."""

    def test_continuous_tail_requires_every_outlet_stopped_for_half_a_second(self):
        st = SimpleNamespace(
            line="continuous30_v1",
            dt=0.002,
            _outlet_stop_step=None,
            _outlet_still_s=0.0,
            sim=Mock(estop=False),
            _terminal=None,
            _abort=False,
            busy=False,
            _q=[],
        )
        stopped = dict.fromkeys(station.protocol.OUTLETS, True)

        def sample(step, states):
            st.sim.step_count = step
            st.sim.sensors.return_value = {"outlet_stopped": states}
            station.Station._sample_outlets(st)
            return station.Station._outlets_ready(st)

        self.assertFalse(sample(0, dict(stopped, Q=False)))
        self.assertFalse(sample(1500, dict(stopped, Q=False)))  # 3 seconds is too early
        self.assertFalse(sample(1925, stopped))
        self.assertFalse(sample(2174, stopped))
        self.assertTrue(sample(2175, stopped))
        for states in (None, {}, {"A": True}, dict(stopped, B=1), *(dict(stopped, **{key: False}) for key in stopped)):
            start = st.sim.step_count + 1
            self.assertFalse(sample(start, states))
            self.assertFalse(sample(start + 1, stopped))
            self.assertFalse(sample(start + 250, stopped))
            self.assertTrue(sample(start + 251, stopped))
        st.sim.estop = True
        self.assertFalse(station.Station._outlets_ready(st))
        self.assertTrue(station.Station._outlets_ready(SimpleNamespace(line=None)))

    def test_continuous_layout_uses_registered_positions_without_repacking(self):
        sizes = [(0.26, 0.18, 0.09)] * 30
        yaws = [-0.03, 0.04] * 15
        positions = scene.line_positions(sizes, yaws)
        items = [
            SimpleNamespace(size=size, yaw=yaw, pos=pos, name=str(i))
            for i, (size, yaw, pos) in enumerate(zip(sizes, yaws, positions, strict=True))
        ]
        station.check_layout(items, line="continuous30_v1")
        self.assertEqual([item.pos for item in items], positions)
        with self.assertRaises(ValueError):
            station.check_layout(items)
        x, y, z = positions[-1]
        items[-1].pos = (x + 0.01, y, z)
        with self.assertRaises(ValueError):
            station.check_layout(items, line="continuous30_v1")

    def test_continuous_line_requires_fresh_single_clock(self):
        load = [None] * 30
        for override in (
            {"line": None},
            {"line": "continuous"},
            {"line": True},
            {"prior_codes": ["SA00000001"]},
            {"seen_cmd_ids": ["old"]},
            {"standby": True},
            {"record": False},
            {"realtime": 2},
            {"result_hold_s": 45},
            {"ax_reply": True},
        ):
            with (
                self.subTest(override=override),
                patch.object(station, "Station") as make,
                self.assertRaises(ValueError),
            ):
                station.run_batch(load, {}, None, **({"line": "continuous30_v1"} | override))
            make.assert_not_called()
        for count in (1, 29, 31):
            with self.assertRaises(ValueError):
                station.run_batch([None] * count, {}, None, line="continuous30_v1")
        with (
            patch.object(station, "Station", side_effect=InterruptedError) as make,
            self.assertRaises(InterruptedError),
        ):
            station.run_batch(load, {}, None, line="continuous30_v1", support=True)
        make.assert_called_once()
        self.assertEqual(make.call_args.kwargs["line"], "continuous30_v1")
        self.assertIs(make.call_args.args[0], load)
        with (
            patch.object(scene, "check_line_layout") as layout,
            patch.object(station, "Sim", side_effect=InterruptedError) as sim,
            patch.object(station.pathlib, "Path"),
        ):
            layout.side_effect = ValueError("bad spacing")
            with self.assertRaisesRegex(ValueError, "bad spacing"):
                station.Station(load, {}, None, line="continuous30_v1")
            sim.assert_not_called()
            layout.side_effect = None
            with self.assertRaises(InterruptedError):
                station.Station(load, {}, None, line="continuous30_v1", support=True)
            layout.assert_called_with(load, "continuous30_v1")
            sim.assert_called_once_with(
                load, seed_sha256=None, clock="continuous", support=True, line="continuous30_v1"
            )

    def test_fixed_support_configuration(self):
        for value in (1, 0, "true", None):
            for entry in (station.Station, station.run_batch):
                with self.assertRaisesRegex(ValueError, "support must be boolean"):
                    entry([], {}, None, support=value)
        for options in ({}, {"support": False}, {"support": True}):
            expected = options.get("support", False)
            with patch.object(station, "Station", side_effect=InterruptedError) as make:
                with self.assertRaises(InterruptedError):
                    station.run_batch([], {}, None, **options)
                self.assertIs(make.call_args.kwargs["support"], expected)
            with (
                patch.object(station, "Sim", side_effect=InterruptedError) as make,
                patch.object(station, "check_layout"),
                patch.object(station.pathlib, "Path"),
            ):
                with self.assertRaises(InterruptedError):
                    station.Station([], {}, None, **options)
                self.assertIs(make.call_args.kwargs["support"], expected)

    def test_local_reply_is_explicit_and_only_for_recorded_window_demo(self):
        args = ["--window", "--ax-reply", "--result-hold", "45"]
        with patch.object(station, "demo_input", return_value=([None], {})), patch.object(station, "run_batch") as run:
            run.return_value = {}
            with patch("sys.stderr", io.StringIO()), patch("sys.stdout", io.StringIO()):
                for invalid in (args[1:], args[:2], args + ["--source", "script"], args + ["--no-record"]):
                    with self.assertRaises(SystemExit):
                        station.main(invalid)
                run.assert_not_called()
                with (
                    patch.object(station.sys, "platform", "darwin"),
                    patch.object(pathlib.Path, "is_dir", return_value=True),
                ):
                    station.main(args)
                    self.assertTrue(run.call_args.kwargs["ax_reply"])
                    self.assertEqual(run.call_args.kwargs["result_hold_s"], 45)
                    station.main(["--window", "--result-hold", "45"])
                    self.assertFalse(run.call_args.kwargs["ax_reply"])

    def test_reset_waits_for_step_boundary_and_yields_to_stop(self):
        for state in ("ok", "cancelled", "abort"):
            with self.subTest(state=state):
                sim = Mock(estop=True, arm_act={"left": 0, "right": 1}, traj={}, p=np.zeros(4), holding={})
                sim.data.ctrl = np.array([4, 5, 6])
                sim.arm_q.side_effect = [1, 2]
                st = SimpleNamespace(
                    sim=sim,
                    _frames={7: (1, 2)},
                    _frame_epoch=0,
                    _terminal=None,
                    _lock=threading.Lock(),
                    _abort=False,
                    _skill_abort=False,
                    _stop=threading.Event(),
                    standby=False,
                    ops=Mock(),
                )
                st._reset_at_boundary = station.Station._reset_at_boundary.__get__(st)
                request = concurrent.futures.Future()

                def boundary(timeout, st=st, request=request, sim=sim, state=state):
                    self.assertIs(st._reset_request, request)
                    np.testing.assert_array_equal(sim.data.ctrl, [4, 5, 6])
                    self.assertTrue(sim.estop)
                    if state == "cancelled":
                        raise concurrent.futures.TimeoutError()
                    st._abort = state == "abort"
                    station.Station._consume_reset(st)
                    return type(request).result(request, timeout)

                request.result = boundary
                with patch.object(concurrent.futures, "Future", return_value=request):
                    ok, _ = station.Station._sk_reset(st, {})
                if state == "cancelled":
                    station.Station._consume_reset(st)
                self.assertEqual(ok, state == "ok")
                np.testing.assert_array_equal(sim.data.ctrl, [1, 2, 6] if ok else [4, 5, 6])
                self.assertEqual(bool(st._frames), not ok)
                self.assertEqual(sim.estop, not ok)

    def test_public_reads_across_items_and_segments(self):
        code, other = "SA00000123", "SA00000456"
        table = {code: "A", other: "B"}
        reads = station.PublicReads([])
        ops = Mock()
        frames = [{"item_seq": 1, "frame_id": n, "texts": [code], "status": "ok"} for n in (2, 5)]
        for _ in range(2):
            reads.publish(1, frames, ops)
        self.assertEqual(ops.write.call_count, 2)
        ops.write.assert_called_with("scan_public", item_seq=1, frame_id=5)
        self.assertEqual(reads.before(1), [])
        self.assertEqual(baseline.route(frames, table, reads.before(1)), "A")
        reads.publish(2, [{"item_seq": 1, "frame_id": 7, "texts": [other]}], ops)
        self.assertEqual(reads.before(2), [code])
        self.assertEqual(ops.write.call_count, 2)
        self.assertEqual(baseline.route(frames, table, reads.before(2)), "Q")
        carried = station.PublicReads(reads.before(2))
        self.assertEqual(baseline.route(frames, table, carried.before(1)), "Q")
        self.assertEqual(baseline.route([dict(frames[0], texts=[other])], table, carried.before(1)), "B")
        self.assertEqual(baseline.route(frames, table, station.PublicReads([]).before(1)), "A")

    def test_stop_connected_depth_cross_check(self):
        # Numerical range samples only. Camera reads 1.05 m at the belt.
        camera = (np.array([-0.10, 0.0, 1.80]), np.array([[0, 1, 0], [-1, 0, 0], [0, 0, 1]]), 45)
        focal = 240 / np.tan(np.deg2rad(22.5))
        z = 1.05 - 0.14
        profile = np.full((480, 640), 1.05)
        front = round(240 - 0.20 * focal / z)
        back = round(240 + 0.06 * focal / z)
        profile[front:back] = z
        profile[back + 8 :] = z  # same height farther upstream, separated by a visible gap
        profile[front:back:3] += 0.0008
        extent = picking.top_extent(profile, camera, 0.75, 0.10, 0.0, 0.16)
        np.testing.assert_allclose(extent, (0.26, 0.14), atol=0.002)
        picking.confirm_extent((0.26, 0.14), extent)
        for invalid in (None, (0.49, 0.14), (0.056, 0.0), (0.26, 0.15), (0.31, 0.14)):
            with self.subTest(invalid=invalid), self.assertRaises(ValueError):
                picking.confirm_extent(invalid, extent)
        profile[back:] = z
        with self.assertRaisesRegex(ValueError, "top_no_edge"):
            picking.top_extent(profile, camera, 0.75, 0.10, 0.0, 0.16)
        profile[back : back + 5] = np.nan
        with self.assertRaisesRegex(ValueError, "top_ambiguous"):
            picking.top_extent(profile, camera, 0.75, 0.10, 0.0, 0.16)

    def pick_fixture(self):
        lead = scene.STOP_X
        st = Mock(support=False, _placed=False, _retry=None, held={}, _frames={1: (1, 1.0), 2: (1, 3.0)})
        st._pick_stationary.return_value = True
        st._top_pose = (
            np.array([lead - 0.2, 0, scene.BELT_Z + 1.05]),
            np.array([[0, 1, 0], [-1, 0, 0], [0, 0, 1]]),
            45,
        )
        depth = np.full((480, 640), 1.05)
        depth[113:278] = 0.91
        st._depth = {1: depth, 2: depth}
        st.cell.estimate_at_stop.side_effect = lambda length, h: SimpleNamespace(
            centre=np.array([lead - length / 2, 0, scene.BELT_Z + h / 2]), size=(length, 0.16, h)
        )
        st.sim.t = 2.0
        st.sim.p = [0] * 4
        st.cell.tcp.return_value = ([0, 0, scene.BELT_Z + 0.22], None)
        st._sk_home.return_value = (True, "home")

        return st

    def test_support_requires_bearing_reseal_and_clearance(self):
        def check(skip=None):
            proof = picking.SupportCheck(0.0)
            st = SimpleNamespace(_bearing=proof, rec=None, _fault_stop=Mock(), sim=Mock())
            st.sim.forks.position.return_value = [0, 0.46, 0.07, 0, 0]
            events = [
                ("recheck", {"support": "loaded", "loads": [4, 4], "weight_n": 10}),
                ("recheck", {"support": "transfer", "loads": [5, 5]}),
                ("vacuum", {"valve": "off"}),
                ("vacuum", {"valve": "on"}),
                ("vacuum", {"kpa": [52] * 4}),
            ]
            for index, (kind, data) in enumerate(events):
                if index != skip:
                    station.Station._sink(st, index, 0, kind, {"arm": "left", "data": data})
            return proof

        good = ("quarantine_required", True, [52] * 4, [0] * 5, [0, 0])
        self.assertTrue(check().finish(*good))
        for i in range(5):
            self.assertFalse(check(i).finish(*good))
            self.assertFalse(check().finish(*good[:3], [0.001 if n == i else 0 for n in range(5)], good[4]))
        for index, value in ((0, "held"), (1, False), (2, [52, 52, 52, 0]), (3, [0] * 3), (4, [0.06, 0.06])):
            args = list(good)
            args[index] = value
            self.assertFalse(check().finish(*args))
        for loads in ([0, 10], [2, 2], [float("nan"), 4], None):
            proof = picking.SupportCheck(0.0)
            proof.bearing("loaded", loads, 10, [0] * 5)
            self.assertEqual(proof.stage, "failed")

    def test_both_spread_encoders_must_match_at_transfer(self):
        for pair in ([0.051, 0.0], [0.0, 0.051], [0.0505, 0.051], [0.051, float("nan")]):
            proof = picking.SupportCheck(0.051)
            proof.bearing("loaded", [4, 4], 10, [0, 0.46, 0.07, 0.051, 0.051])
            self.assertEqual(proof.stage, "loaded")
            proof.bearing("transfer", [4, 4], None, [0, 0.46, 0.07, *pair])
            self.assertEqual(proof.stage, "failed")

    def test_support_baseline_requires_matching_receipt(self):
        for reason, expected in (
            ("quarantine_required support=recovered", "place"),
            ("quarantine_required", "estop"),
            ("quarantine_required support=clear", "estop"),
            ("held support=recovered", "estop"),
            ("held support=clear", "scan"),
        ):
            with self.subTest(reason=reason), patch.object(baseline, "find_parcel", return_value=(0.5, 0.4)):
                c = Mock()
                c.state.return_value = {"item_seq": 1, "frame_id": 1, "support": {"enabled": True}, "scans": []}
                c.send.side_effect = [{"status": "done", "reason": reason}, InterruptedError]
                with self.assertRaises(InterruptedError):
                    baseline.handle_item(c, "route", Mock())
                self.assertEqual(c.send.call_args.args[0], expected)
                if expected == "place":
                    self.assertEqual(c.send.call_args.args[1], {"arm": "left", "outlet": "Q"})

    def test_support_status_exposes_five_encoders_and_two_probes(self):
        st = SimpleNamespace(support=False)
        self.assertFalse(station.Station._support_status(st)["enabled"])
        st.support = True
        st.sim = Mock()
        st.sim.forks.position.return_value = [-0.01, 0.46, 0.08, 0.051, 0.05]
        st.sim.forks.loads.return_value = [4.1, 3.8]
        st._bearing = SimpleNamespace(stage="loaded")
        self.assertEqual(
            station.Station._support_status(st),
            {"enabled": True, "stage": "loaded", "position_mm": [-10, 460, 80, 51, 50], "loads_n": [4.1, 3.8]},
        )

    def test_scan_requires_parked_blades(self):
        st = Mock(support=True)
        st._forks_clear.return_value = False
        self.assertEqual(station.Station._sk_scan(st, {}, 0), (False, "support_not_parked"))
        st._fault_stop.assert_called_once_with("support_not_parked")
        st.cell.move_j.assert_not_called()

    def test_thin_support_center(self):
        st = self.pick_fixture()
        st.support = True
        st._gauge = (0.26, 0.021)
        st._depth[1][113:278] = 1.029
        st.sim.estop = st._abort = False
        st.alarms = []
        st.sim.p = [52] * 4
        st.sim.holding = {"left": True}
        st.sim.forks.position.return_value = [0] * 5
        st.sim.forks.loads.return_value = [0, 0]

        def pick(align, yaw):
            with patch.object(picking, "top_extent", return_value=st._gauge):
                return station.Station._sk_pick(st, {"frame_id": 1}, "top", 0.5, 0.4, yaw, align=align)

        for align, yaw in ((False, 0), (True, 90)):
            self.assertIn("thin_requires_aligned_center", pick(align, yaw)[1])
        st.cell.suction_pick.assert_not_called()

        def normal(*args, **kwargs):
            st._bearing.bearing("loaded", [3, 4], 10, [0, 0.46, 0.07, 0.051, 0.051])
            return True, "held"

        st.cell.suction_pick.side_effect = normal
        self.assertTrue(pick(True, 0)[0])
        self.assertEqual(st.cell.suction_pick.call_args.kwargs, {"offset_x": 0.0, "yaw": 0.0})
        self.assertEqual(st.offset, 0)
        self.assertEqual(st._bearing.stage, "clear")
        st.cell.suction_pick.side_effect = None
        st.cell.suction_pick.return_value = True, "held"
        self.assertEqual(pick(True, 0), (False, "support_unconfirmed"))
        st._fault_stop.assert_called_once_with("support_unconfirmed")
        self.assertIsNone(st.held["left"])

    def test_pick_checks_depth_before_descent_and_bounds_retry(self):
        st = self.pick_fixture()

        def miss(*args, **kwargs):
            st._cup_sample = (52, 52, 7, 7)
            return False, "no_seal kPa=[52,52,7,7]"

        st.cell.suction_pick.side_effect = miss

        def pick(frame, aligned=True):
            return station.Station._sk_pick(st, {"frame_id": frame}, "top", 0.5, 0.4, 0, align=aligned)

        for gauge in ((0.49, 0.14), (0.30, 0.14), (0.26, 0.18)):
            st._gauge = gauge
            self.assertFalse(pick(1)[0])
            self.assertFalse(pick(1, False)[0])
            st.cell.suction_pick.assert_not_called()
        st._fault_stop.reset_mock()
        st._gauge = (0.26, 0.14)
        self.assertTrue(pick(1)[1].startswith("no_seal_retry_ready"))
        st._sk_home.assert_called_once()
        self.assertEqual(pick(1)[1], "retry_requires_new_aligned_frame")
        st.cell.suction_pick.assert_called_once()
        st._fault_stop.assert_not_called()
        self.assertTrue(pick(2)[1].startswith("no_seal kPa="))
        st._fault_stop.assert_called_once_with("pick_interlock")
        self.assertIsNone(st._retry)
        a, b = st.cell.suction_pick.call_args_list
        self.assertAlmostEqual(abs(a.kwargs["offset_x"] - b.kwargs["offset_x"]), 0.008)

    def test_only_partial_seal_with_clearance_can_retry(self):
        partial = (52, 52, 52, 7)
        offset = picking.retry_offset(0.21, -0.025, partial, 55)
        self.assertAlmostEqual(abs(offset + 0.025), 0.008)
        self.assertIsNone(picking.retry_offset(0.13, 0, partial, 55))
        for p in (None, (), (0, 0, 0, 0), (3, 3, 3, 3), (53, 52, 52, 39), (54, 54, 54, 54)):
            self.assertIsNone(picking.retry_offset(0.21, -0.025, p, 55))

    def test_one_retry_requires_fresh_clear_observation(self):
        first = {"item_seq": 8, "frame_id": 17}
        fresh = dict(
            first,
            item_open=True,
            frame_id=19,
            frame_t_sim=6.0,
            alarms=[],
            estop=False,
            proximity={"eye_stop": True},
            belt={"state": "stopped"},
            vacuum_kpa=[0] * 4,
            busy=False,
        )
        fail = {"status": "failed", "reason": "no_seal_retry_ready pre_vent_kPa=(52,52,52,7)", "t_sim": 5.5}
        for change in (
            {},
            {"alarms": ["drop_left"]},
            {"estop": True},
            {"item_seq": 9},
            {"proximity": {"eye_stop": False}},
            {"belt": {"state": "run"}},
            {"vacuum_kpa": [40] * 4},
        ):
            with self.subTest(change=change), patch.object(baseline, "find_parcel", return_value=(0.5, 0.4)):
                client = Mock()
                client.state.side_effect = [first, dict(fresh, frame_t_sim=5.4), fresh | change]
                client.send.side_effect = [fail, fail, {"skill": "estop"}]
                baseline.handle_item(client, "route", Mock())
                expected = ["pick_aligned"] * (1 if change else 2) + ["estop"]
                self.assertEqual([c.args[0] for c in client.send.call_args_list], expected)
                self.assertEqual([c.args[0] for c in client.frame.call_args_list], [17] if change else [17, 19])

    def test_count_plant_stop_not_request(self):
        st = SimpleNamespace(estops=0, rec=None)
        station.Station._sink(st, 1, 0.002, "safe_stop", {"data": {"cut_air": False}})
        self.assertEqual(st.estops, 1)

    def test_drop_latches_stop(self):
        st = SimpleNamespace(_terminal=None, alarms=[], ops=Mock(), sim=Mock(), rec=None)
        st._fault_stop = station.Station._fault_stop.__get__(st)
        station.Station._sink(st, 1, 0.002, "drop", {"arm": "left"})
        self.assertTrue(st._abort)
        self.assertEqual(st._terminal, "drop_left")
        self.assertEqual(station.Station._sk_item_done(st, {}), (False, "item_interlocked"))

    def test_completion_requires_clearance_and_placement_independently(self):
        for cleared, placed, held, expected in (
            (False, False, False, "placement_required"),
            (True, False, False, "placement_required"),
            (False, True, False, "stop_not_cleared"),
            (True, True, True, "still_holding"),
            (True, True, False, "closed"),
        ):
            with self.subTest(cleared=cleared, placed=placed, held=held):
                st = SimpleNamespace(
                    _stop_armed=cleared,
                    _placed=placed,
                    _terminal=None,
                    alarms=[],
                    _abort=False,
                    sim=SimpleNamespace(estop=False, holding={"left": held}),
                    held={"left": None},
                    _close_item=Mock(),
                    status={"proximity": {"eye_stop": True}},
                )
                self.assertEqual(station.Station._sk_item_done(st, {}), (expected == "closed", expected))
                self.assertEqual(st._close_item.called, expected == "closed")

    def test_gauge_fault_stops_before_opening(self):
        st = SimpleNamespace(_terminal=None, _fault_stop=Mock(), sim=Mock())
        st.sim.sensors.return_value = {"gauge_fault": "blocked"}
        station.Station._items(st)
        st._fault_stop.assert_called_once_with("gauge_fault")

    def test_failed_pick_never_closes_or_advances(self):
        for reason in (
            "no_seal kPa=[0.0, 0.0, 0.0, 0.0]",
            "descend_failed",
            "vacuum_lost_on_lift kPa=0",
            "pick_interlock leak",
        ):
            with self.subTest(reason=reason), patch.object(baseline, "find_parcel", return_value=(0.5, 0.4)):
                client = Mock()
                client.state.return_value = {"item_seq": 11, "frame_id": 19}
                client.send.side_effect = [{"status": "failed", "reason": reason}, {"skill": "estop"}]
                self.assertEqual(baseline.handle_item(client, "route", Mock())["skill"], "estop")
                self.assertEqual([c.args[0] for c in client.send.call_args_list], ["pick_aligned", "estop"])

    def test_loss_receipt_overrides_stale_pressure(self):
        client = Mock()
        client.state.return_value = {
            "item_seq": 3,
            "frame_id": 9,
            "scans": [],
            "estop": False,
            "alarms": [],
            "vacuum_kpa": [55] * 4,
        }
        client.send.side_effect = [
            {"status": "done", "reason": "held"},
            {"status": "failed", "reason": "left_not_holding"},
            {"skill": "estop"},
        ]
        with patch.object(baseline, "find_parcel", return_value=(0.5, 0.4)):
            baseline.handle_item(client, "route", Mock())
        self.assertEqual([c.args[0] for c in client.send.call_args_list], ["pick_aligned", "scan", "estop"])

    def test_verified_recovery_goes_directly_to_quarantine(self):
        for mode in ("route", "fixed:A"):
            with self.subTest(mode=mode), patch.object(baseline, "find_parcel", return_value=(0.5, 0.4)):
                client = Mock()
                client.state.return_value = {"item_seq": 7, "frame_id": 91}
                client.send.return_value = {"status": "done", "reason": "quarantine_required offset_x=-25 mm"}
                baseline.handle_item(client, mode, Mock())
                calls = client.send.call_args_list
                self.assertEqual([c.args[0] for c in calls], ["pick_aligned", "place", "home", "item_done"])
                self.assertEqual(calls[1].args[1], {"arm": "left", "outlet": "Q"})


class Scenario(unittest.TestCase):
    def test_one_batch(self):
        tmp = tempfile.mkdtemp(prefix="cockpit-test-", dir=HERE / "out" if (HERE / "out").exists() else None)
        code = "SA" + "".join(str(b % 10) for b in os.urandom(8))
        ps = parcels(tmp, [code, code, None])
        st = station.Station(ps, {code: "A"}, pathlib.Path(tmp) / "batch", source="script", realtime=2.0)
        op = Op(st)
        st.start()
        try:
            # item 1: duplicate click, a command queued behind item_done, late decode
            op.item(1)
            self.assertEqual(op.pick()["status"], "done")
            c, r = op.run("jog", {"arm": "left", "dx_mm": 0, "dy_mm": 0, "dz_mm": 10})
            self.assertEqual(r["status"], "done")
            self.assertEqual(st.submit(c)["reason"], "duplicate")
            self.assertEqual(op.run("item_done")[1]["reason"], "still_holding")
            old = op.cmd("scan", {"yaw_deg": 0})
            scan = st.submit(old)
            op.wait(lambda: len(st.observe()["scans"]) >= 2)
            place = st.submit(op.cmd("place", {"arm": "left", "outlet": "B"}))
            done = st.submit(op.cmd("item_done"))
            behind = st.submit(op.cmd("place", {"arm": "left", "outlet": "A"}))
            for x in (scan, place, done, behind):
                self.assertEqual(x["status"], "queued")
            op.wait(lambda: (op.receipt(behind["cmd_id"]) or {}).get("status") == "dropped")
            self.assertEqual(op.receipt(behind["cmd_id"])["reason"], "item_closed")
            self.assertEqual(op.receipt(place["cmd_id"])["status"], "done")

            # item 2: refused identity from item 1, whose free choice of outlet B was executed before closure
            o2 = op.item(2)
            self.assertEqual(st.submit(op.cmd("scan", {"yaw_deg": 0}, item_seq=1))["reason"], "wrong_item")
            self.assertEqual(
                st.submit(op.cmd("scan", {"yaw_deg": 0}, frame_id=old["frame_id"]))["reason"], "frame_from_other_item"
            )
            self.assertIn(code, o2["prior_codes"])
            self.assertTrue(all(s["item_seq"] == 2 for s in o2["scans"]))
            self.assertTrue(all(r["item_seq"] == 2 for r in o2["receipts"]))
            self.assertEqual(op.run("home", {"arm": "left"})[1]["status"], "done")
            op.wait(lambda: any(r["kind"] == "decode" and r["item_seq"] == 1 for r in _ops(st)))
            self.assertFalse([s for s in st.observe()["scans"] if s["item_seq"] != 2], "late decode leaked")
            self.assertEqual(op.pick()["status"], "done")
            self.assertEqual(op.run("scan", {"yaw_deg": 0})[1]["status"], "done")
            op.wait(lambda: len(st.observe()["scans"]) >= 2)
            self.assertEqual({t for s in st.observe()["scans"] for t in s["texts"]}, {code})
            self.assertEqual(op.run("place", {"arm": "left", "outlet": "C"})[1]["status"], "done")  # wrong on purpose
            self.assertEqual(op.run("home", {"arm": "left"})[1]["status"], "done")
            op.run("item_done")

            # item 3: no label -> no carried-over text; estop mid-skill, refusal, reset voids old frames
            op.item(3)
            self.assertEqual(op.pick()["status"], "done")
            self.assertEqual(op.run("scan", {"yaw_deg": 0})[1]["status"], "done")
            op.wait(lambda: len(st.observe()["scans"]) >= 2)
            self.assertEqual([t for s in st.observe()["scans"] for t in s["texts"]], [])
            pre = st.observe()["frame_id"]
            home = st.submit(op.cmd("home", {"arm": "left"}))
            op.wait(lambda: (op.receipt(home["cmd_id"]) or {}).get("status") == "running")
            st.submit(op.cmd("estop"))
            op.wait(lambda: (op.receipt(home["cmd_id"]) or {}).get("status") in FINAL)
            self.assertEqual(op.receipt(home["cmd_id"])["reason"], "estop")
            self.assertTrue(st.observe()["estop"])
            self.assertGreater(min(st.observe()["vacuum_kpa"]), 20, "estop must not release the parcel")
            self.assertEqual(st.submit(op.cmd("place", {"arm": "left", "outlet": "Q"}))["reason"], "estop_active")
            self.assertEqual(op.run("reset")[1]["reason"], "recheck_required")
            self.assertEqual(st.submit(op.cmd("place", {"arm": "left", "outlet": "Q"}, frame_id=pre))["reason"],
                             "unknown_frame")  # fmt: skip
            op.wait(lambda: st.observe()["frame_id"] > pre)
            self.assertEqual(op.run("place", {"arm": "left", "outlet": "Q"})[1]["status"], "done")
            op.run("item_done")
            obs_text = json.dumps(st.observe())
            for p in ps:
                self.assertNotIn(p.name, obs_text)
            st.sim.wait(3.0)  # take-away into the bins (physics thread keeps stepping; this only waits)
            self.assertEqual([outlet_of(st, p.name) for p in ps], ["B", "C", "Q"])
        finally:
            summary = st.stop("complete")
        b = pathlib.Path(tmp) / "batch"
        ops = [json.loads(x) for x in (b / "ops.jsonl").read_text().splitlines()]
        self.assertEqual(ops[-1]["kind"], "end")
        self.assertEqual(ops[-1]["manifest_sha256"], station.sha256_file(b / "telemetry" / "manifest.json"))
        self.assertEqual(summary["ops_lines"], len(ops))
        self.assertFalse(summary["valid"], "a batch not paced at 1.0 must never be valid")
        ev = [json.loads(x) for x in (b / "telemetry" / "events.jsonl").read_text().splitlines()]
        marks = [e["data"] for e in ev if e["kind"] == "mode" and ("item" in e["data"] or "batch" in e["data"])]
        self.assertEqual(marks[0]["batch"], "start")
        self.assertEqual(marks[-1]["batch"], "end")
        self.assertEqual([m["item_seq"] for m in marks if m.get("item") == "start"], [1, 2, 3])
        self.assertEqual([m["item_seq"] for m in marks if m.get("item") == "end"], [1, 2, 3])
        decodes = [r for r in ops if r["kind"] == "decode"]
        self.assertTrue(all((b / r["png"]).exists() and r["step"] > 0 for r in decodes))


class Regrasp(unittest.TestCase):
    def test_top_label_on_short_box(self):
        with tempfile.TemporaryDirectory(prefix="cockpit-flip-") as tmp:
            code = "SA12345678"
            box = parcels(tmp, [code])[0]
            box.size = (0.21, 0.17, 0.09)
            box.labels[0].face = "+z"
            st = station.Station([box], {code: "D"}, pathlib.Path(tmp) / "b", record=False, realtime=2.0)
            op = Op(st)
            st.start()
            try:
                op.item(1)
                r = op.pick()
                self.assertEqual(r["status"], "done", r)
                self.assertLess(st.offset, -0.020)
                for skill in ("handover", "flip", "scan"):
                    _, r = op.run(skill, {"yaw_deg": 0} if skill == "scan" else {})
                    self.assertEqual(r["status"], "done", (r, st.sim.events[-5:], st.cell.tcp_cmd("left")))
                op.wait(lambda: len(st.observe()["scans"]) == 2, 12)
                self.assertEqual(baseline.route(st.observe()["scans"], {code: "D"}), "D")
            finally:
                st.stop("aborted")


class Heartbeat(unittest.TestCase):
    def test_lost_link_safe_stop(self):
        tmp = tempfile.mkdtemp(prefix="cockpit-hb-")
        st = station.Station(parcels(tmp, [None]), {}, pathlib.Path(tmp) / "b", record=False, heartbeat_s=0.5)
        st.start()
        try:
            st.beat()
            time.sleep(1.5)
            self.assertTrue(st.observe()["estop"])
            self.assertTrue(any(r["kind"] == "estop" and r["reason"] == "link_lost" for r in _ops(st)))
        finally:
            st.stop("aborted")


def _ops(st):
    return [json.loads(x) for x in st.ops.path.read_text().splitlines()]


if __name__ == "__main__":
    unittest.main()
