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

import io
import json
import os
import pathlib
import sys
import tempfile
import time
import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch

import numpy as np
from PIL import Image

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import baseline  # noqa: E402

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


class Interlocks(unittest.TestCase):
    """No simulator construction, only command responses and public sensor transitions."""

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
