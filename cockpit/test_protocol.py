"""Protocol v1: exact command shape, identity, staleness and the observation whitelist. No simulator."""

import copy
import pathlib
import sys
import unittest

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
import protocol  # noqa: E402

TOKEN = "0123456789abcdef0123456789abcdef"


def cmd(**kw):
    c = {
        "v": 1,
        "session": TOKEN,
        "cmd_id": "c-00000001",
        "item_seq": 3,
        "frame_id": 10,
        "skill": "place",
        "args": {"arm": "left", "outlet": "Q"},
        "client_ms": 1,
    }
    c.update(kw)
    return c


def parse(c, frames=None, now=5.0, seen=(), item_seq=3):
    frames = {10: (3, 4.8), 9: (2, 4.7), 1: (3, 0.5)} if frames is None else frames
    return protocol.parse_command(c, session=TOKEN, item_seq=item_seq, frames=frames, now_sim=now, seen=set(seen))


class Commands(unittest.TestCase):
    def test_accepts_every_outlet_for_both_arms(self):
        for arm in protocol.ARMS:
            for o in protocol.OUTLETS:
                got, why = parse(cmd(args={"arm": arm, "outlet": o}))
                self.assertIsNone(why, (arm, o))
                self.assertEqual(got["args"]["outlet"], o)

    def test_rejections(self):
        cases = {
            "not_object": [1, 2],
            "unknown_field:success": cmd(success=True),
            "missing_field:client_ms": {k: v for k, v in cmd().items() if k != "client_ms"},
            "bad_version": cmd(v=2),
            "bad_session": cmd(session="f" * 32),
            "bad_type:cmd_id": cmd(cmd_id="x"),
            "bad_type:frame_id": cmd(frame_id=-1),
            "unknown_skill": cmd(skill="teleport"),
            "unknown_field:args.truth": cmd(args={"arm": "left", "outlet": "A", "truth": "A"}),
            "missing_field:args.outlet": cmd(args={"arm": "left"}),
            "out_of_range:args.outlet": cmd(args={"arm": "left", "outlet": "E"}),
            "out_of_range:args.u": cmd(skill="pick", args={"cam": "top", "u": 1.5, "v": 0.5, "yaw_deg": 0}),
            "out_of_range:args.dz_mm": cmd(skill="jog", args={"arm": "left", "dx_mm": 0, "dy_mm": 0, "dz_mm": 51}),
            "out_of_range:args.opening_mm": cmd(skill="grip", args={"opening_mm": float("nan")}),
            "wrong_item": cmd(item_seq=2),
            "unknown_frame": cmd(frame_id=99),
            "frame_from_other_item": cmd(frame_id=9),
            "stale_frame": cmd(frame_id=1),
        }
        for want, c in cases.items():
            got, why = parse(c)
            self.assertIsNone(got, want)
            self.assertEqual(why, want)

    def test_scan_angles_and_start(self):
        for yaw in (-90, 0, 90, 180):
            self.assertIsNone(parse(cmd(skill="scan", args={"yaw_deg": yaw}))[1])
        self.assertEqual(parse(cmd(skill="scan", args={"yaw_deg": 45}))[1], "out_of_range:args.yaw_deg")
        self.assertIsNone(parse(cmd(skill="start", args={}, frame_id=0))[1])

    def test_gauge_pick_is_explicit(self):
        args = {"cam": "top", "u": 0.5, "v": 0.45}
        self.assertIsNone(parse(cmd(skill="pick_aligned", args=args))[1])
        self.assertEqual(parse(cmd(skill="pick_aligned", args={**args, "offset": 0}))[1], "unknown_field:args.offset")

    def test_bool_is_not_a_number(self):
        _, why = parse(cmd(skill="rotate", args={"deg": True}))
        self.assertEqual(why, "out_of_range:args.deg")
        _, why = parse(cmd(item_seq=True))
        self.assertEqual(why, "bad_type:item_seq")

    def test_duplicate_click_is_rejected(self):
        self.assertEqual(parse(cmd(), seen={"c-00000001"})[1], "duplicate")

    def test_estop_is_never_refused_for_a_stale_view(self):
        got, why = parse(cmd(skill="estop", args={}, item_seq=1, frame_id=99))
        self.assertIsNone(why)
        self.assertEqual(got["skill"], "estop")

    def test_reconnect_after_restart_needs_the_new_session(self):
        # a tab left open across a gateway restart keeps the old challenge and must be refused
        got, why = protocol.parse_command(
            cmd(), session="f" * 32, item_seq=3, frames={10: (3, 4.8)}, now_sim=5.0, seen=set()
        )
        self.assertEqual(why, "bad_session")

    def test_queued_command_does_not_carry_into_next_item(self):
        # the same message, re-sent after the next item opened, is refused on identity before anything else
        self.assertEqual(parse(cmd(cmd_id="c-00000002"), item_seq=4)[1], "wrong_item")


OBS = {
    "v": 1,
    "session": TOKEN,
    "source": "unverified",
    "clock": "continuous",
    "running": True,
    "paused": False,
    "estop": False,
    "standby": False,
    "step": 10,
    "t_sim": 0.02,
    "lag_ms": 0.0,
    "frame_id": 3,
    "frame_t_sim": 0.0,
    "item_seq": 1,
    "item_open": True,
    "item_t": 1.0,
    "belt": {"state": "run", "speed": [0.25, 0.25, 0.0]},
    "proximity": {"eye_z1": False, "eye_z2": True, "eye_stop": True},
    "vacuum_kpa": [0.0, 0.0, 0.0, 0.0],
    "finger_opening_mm": 140.0,
    "grip_force_n": 0.0,
    "support": {"enabled": False, "stage": "off", "position_mm": [], "loads_n": []},
    "arms": {"left": "idle", "right": "idle"},
    "busy": False,
    "alarms": [],
    "queue": [],
    "receipts": [
        {
            "seq": 12,
            "cmd_id": "c-1",
            "item_seq": 1,
            "skill": "scan",
            "status": "done",
            "reason": "triggered",
            "step": 9,
            "t_sim": 0.018,
        }
    ],
    "prior_codes": ["SA00000003"],
    "scans": [
        {"frame_id": 2, "item_seq": 1, "camera": "scan_bottom", "status": "ok", "texts": ["SA00000001"], "t_sim": 0.0}
    ],
    "routes": {"table": {"SA00000001": "A"}, "outlets": ["A", "B", "C", "D", "Q"]},
}


class Observation(unittest.TestCase):
    def test_whitelist_accepts_the_reference_message(self):
        protocol.check_obs(OBS)

    def test_whitelist_rejects_leaks_and_shape_changes(self):
        bad = []
        for path, value in [
            (("success",), True),
            (("expected_outlet",), "A"),
            (("remaining",), 3),
            (("support", "fault"), "hidden"),
            (("support", "loads_n"), [float("nan"), 1]),
            (("belt", "truth"), 1),
            (("scans", 0, "correct"), True),
            (("receipts", 0, "score"), 1),
            (("routes", "answer"), "A"),
            (("prior_codes", 0), {"outlet": "Q"}),
        ]:
            o = copy.deepcopy(OBS)
            node = o
            for k in path[:-1]:
                node = node[k]
            node[path[-1]] = value
            bad.append(o)
        o = copy.deepcopy(OBS)
        del o["estop"]
        bad.append(o)
        o = copy.deepcopy(OBS)
        o["step"] = 1.5
        bad.append(o)
        o = copy.deepcopy(OBS)
        o["routes"]["table"]["SA00000002"] = 3
        bad.append(o)
        for o in bad:
            with self.assertRaises(ValueError):
                protocol.check_obs(o)


if __name__ == "__main__":
    unittest.main()
