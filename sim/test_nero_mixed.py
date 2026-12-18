"""Physics check of the mixed J02 chain with commands injected the way the page posts them. Tests only.

SKYARM_RUN_SIM=1 sim/.venv/bin/python -m unittest sim.test_nero_mixed
"""

import os
import unittest
from pathlib import Path

from cockpit import j02_gateway
from perception import feed_read, top_read

RULES = (Path(__file__).resolve().parents[1] / "evaluation/nero_routes_v2.txt").read_bytes()
GRASPABLE = 83  # tube S across the belt, label up, a listed v2 code
TOO_WIDE = 1  # a flat M mailer: its footprint is wider than the open stock gripper


def run(seed, lane):
    """Feed, then select the parcel's top centre, confirm, route and execute once; return terminal and error."""
    from sim import nero_operator

    op = nero_operator.Operator(seed, RULES.decode(), j02_gateway.digest(RULES), [])
    s = op.gateway
    web = j02_gateway.Transport(s, {"/": b"__SESSION__", "/j02.js": b"test"})
    s.state()
    sent = 0
    previous = None
    for k in range(115000):
        if k % 200 == 0:
            s.state()
        if s.frame and not sent:
            for shot in list(s.images):  # the page fetched both images before it may click
                web.delivered(f"/{shot}/rgb")
            pose = op.images[0]["result"]["pose"]
            point = feed_read.pixel(pose["x"], pose["y"], 1.4 - pose["height"], top_read.FOCAL["feed_top"])
            for i, action in enumerate(("select", "confirm", "route", "execute")):
                key = f"{i + 1:032x}"
                target = {"select": "rgb", "confirm": "confirm", "route": lane, "execute": "execute"}[action]
                reply = s.command(
                    dict(
                        id=key,
                        session=s.session,
                        frame=s.frame,
                        ack=s.ack,
                        action=action,
                        point=point,
                        previous=previous,
                        lane=lane if action in ("route", "execute") else None,
                        click=dict(
                            seq=i + 1,
                            target=target,
                            client=[point[0] / 2, point[1] / 2],  # a 640 x 400 image shown at half scale
                            rect=[0, 0, 640, 400],
                            viewport=[1280, 800],
                            visual=[0, 0, 1280, 800, 1],
                            scroll=[0, 0],
                            dpr=2,
                            at_ms=100 * (i + 1),
                            visible_frame=s.frame,
                        ),
                    )
                )
                assert reply["result"] in ("done", "queued"), (action, reply)
                previous = key
            sent = 1
        if not op.advance():
            break
    return s.terminal, op.error


@unittest.skipUnless(os.environ.get("SKYARM_RUN_SIM"), "physics; set SKYARM_RUN_SIM=1")
class MixedChain(unittest.TestCase):
    def test_delivers_a_graspable_tube_to_the_chosen_lane(self):
        terminal, error = run(GRASPABLE, "A")
        self.assertEqual((terminal["status"], terminal["reason"]), ("done", "completed"), error)

    def test_reports_a_parcel_too_wide_for_the_gripper(self):
        terminal, error = run(TOO_WIDE, "Q")
        self.assertEqual((terminal["status"], terminal["reason"]), ("failed", "unreachable"), error)
        self.assertTrue(error[1].startswith("ungraspable"), error)
