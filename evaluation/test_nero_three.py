"""Synthetic three-pair protocol, no gateway or plant."""

import json
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import nero_blind as b  # noqa: E402
import nero_three as t  # noqa: E402

RULES = Path(__file__).with_name("nero_routes.txt").read_bytes()


class Three(unittest.TestCase):
    def setUp(self):
        session = "e" * 32
        self.events = []

        def note(kind, step, frame, **kw):
            e = dict(kind=kind, step=step, frame=frame, ns=step * 2000000 + len(self.events) * 1000 + 100, **kw)
            self.events.append(e)
            return e

        note("session", 0, 0, session=session, rules_sha256=b.RULES_SHA256, prior_reads=[], source="unverified")
        note("root", 0, 0)
        note("state", 0, 0)
        exposures = []
        codes = [dict(text="SA18572643", format="QRCode", corners=[[1, 1], [2, 1], [2, 2], [1, 2]])]
        texts = [codes[0]["text"]]

        def pair(kind, k, shot, **kw):
            stop = dict(status="stopped", speed=0, target=0, center=0, velocity=0, bounds=[-0.03, 0.03, -0.03, 0.03])
            wide = dict(camera="feed_top", shot=shot, t=k * 0.002, geometry_step=k - 1, codes=[])
            narrow = dict(wide, camera="scan_0_0", shot=shot + 1, codes=codes)
            pose = dict(x=0, y=0, height=0.06, width=0.06, length=0.06, yaw=0, period=90)
            result = dict(
                shot=shot + 1,
                lens=narrow["camera"],
                wide=dict(
                    shot=shot,
                    matched=True,
                    geometry_step=k - 1,
                    pose=pose,
                    inside=[],
                    reasons=["none"],
                    read=dict(codes=[], texts=[], errors=[], status="none"),
                ),
                pose=pose,
                inside=[True],
                read=dict(texts=texts, codes=codes, errors=[], status="ok"),
                associated=texts,
                reasons=[],
            )
            ns = k * 2000000
            exposures.append(dict(step=k - 1, captured_ns=ns, receipt=stop, result=result))
            return note(
                kind,
                k,
                max(1, shot - 2),
                wide=wide,
                narrow=narrow,
                hashes=["a" * 64, "b" * 64],
                receipt=stop,
                captured_ns=ns,
                **kw,
            )

        self.first = pair("publish", 401, 1, available=list("ABCDQ"))
        note("preview", 401, 1, shot=1)
        note("preview", 401, 1, shot=2)
        note("public_reads", 401, 1, texts=texts)
        prev = None
        self.commands = []
        for i, action in enumerate(("select", "confirm", "route", "execute"), 1):
            key = str(i) * 32
            cmd = dict(
                session=session,
                action=action,
                frame=1,
                point=[640, 400],
                lane="A" if i >= 3 else None,
                previous=prev,
                id=key,
                ack=i,
            )
            click = dict(
                target=("rgb", "confirm", "A", "execute")[i - 1],
                at_ms=i,
                seq=i,
                visible_frame=1,
                client=[640, 400],
                rect=[0, 0, 1280, 800],
                viewport=[1280, 800],
                visual=[0, 0, 1280, 800, 1],
            )
            reply = dict(
                id=key,
                frame=1,
                ack=i + 1,
                request_ack=i,
                result="queued" if i == 4 else "done",
                reason=("intent_only", "intent_only", "accepted", "await_station")[i - 1],
            )
            self.commands.append(
                note(
                    "command",
                    402 + i,
                    1,
                    command=cmd,
                    click=click,
                    reply=reply,
                    observed_ack=i,
                    mapping="matched",
                    attempt=i,
                    received_ns=(402 + i) * 2000000,
                    sampled_ns=(402 + i) * 2000000 + 1,
                )
            )
            prev = key
        note("dequeue", 407, 1, id=key, next_capture=411)
        self.renew = pair("renew", 411, 3, accepted=True, id=key, intent_frame=1)
        self.index = note("index_permit", 411, 3, id=key)
        for k in range(500, 3411, 500):
            note("state", k, 3)
        self.third = pair("recheck", 3411, 5, id=key, accepted=True)
        self.motion = note("motion_permit", 3411, 5, id=key)
        phases = dict(feed=[0, 401], wait=[401, 411])
        end = 411
        for name, n in t.DURATIONS.items():
            phases[name.rstrip("_")] = [end, end + n]
            end += n
        for k in range(3500, end, 500):
            note("state", k, 5)
        terminal = dict(id=key, status="done", reason="completed", verified=False, actual_lane=None)
        last = note("terminal", end, 5, ack=8, **terminal)
        blocks = [[k, min(k + 500, end), f"trace_{k:06d}.npz"] for k in range(0, end, 500)]
        hashes = {block[2]: "f" * 64 for block in blocks} | {f"frame{i}.npz": "e" * 64 for i in range(1, 7)}
        self.station = dict(
            fixture=0,
            session=session,
            source="unverified",
            rules_sha256=b.RULES_SHA256,
            public_reads=texts,
            steps=end,
            command=cmd,
            terminal=terminal,
            phases=phases,
            error=None,
            exposures=exposures,
            blocks=blocks,
            sha256=hashes,
        )
        self.runner = dict(
            session=session,
            source="unverified",
            score=False,
            rules_sha256=b.RULES_SHA256,
            public_reads=texts,
            steps=end,
            dt_ns=2000000,
            waiting_ns=5,
            epoch_ns=2200,
            end_ns=last["ns"] + 1,
            sealed_ns=last["ns"] + 2,
            peak=dict(lag_ns=0),
        )
        self.p = dict(
            fixture=0,
            fixture_sha256="1" * 64,
            rgb_sha256=["a" * 64, "b" * 64] * 3,
            checks=dict.fromkeys("trace clock controls curtain frames depth pose ownership".split(), True),
            positive_steps=[5000, 0, 0, 0, 0],
            settle=250,
            stop=250,
            post_faults=0,
            airborne_loss=0,
            invalid=0,
            warnings=0,
            permit=True,
            locked=True,
            empty=True,
            full=dict(max_mm=0.7),
            min_vertical_N=1,
            min_load_N=1,
            margin_mm=2,
            last_mm=1,
            depth_mm=0.2,
            iterations=15,
            moved_mm=300,
            end_speed_mm_s=1,
            rail_mm=[1, 45],
            dp=0,
            dh=0,
        )

    def archive(self):
        events = json.dumps(self.events).encode()
        self.station["sha256"]["events.json"] = b.sha(events)
        report = json.dumps(self.station).encode()
        self.runner["report_sha256"] = b.sha(report)
        raw = dict(zip(t.FILES, [events, report, json.dumps(self.runner).encode()], strict=True))
        self.p["files"] = {k: b.sha(v) for k, v in raw.items()}
        return raw, self.p, t.receipt(raw, self.p)

    def test_sealed_delivery(self):
        raw, p, pin = self.archive()
        domain = [dict(kind="normal", texts=self.station["public_reads"], fixtures=[p["fixture_sha256"]])]
        key = "f" * 40
        plan = t.freeze(key, RULES, domain, {"normal": 1})
        ledger = t.Ledger()
        ledger.reserve(plan)
        head = ledger.begin(key, ledger.start(plan, bytes(32), domain, RULES))
        bind = t.binding(plan, head, p["fixture_sha256"], self.station["session"])
        final = ledger.close_batch(key, ledger.record(key, head, "completed", pin))

        def reveal(bound):
            return ledger.reveal(plan, bytes(32), domain, RULES, [pin], final, archives=[(raw, p)], bindings=[bound])

        self.assertEqual(reveal(bind)["correct"], 1)
        self.assertEqual(reveal(bind)["operator"], "unverified")
        with self.assertRaises(ValueError):
            reveal("0" * 64)
        with self.assertRaises(ValueError):
            b.Ledger().reserve(plan)
        p["moved_mm"] = 200
        with self.assertRaises(ValueError):
            reveal(bind)

    def test_delivery_not_terminal(self):
        for key, value in [
            ("post_faults", 1),
            ("positive_steps", [5000, 1, 0, 0, 0]),
            ("full", dict(max_mm=1.01)),
            ("permit", False),
            ("moved_mm", 0),
            ("stop", 249),
        ]:
            self.setUp()
            self.p[key] = value
            self.assertFalse(t.verify(*self.archive())["physical_delivery"])
        self.setUp()
        self.p["positive_steps"] = [0, 0, 0, 0, 5000]
        self.assertEqual(t.verify(*self.archive())["actual"], "Q")

    def test_protocol_mutations(self):
        for mutate in (
            lambda: self.station["exposures"][2]["result"]["pose"].update(x=0.003),
            lambda: self.p.update(fixture=1),
            lambda: self.third["hashes"].reverse(),
            lambda: self.first.update(available=["Q"]),
            lambda: self.events[-1].update(ack=7),
            lambda: self.events.remove(self.index),
            lambda: self.events.remove(self.motion),
            lambda: self.station["exposures"].pop(),
            lambda: self.renew.update(accepted=False),
            lambda: self.renew.update(step=421),
            lambda: self.third.update(step=3412),
            lambda: self.third["narrow"].update(shot=4),
            lambda: self.commands[2]["command"].update(lane="Q"),
            lambda: self.commands[3]["command"].update(previous="1" * 32),
            lambda: self.commands[0]["click"].update(client=[0, 0]),
            lambda: self.p["checks"].update(depth=False),
            lambda: self.events.pop(),
            lambda: self.station["blocks"].pop(),
            lambda: self.runner.update(session="c" * 32),
            lambda: self.station["terminal"].update(verified=True),
            lambda: self.events.__setitem__(slice(15, 25), []),
        ):
            self.setUp()
            mutate()
            with self.assertRaises(ValueError):
                t.verify(*self.archive())

    def test_permission_time_limits(self):
        main = [e for e in self.events if e["kind"] in t.SEQUENCE]
        for permit, exposure in ((self.index, self.renew), (self.motion, self.third)):
            previous = permit["ns"]
            permit["ns"] = exposure["captured_ns"] + 5 * t.SECOND
            with self.assertRaisesRegex(ValueError, "permit expired"):
                t._permissions(main, self.station)
            permit["ns"] = previous
        self.renew["ns"] = self.first["captured_ns"] + 180 * t.SECOND
        with self.assertRaisesRegex(ValueError, "intent expired"):
            t._permissions(main, self.station)

    def test_abort_retains_slots(self):
        domain = [dict(kind="repeat", texts=self.station["public_reads"], fixtures=["1" * 64, "2" * 64])]
        key = "0" * 40
        plan = t.freeze(key, RULES, domain, {"repeat": 1})
        ledger = t.Ledger()
        ledger.reserve(plan)
        head = ledger.begin(key, ledger.start(plan, bytes(32), domain, RULES))
        final = ledger.close_batch(key, head)
        empty = [None, None]
        result = ledger.reveal(plan, bytes(32), domain, RULES, empty, final, archives=empty, bindings=empty)
        self.assertEqual([r["status"] for r in result["rows"]], ["failed", "not_started"])
        self.assertEqual((result["correct"], result["total"]), (0, 2))
        with self.assertRaises(ValueError):
            ledger.reserve(plan)
        with self.assertRaises(ValueError):
            ledger.begin(key, head)
        with self.assertRaises(ValueError):
            ledger.reveal(plan, bytes(32), domain, RULES, empty, head, archives=empty, bindings=empty)
