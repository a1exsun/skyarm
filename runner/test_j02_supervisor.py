"""Synthetic pipe and request doubles. No ports, application, model or real steps."""

import unittest

from runner import j02_cell as cell
from runner import j02_supervisor as sup
from runner import test_nero_foreground as memory


class Marker(memory.Marker):
    def __truediv__(self, name):
        return name if name == sup.HOST else super().__truediv__(name)


class Pipes(memory.Memory, sup.Supervisor):
    def __init__(self):
        super().__init__()
        self.snapshot = Marker()
        self.loss = False

    def start_host(self, port):
        super().start_host(port)
        self.host.args = [sup.HOST]

    def closed(self):
        if self.loss:
            self.host.code = 13
        else:
            self.inputs.append(b"stop\n")
        return False


class Handler:
    def do_POST(self):
        raise AssertionError("entered command handler")

    def send_error(self, code):
        self.code = code


class Isolation(unittest.TestCase):
    def setUp(self):
        self.now = 0
        self.gateway = cell.j02_gateway.Station(
            "test", cell.j02_gateway.digest(b"test"), review=lambda *_: True, execute=True, clock=lambda: self.now
        )

    def test_independent_wait_keeps_nonzero_exit(self):
        class Child:
            pid = 704

            def wait(self):
                return 1

        record = sup.wait_evidence(Child())
        self.assertEqual((record["supervisor_pid"], record["exit_code"]), (704, 1))
        self.assertLessEqual(record["wait_start_ns"], record["wait_end_ns"])
        self.assertLessEqual(record["uptime_before_ns"], record["uptime_after_ns"])

    def test_mode_is_explicit_and_committed(self):
        for bad in ("", "--run", "interactive", None):
            with self.assertRaises(ValueError):
                sup.plan(bad, "pin")
            with self.assertRaises(ValueError):
                cell.configure(self.gateway, bad)
        cell.configure(self.gateway, "interact")
        self.assertTrue(self.gateway.execute)
        a, b = [sup.plan(m, "pin") for m in ("observe", "interact")]
        self.assertEqual((a["think"], b["think"]), (10, 180))
        self.assertNotEqual(sup.base.digest(a), sup.base.digest(b))
        cell.configure(self.gateway, "observe")
        with self.assertRaises(ValueError):
            cell.configure(self.gateway, "interact")

    def test_all_posts_stop_before_parsing(self):
        s = self.gateway
        cell.configure(s, "observe")
        self.assertEqual(s.state()["enabled"], ["estop"])
        handler = cell.readonly(Handler, s)()
        handler.do_POST()
        self.assertEqual(handler.code, 403)
        self.assertTrue(s.stop.is_set())
        self.assertEqual(s.attempt, 0)
        self.assertIsNone(s.take())
        self.assertEqual(s.terminal["reason"], "unexpected_input")

    def test_heartbeat_and_independent_cancel(self):
        s = self.gateway
        cell.configure(s, "observe")
        trial = cell.Observation(self)
        trial.limit = 100 * cell.SECOND
        s.state()
        self.now = cell.SECOND
        self.assertTrue(trial.guard(self.now))
        s.state()
        self.assertTrue(trial.guard(2 * cell.SECOND))
        self.assertFalse(trial.guard(3 * cell.SECOND))
        self.assertEqual(s.terminal["reason"], "signal_lost")
        trial.cancel()
        self.assertEqual(s.terminal["reason"], "signal_lost")

    def test_absence_expires_only_after_publication(self):
        s = self.gateway
        cell.configure(s, "observe")
        trial = cell.Observation(self)
        trial.limit = 100 * cell.SECOND
        self.assertTrue(trial.guard(12 * cell.SECOND))
        s.frame = 1
        for i in range(13, 24):
            self.now = i * cell.SECOND
            s.beat = self.now
            self.assertEqual(trial.guard(self.now), i < 23)
        self.assertEqual(s.terminal["reason"], "no_selection")

    def test_focus_and_stop_preempt(self):
        for loss in (True, False):
            p = Pipes()
            p.prepare()
            p.loss = loss
            self.assertEqual(p.supervise(), "window_closed" if loss else "stop")
            self.assertIn(b"takeover\n", p.station.lines)
            self.assertNotIn(b"stopped\n", p.background.lines)

    def test_observation_rejects_input_and_missing_preview(self):
        report = dict(command=None, exposures=[{}], terminal=dict(reason="no_selection", status="failed"))
        events = [dict(kind="state", ns=i * cell.SECOND) for i in range(12)]
        events += [
            dict(kind="publish", ns=1, wide=dict(shot=1), narrow=dict(shot=2)),
            dict(kind="terminal", reason="no_selection", ns=10 * cell.SECOND + 1),
        ]
        events += [dict(kind="preview", shot=k, ns=15) for k in (1, 2)]
        native = dict(edges=[], clicks=[])
        self.assertTrue(sup.observed(report, events, native))
        self.assertFalse(sup.observed(report, events[:-1], native))
        self.assertFalse(sup.observed(report, events + [dict(kind="post_rejected")], native))
        self.assertFalse(sup.observed(report, events, native | dict(edges=[{}])))

    def test_fresh_permit_and_full_index(self):
        report = dict(command=dict(id="x"), terminal=dict(id="x"), exposures=[{}, {}, {}])
        events = [
            dict(kind=k, id="x", step=i, ns=1, accepted=True, captured_ns=0, wide=dict(geometry_step=i - 1))
            for k, i in (
                ("dequeue", 1),
                ("renew", 11),
                ("index_permit", 11),
                ("recheck", 3011),
                ("motion_permit", 3011),
            )
        ]
        self.assertTrue(sup.executed(report, events))
        for index, change in (
            (2, dict(ns=5 * cell.SECOND)),
            (3, dict(step=3001)),
            (4, dict(ns=5 * cell.SECOND)),
            (1, dict(id="y")),
        ):
            altered = events.copy()
            altered[index] = events[index] | change
            self.assertFalse(sup.executed(report, altered))

    def test_stream_shows_the_panel_never_the_truth(self):
        class Panel:
            lock = cell.threading.Lock()
            phase, frame = "done", 3
            events = [dict(kind="command", command=dict(action="route", point=[640, 400], lane="Q"))]
            recent = [dict(action="execute", result="failed", reason="unreachable")]
            terminal = dict(status="failed", reason="unreachable")

        ev = cell.events(Panel())
        self.assertEqual(
            (ev["source"], ev["panel"], ev["lane"], ev["point"]), ("unverified", "skydive", "Q", [640, 400])
        )
        self.assertEqual((ev["reply"], ev["terminal"]), ("execute failed unreachable", "failed unreachable"))
        self.assertNotIn("code", ev)
