"""Only in-memory doubles. No native programs, simulation, sockets or controller input."""

import unittest

from runner import j02_panel as panel
from runner import test_nero_foreground as memory


class Marker(memory.Marker):
    def __truediv__(self, name):
        return name if name == panel.HOST else super().__truediv__(name)


class Log:
    def __truediv__(self, name):
        if name != "host.stderr":
            raise AssertionError(name)
        return self

    def read_bytes(self):
        return b"prepared\n20 fail_panel_owner\n21 fail_closed\n"


class Pipes(memory.Memory, panel.Supervisor):
    def __init__(self):
        super().__init__()
        self.snapshot = Marker()
        self.folder = Log()
        self.lost = False

    def notify_host(self, child):
        child.args = [panel.HOST]
        super().notify_host(child)

    def closed(self):
        if self.lost:
            self.host.code = 13
        else:
            self.inputs.append(b"stop\n")
        return False


class Panel(unittest.TestCase):
    def test_no_default_or_override(self):
        for args in ([], ["--run"], ["--observe"], ["--interact", "--check"], ["--interact", "--host", "another"]):
            with self.assertRaises(ValueError):
                panel.compact.parse(args)
        self.assertEqual(panel.compact.parse(["--check"]), "check")
        self.assertEqual(panel.compact.parse(["--interact"]), "interact")

    def test_options_pick_inputs_never_a_lane(self):
        self.assertEqual(panel.parse(["--interact"]), ("interact", 0, "v1", []))
        self.assertEqual(panel.parse(["--interact", "--fixture", "45"]), ("interact", 45, "v1", []))
        self.assertEqual(
            panel.parse(["--interact", "--fixture", "80", "--rules", "v2", "--prior", "SA22222222,SA11111111"]),
            ("interact", 80, "v2", [["SA11111111", "SA22222222"]]),
        )
        self.assertEqual(panel.plan("new", 3, "v2", [["SA11111111"]])["prior_reads"], [["SA11111111"]])
        for args in (
            ["--interact", "--fixture", "128"],
            ["--interact", "--fixture", "B"],
            ["--fixture", "1"],
            ["--interact", "--lane", "A"],
            ["--interact", "--rules", "v3"],
            ["--interact", "--prior", "SA1"],
            ["--interact", "--fixture", "1", "--fixture"],
        ):
            with self.assertRaises(ValueError):
                panel.parse(args)

    def test_separate_registration(self):
        old = panel.compact.plan(panel.PARENT)
        new = panel.plan("new")
        self.assertEqual(new["handoff_parent"], panel.PARENT)
        self.assertEqual(new["inputs"], "new")
        self.assertEqual((new["transition_ms"], new["launcher_ms"]), (250, 30000))
        self.assertEqual(
            {k: new[k] for k in old}, old | dict(inputs="new", focus_policy="official-panel-104-before-input-v1")
        )
        self.assertEqual(new["source"], "unverified")
        self.assertFalse(new["score"])
        self.assertIs(panel.Supervisor.verify, panel.original.Supervisor.verify)
        for count in (59, 60, 61):
            with self.assertRaises(ValueError):
                panel.validate({str(k): b"x" for k in range(count)})

    def test_original_host_wrong_pid_and_repeat_refused(self):
        p = Pipes()
        p.prepare()
        p.start_host(18080)
        p.stamp("host_prepared_ns")
        p.host.args = [panel.compact.HOST]
        with self.assertRaises(ValueError):
            p.handoff(p.host)
        p.host.args = [panel.HOST]
        p.host.pid += 1
        with self.assertRaises(ValueError):
            p.handoff(p.host)
        p.host.pid -= 1
        p.handoff(p.host)
        with self.assertRaises(ValueError):
            p.handoff(p.host)
        self.assertEqual(p.background.lines, [b"yield 110\n"])

    def test_stop_or_focus_loss_still_needs_confirmation(self):
        for lost in (True, False):
            p = Pipes()
            p.prepare()
            p.lost = lost
            self.assertEqual(p.supervise(), "window_closed" if lost else "stop")
            self.assertIn(b"takeover\n", p.station.lines)
            self.assertNotIn(b"stopped\n", p.background.lines)
            p.confirm = True
            self.assertEqual(p.hold(False), "confirmed")
            self.assertEqual(p.background.lines[-1], b"stopped\n")
            self.assertEqual(p.diagnostics["host_first_failure"], dict(ns=20, code="fail_panel_owner"))

    def test_no_inferred_click_or_failure(self):
        raw = b"prepared\n10 ready\n11 panel_verified\n12 activation_down\n13 activation_up\n14 finish\n"
        row = panel.native_log(raw)
        self.assertIsNone(row["host_first_failure"])
        self.assertEqual(row["host_panel_verified"], 1)
        self.assertEqual(row["host_stderr_sha256"], panel.base.sha(raw))
        self.assertEqual((row["host_activation_down"], row["host_activation_up"]), (1, 1))
        malformed = b"\xff\n10 fail_unknown\nwrong fail_input\n11 fail_panel_owner"
        self.assertIsNone(panel.native_log(malformed)["host_first_failure"])
        for reason in panel.FAILURES:
            row = panel.native_log(f"11 {reason}\n12 fail_output\n".encode())
            self.assertEqual(row["host_first_failure"], dict(ns=11, code=reason))

    def test_panel_evidence_is_separate_from_activation(self):
        for line in (b"1 verified\n", b"1 panel_verified", b"panel_verified\n", b"1 panel_verified extra\n"):
            self.assertEqual(panel.native_log(line)["host_panel_verified"], 0)
        trace = panel.native_log(b"1 panel_verified\n2 panel_verified\n3 fail_panel_changed\n4 fail_focus\n")
        self.assertEqual(trace["host_panel_verified"], 2)
        self.assertEqual(trace["host_activation_down"], 0)
        self.assertEqual(trace["host_first_failure"], dict(ns=3, code="fail_panel_changed"))
