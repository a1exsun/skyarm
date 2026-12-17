"""Only in-memory doubles. No native programs, simulation, sockets or controller input."""

import unittest

from runner import j02_compact as compact
from runner import test_nero_foreground as memory


class Marker(memory.Marker):
    def __truediv__(self, name):
        return name if name == compact.HOST else super().__truediv__(name)


class Log:
    def __truediv__(self, name):
        if name != "host.stderr":
            raise AssertionError(name)
        return self

    def read_bytes(self):
        return b"prepared\n20 fail_focus\n21 fail_closed\n"


class Pipes(memory.Memory, compact.Supervisor):
    def __init__(self):
        super().__init__()
        self.snapshot = Marker()
        self.folder = Log()
        self.lost = False

    def notify_host(self, child):
        child.args = [compact.HOST]
        super().notify_host(child)

    def closed(self):
        if self.lost:
            self.host.code = 13
        else:
            self.inputs.append(b"stop\n")
        return False


class Handoff(unittest.TestCase):
    def test_no_default_or_override(self):
        for args in ([], ["--run"], ["--observe"], ["--interact", "--check"], ["--interact", "--host", "another"]):
            with self.assertRaises(ValueError):
                compact.parse(args)
        self.assertEqual(compact.parse(["--check"]), "check")
        self.assertEqual(compact.parse(["--interact"]), "interact")

    def test_separate_registration(self):
        old = compact.layout.plan("interact", compact.PARENT)
        new = compact.plan("new")
        self.assertEqual(new["compact_parent"], compact.PARENT)
        self.assertEqual(new["inputs"], "new")
        self.assertEqual((new["transition_ms"], new["launcher_ms"]), (250, 30000))
        self.assertEqual({k: new[k] for k in old}, old | dict(inputs="new"))
        self.assertEqual(new["source"], "unverified")
        self.assertFalse(new["score"])
        self.assertIs(compact.Supervisor.verify, compact.original.Supervisor.verify)
        for count in (58, 59, 60):
            with self.assertRaises(ValueError):
                compact.validate({str(k): b"x" for k in range(count)})

    def test_original_host_wrong_pid_and_repeat_refused(self):
        p = Pipes()
        p.prepare()
        p.start_host(18080)
        p.stamp("host_prepared_ns")
        p.host.args = [compact.original.HOST]
        with self.assertRaises(ValueError):
            p.handoff(p.host)
        p.host.args = [compact.HOST]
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
            self.assertEqual(p.diagnostics["host_first_failure"], dict(ns=20, code="fail_focus"))

    def test_no_inferred_click_or_failure(self):
        raw = b"prepared\n10 ready\n11 verified\n12 activation_down\n13 activation_up\n14 finish\n"
        row = compact.native_log(raw)
        self.assertIsNone(row["host_first_failure"])
        self.assertEqual(row["host_stderr_sha256"], compact.base.sha(raw))
        self.assertEqual((row["host_activation_down"], row["host_activation_up"]), (1, 1))
        malformed = b"\xff\n10 fail_unknown\nwrong fail_input\n11 fail_focus"
        self.assertIsNone(compact.native_log(malformed)["host_first_failure"])
        for reason in compact.FAILURES:
            row = compact.native_log(f"11 {reason}\n12 fail_output\n".encode())
            self.assertEqual(row["host_first_failure"], dict(ns=11, code=reason))
