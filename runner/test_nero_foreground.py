"""In-memory foreground handshake and teardown. No windows, files or child processes."""

import unittest

from runner import nero_foreground as fg
from runner import test_nero_supervisor as fixtures


class Background(fixtures.Child):
    pid = 109

    def write(self, data):
        super().write(data)
        if data == b"stopped\n":
            self.code = 0


class Marker:
    def __truediv__(self, name):
        if name == fg.base.HOST_V3:
            return name
        if name != "online":
            raise AssertionError(name)
        return self

    def is_file(self):
        return True


class Memory(fg.Foreground):
    def __init__(self):
        fg.base.Supervisor.__init__(self)
        self.diagnostics = {}
        self.snapshot = Marker()
        self.enabled = self.disconnected = False
        self.background = None
        self.enable_token = "a" * 32
        self.inputs = []
        self.outputs = []
        self.t = 0
        self.close_at = 400
        self.confirm = False
        self.allow = True
        self.visible = True
        self.chunks = [b"prepared\nactivating\nready\n"]
        self.reg = fg.base.registration(10)
        self.response = b"yielded\n"

    def now(self):
        return self.t

    def sleep(self, seconds):
        self.t += seconds
        if self.t >= self.close_at:
            self.background.code = 13
        if self.t > 500:
            raise AssertionError("unbounded test")

    def start_background(self):
        self.background = Background()

    def background_bytes(self):
        if not self.visible:
            return None
        if self.chunks:
            return self.chunks.pop(0)
        if self.background.lines and self.response is not None:
            line, self.response = self.response, None
            return line
        return None

    def host_prepared(self):
        return True

    def incoming(self):
        return self.inputs.pop(0) if self.inputs else None

    def announce(self, line):
        self.outputs.append(line)
        kind, *fields = line.split()
        if kind == "READY" and self.allow:
            self.inputs.append(f"enable {fields[-1]}\n".encode())
        if kind in {"SEALED", "FAILED"} and self.confirm:
            self.inputs.append(f"stopped {fields[-1]}\n".encode())

    def start_station(self):
        if not self.enabled:
            raise AssertionError("early start")
        self.station = fixtures.Child()

    def port(self):
        return 18080

    def bind(self):
        self.record = dict(page_session_sha256="d" * 64)

    def start_host(self, port):
        self.host = fixtures.Child()
        self.host.pid = 110
        self.host.args = [fg.base.HOST_V3]
        self.notify_host(self.host)

    def closed(self):
        return False


class ForegroundTests(unittest.TestCase):
    def test_fragmented_ready_and_distinct_deadlines(self):
        for data, reason, elapsed in (
            ([], "prepared", 15),
            ([b"prepared\n"], "activating", 180),
            ([b"prepared\nactivating\n"], "background", 15),
        ):
            driver = Memory()
            driver.chunks = data
            with self.assertRaisesRegex(TimeoutError, reason):
                driver.prepare()
            self.assertAlmostEqual(driver.t, elapsed, delta=0.06)
            self.assertFalse(driver.enabled)
            self.assertFalse(any(driver.enable_token in line for line in driver.outputs))
        driver = Memory()
        driver.chunks = [b"pre", b"pared\nactiva", b"ting\nready\n"]
        driver.prepare()
        self.assertTrue(driver.enabled)
        self.assertEqual([e["phase"] for e in driver.events], ["background", "enable"])

    def test_inactive_before_consent_is_final(self):
        driver = Memory()
        driver.chunks.extend([None, b"inactive\n"])
        with self.assertRaisesRegex(InterruptedError, "background_inactive"):
            driver.prepare()
        self.assertFalse(driver.enabled)
        self.assertIsNone(driver.station)
        self.assertIn("background_inactive_ns", driver.diagnostics)
        driver.confirm = True
        driver.inputs.clear()
        self.assertEqual(driver.hold(False), "confirmed")
        self.assertEqual(driver.background.lines, [b"stopped\n"])

    def test_non_ready_messages_never_issue_token(self):
        for data in (b"ready\n", b"prepared\nready\n", b"prepared\nactivating\nready\nready\n", b"", b"X" * 129):
            driver = Memory()
            driver.chunks = [data]
            with self.assertRaises(ValueError):
                driver.prepare()
            self.assertFalse(driver.enabled)
            self.assertFalse(any(driver.enable_token in line for line in driver.outputs))

    def test_takeover_between_handoff_and_registration(self):
        driver = Memory()
        driver.prepare()
        driver.inputs = [None, None, b"takeover\n"]
        self.assertEqual(driver.supervise(), "takeover")
        self.assertEqual(driver.background.lines, [b"yield 110\n"])
        self.assertEqual(driver.host.lines, [b"takeover\n"])

    def test_handoff_checks_child_and_is_single_use(self):
        driver = Memory()
        driver.prepare()
        driver.start_host(18080)
        with self.assertRaises(ValueError):
            driver.handoff(driver.host)
        driver.stamp("host_prepared_ns")
        with self.assertRaises(ValueError):
            driver.handoff(fixtures.Child())
        driver.host.pid = 111
        with self.assertRaises(ValueError):
            driver.handoff(driver.host)
        driver.host.pid = 110
        driver.host.args = [fg.base.HOST]
        with self.assertRaises(ValueError):
            driver.handoff(driver.host)
        self.assertEqual(driver.background.lines, [])
        driver.host.args = [fg.base.HOST_V3]
        driver.handoff(driver.host)
        with self.assertRaises(ValueError):
            driver.handoff(driver.host)
        self.assertEqual(driver.background.lines, [b"yield 110\n"])
        self.assertEqual(driver.host.lines, [])

    def test_host_prepare_is_exact_and_cannot_be_skipped(self):
        for raw in (b"", b"pre", b"prepared"):
            self.assertFalse(fg.Foreground.prepared_line(raw))
        self.assertTrue(fg.Foreground.prepared_line(b"prepared\n"))
        for raw in (b"ready\n", b"prepared\r\n", b" prepared\n"):
            with self.assertRaises(ValueError):
                fg.Foreground.prepared_line(raw)
        driver = Memory()
        driver.prepare()
        driver.host_prepared = lambda: False
        self.assertEqual(driver.supervise(), "online")
        self.assertEqual(driver.background.lines, [])
        self.assertEqual(driver.host.lines, [b"takeover\n"])
        self.assertAlmostEqual(driver.t, 30, delta=0.06)

    def test_reject_legacy_bytes_even_at_right_path(self):
        class WrongVersion:
            def resolve(self):
                return self

            def is_file(self):
                return True

            def read_bytes(self):
                return b"wrong version"

        with self.assertRaisesRegex(ValueError, "unreviewed"):
            fg.base.read(WrongVersion(), fg.base.HOST_V3_SHA)

    def test_inactive_duplicate_or_timeout_never_registers(self):
        for reply in (b"inactive\n", b"yielded\nyielded\n", b"lost\n", None):
            driver = Memory()
            driver.prepare()
            driver.response = reply
            self.assertNotEqual(driver.supervise(), "sealed")
            self.assertEqual(driver.host.lines, [b"takeover\n"])
            self.assertEqual(driver.station.lines, [b"takeover\n"])
            self.assertEqual(driver.background.lines, [b"yield 110\n"])
            self.assertFalse(any(line.startswith("HOST_ONLINE") for line in driver.outputs))

    def test_focus_loss_after_registration(self):
        driver = Memory()
        driver.prepare()
        driver.start_host(18080)
        self.assertFalse(driver.online())
        self.assertFalse(driver.online())
        self.assertEqual(driver.host.lines, [fg.base.handshake(driver.reg)])
        driver.host.code = 13
        with self.assertRaisesRegex(ValueError, "premature_exit"):
            driver.online()

    def test_host_mode_is_not_a_path(self):
        self.assertEqual(fg.base.host_artifact(), (fg.base.HOST, fg.base.HOST_SHA))
        self.assertEqual(fg.base.host_artifact(True), (fg.base.HOST_V3, fg.base.HOST_V3_SHA))
        for value in (1, "Host-v3", None, fg.base.HOST):
            with self.assertRaises(ValueError):
                fg.base.host_artifact(value)

    def test_no_ready_can_still_confirm_release(self):
        driver = Memory()
        driver.visible = False
        with self.assertRaises(TimeoutError):
            driver.prepare()
        self.assertIsNone(driver.station)
        driver.confirm = True
        self.assertEqual(driver.hold(False), "confirmed")
        trace = driver.diagnostics
        self.assertNotIn("ready_received_ns", trace)
        self.assertEqual(trace["exit_code"], 0)
        stamps = [
            trace[key]
            for key in (
                "launch_ns",
                "spawned_ns",
                "ready_timeout_ns",
                "prompt_sent_ns",
                "external_confirmed_ns",
                "pipe_flushed_ns",
                "reaped_ns",
            )
        ]
        self.assertEqual(stamps, sorted(stamps))
        self.assertNotIn(driver.release_token, str(trace))

    def test_pipe_flush_does_not_prove_read_or_clean_exit(self):
        for hung, code in ((False, 13), (True, -9)):
            driver = Memory()
            driver.prepare()
            driver.background = fixtures.Child()
            driver.background.hung = hung
            driver.confirm = True
            self.assertEqual(driver.hold(False), "release_error")
            trace = driver.diagnostics
            self.assertIn("pipe_flushed_ns", trace)
            self.assertEqual(trace["exit_code"], code)
            self.assertEqual("terminate_requested_ns" in trace, hung)
            self.assertEqual("kill_requested_ns" in trace, hung)
            self.assertEqual(driver.background.signals, ["terminate", "kill"] if hung else [])

    def test_timeout_remains_failed_even_if_child_handles_terminate(self):
        class Slow(fixtures.Child):
            def terminate(self):
                super().terminate()
                self.code = 0

        driver = Memory()
        driver.prepare()
        driver.background = Slow()
        driver.background.hung = True
        driver.confirm = True
        self.assertEqual(driver.hold(False), "release_error")
        self.assertEqual(driver.background.signals, ["terminate"])
        self.assertEqual(driver.diagnostics["exit_code"], 0)
        self.assertIn("terminate_requested_ns", driver.diagnostics)
        self.assertNotIn("kill_requested_ns", driver.diagnostics)

    def test_broken_pipe_preserves_background_until_manual_close(self):
        class Broken(Background):
            def write(self, data):
                raise BrokenPipeError

        driver = Memory()
        driver.prepare()
        driver.background = Broken()
        driver.confirm = True
        driver.close_at = 0.2
        self.assertEqual(driver.hold(False), "release_error")
        self.assertIn("pipe_failed_ns", driver.diagnostics)
        self.assertNotIn("pipe_flushed_ns", driver.diagnostics)
        self.assertEqual(driver.background.signals, [])
        self.assertEqual(driver.diagnostics["exit_code"], 13)

    def test_early_and_wrong_consent(self):
        for commands in (
            [b"enable " + b"a" * 32 + b"\n"],
            [None, b"enable wrong\n"],
            [None, b"stopped x\n"],
            [None, b""],
        ):
            driver = Memory()
            driver.inputs = commands
            with self.assertRaises(InterruptedError):
                driver.prepare()
            self.assertFalse(driver.enabled)
            self.assertIsNone(driver.station)

    def test_duplicate_or_cancel_after_ready(self):
        for command in (b"enable " + b"a" * 32 + b"\n", b"stop\n", b"takeover\n", b""):
            driver = Memory()
            driver.prepare()
            self.assertEqual(
                driver.outputs, ["BACKGROUND 109 awaiting_activation", "PREPARED 109", "READY 109 " + "a" * 32]
            )
            driver.inputs.append(command)
            with self.assertRaises(InterruptedError):
                driver.watch()
            self.assertIsNone(driver.station)

    def test_deadlines_do_not_release(self):
        for visible in (False, True):
            driver = Memory()
            driver.visible = visible
            driver.allow = False
            with self.assertRaisesRegex(TimeoutError, "enable" if visible else "prepared"):
                driver.prepare()
            self.assertIsNone(driver.station)
            self.assertEqual(driver.background.lines, [])

    def test_manual_close_stops_both(self):
        driver = Memory()
        driver.prepare()
        driver.close_at = 0.2
        self.assertEqual(driver.supervise(), "background_closed")
        self.assertEqual(driver.outputs[-1], "HOST_ONLINE 110 " + "d" * 64)
        for child in (driver.station, driver.host):
            self.assertEqual(child.lines[-1], b"takeover\n")
            self.assertTrue(child.reaped)
        self.assertEqual(driver.hold(False), "manual_close")
        self.assertEqual(driver.outputs[-1], "BACKGROUND_CLOSED")
        self.assertTrue(driver.background.reaped)

    def test_eof_in_operation_retains_background(self):
        driver = Memory()
        driver.prepare()
        driver.inputs = [None, None, b""]
        self.assertEqual(driver.supervise(), "control_eof")
        self.assertTrue(driver.disconnected)
        self.assertIsNone(driver.background.poll())
        driver.close_at = 0.2
        self.assertEqual(driver.hold(False), "manual_close")
        self.assertEqual(driver.background.lines, [b"yield 110\n"])

    def test_confirmation_only_after_seal(self):
        for complete in (False, True):
            driver = Memory()
            driver.prepare()
            driver.confirm = True
            driver.cancel()
            self.assertEqual(driver.hold(complete), "confirmed")
            self.assertNotEqual(driver.enable_token, driver.release_token)
            self.assertEqual(driver.outputs[-1].split()[0], "SEALED" if complete else "FAILED")
            self.assertEqual(driver.background.lines, [b"stopped\n"])
            self.assertTrue(driver.background.reaped)

    def test_invalid_release_cannot_dismiss(self):
        for command in (b"stopped " + b"a" * 32 + b"\n", b"stop\n", b"takeover\n", b"stopped\n", b"bad", b""):
            driver = Memory()
            driver.prepare()
            driver.inputs = [command]
            driver.close_at = 0.2
            self.assertEqual(driver.hold(False), "manual_close")
            self.assertEqual(driver.background.lines, [])

    def test_binding_uses_raw_ascii_once(self):
        reg = dict(registered_ns=1, expires_ns=20)
        session = "b" * 32
        page = fg.base.sha(session.encode("ascii"))
        record = fg.binding_record(reg, page, 10)
        fg.verify_binding(reg, record, session)
        self.assertEqual(
            record["binding_sha256"],
            fg.base.digest(dict(registration_sha256=fg.base.digest(reg), page_session_sha256=page)),
        )
        for wrong in (fg.base.digest(session), fg.base.sha(page.encode()), fg.base.digest(reg)):
            with self.assertRaises(ValueError):
                fg.verify_binding(reg, fg.binding_record(reg, wrong, 10), session)
        for bad in (dict(record, bound_ns=20), dict(record, binding_sha256=page), dict(record, session=session)):
            with self.assertRaises(ValueError):
                fg.verify_binding(reg, bad, session)
        with self.assertRaises(ValueError):
            fg.verify_binding(reg, record, page)
