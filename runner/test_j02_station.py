"""Synthetic clocks, gateway state and adapter doubles only. No listener or simulation."""

import unittest

from runner import j02_station as cell


class Memory:
    def __init__(self):
        self.now = 0
        self.step = 0
        self.cost = 0
        self.jump = 1
        self.end = 4
        self.calls = []
        self.gateway = cell.j02_gateway.Station("test", cell.j02_gateway.digest(b"test"), clock=self.clock)
        self.trial = cell.Trial(self, clock=self.clock, sleep=self.sleep)
        self.connect_at = 0
        self.halted = False

    def clock(self):
        return self.now

    def sleep(self, delay):
        self.now += round(delay * cell.SECOND)
        if self.gateway.beat is None and self.now >= self.connect_at:
            self.gateway.state()

    def advance(self):
        self.calls.append(self.now)
        self.now += self.cost
        self.step += self.jump
        if self.step == self.end:
            self.gateway.halt("synthetic_end")
            return False
        return True

    def halt(self):
        self.halted = True


class SingleTrial(unittest.TestCase):
    def test_first_state_starts_one_epoch(self):
        m = Memory()
        m.connect_at = 3 * cell.SECOND
        self.assertEqual(m.trial.drive()["reason"], "synthetic_end")
        self.assertEqual(m.calls, [m.connect_at + i * cell.DT for i in range(4)])
        self.assertTrue(m.halted)
        self.assertEqual(m.gateway.state()["enabled"], [])
        end = m.now
        m.trial.hold()
        self.assertEqual(m.now - end, 20 * cell.SECOND)
        self.assertEqual(m.step, 4)
        with self.assertRaises(RuntimeError):
            m.trial.drive()

    def test_timeout_before_first_state(self):
        m = Memory()
        m.connect_at = 16 * cell.SECOND
        self.assertEqual(m.trial.drive()["reason"], "first_connection_timeout")
        self.assertEqual(m.now, 15 * cell.SECOND)
        self.assertEqual(m.calls, [])

    def test_heartbeat_is_never_generated_by_runner(self):
        m = Memory()
        m.end = 1001
        self.assertEqual(m.trial.drive()["reason"], "signal_lost")
        self.assertEqual(m.step, 1000)
        self.assertEqual(m.now - m.gateway.beat, 2 * cell.SECOND)

    def test_cancel_and_read_only_exit(self):
        m = Memory()
        m.trial.cancel()
        self.assertEqual(m.trial.drive()["reason"], "interrupted")
        m.trial.hold()
        self.assertEqual(m.now, 0)
        self.assertEqual(m.calls, [])

    def test_lag_guards(self):
        for delay in (503_000_000, 5_000_000):
            m = Memory()
            m.cost = delay
            m.end = 500
            self.assertEqual(m.trial.drive()["reason"], "clock_lag")
            self.assertEqual(m.step, len(m.calls))
            self.assertLess(m.step, m.end)

    def test_no_skipped_steps(self):
        for delta in (0, 2):
            m = Memory()
            m.jump = delta
            with self.assertRaises(ValueError):
                m.trial.drive()
            self.assertEqual(m.gateway.terminal["reason"], "step_gap")
            self.assertTrue(m.halted)

    def test_invalid_table_or_history(self):
        for raw in (b"fake", b"", b"SA00000001 A", None):
            with self.assertRaises(ValueError):
                cell.inputs(raw, [])
        a = "SA00000001"
        for rows in ([[a, a]], [[a], []], [["SA00000002", a]], [["private"]], [[1]], None):
            with self.assertRaises(ValueError):
                cell.history(rows)
        rows = [[a]]
        new = cell.history(rows)
        rows[0].clear()
        self.assertEqual(new, [[a]])
        self.assertEqual(cell.history([]), [])

    def test_stop_without_a_final_step(self):
        m = Memory()

        def abort():
            m.trial.cancel()
            return False

        m.advance = abort
        self.assertEqual(m.trial.drive()["reason"], "interrupted")
        self.assertTrue(m.halted)
        self.assertEqual(m.step, 0)

    def test_stale_heartbeat_never_starts(self):
        m = Memory()
        m.gateway.state()
        m.now = 2 * cell.SECOND
        self.assertEqual(m.trial.drive()["reason"], "signal_lost")
        self.assertEqual(m.calls, [])

    def test_guard_budget(self):
        self.assertGreater(cell.MAX_STEPS, 3581 + 90000 + 13550 + 10)
        self.assertEqual(cell.MAX_STEPS * cell.DT, 230 * cell.SECOND)

    def test_exception_latches_and_retains_terminal(self):
        m = Memory()

        def broken():
            raise ValueError("private failure")

        m.advance = broken
        with self.assertRaises(ValueError):
            m.trial.drive()
        self.assertTrue(m.trial.closed)
        self.assertTrue(m.halted)
        self.assertEqual(m.gateway.terminal["reason"], "execution")
        self.assertNotIn("private failure", str(m.gateway.state()))
