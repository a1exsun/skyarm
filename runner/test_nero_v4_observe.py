"""Observation protocol fixtures only. No server, physics or native window."""

import unittest

from runner import nero_v4_cell as cell
from runner import nero_v4_observe as observe
from runner import test_nero_foreground as memory


class Marker(memory.Marker):
    def __truediv__(self, name):
        return name if name == observe.HOST else super().__truediv__(name)


class Pipes(memory.Memory, observe.Observe):
    def __init__(self):
        super().__init__()
        self.snapshot = Marker()
        self.interrupt = None

    def start_host(self, port):
        super().start_host(port)
        self.host.args = [observe.HOST]

    def closed(self):
        if self.interrupt == "focus":
            self.host.code = 13
            return False
        if self.interrupt is not None:
            self.inputs.append(self.interrupt)
            return False
        self.station.code = 1
        return True


def report():
    return dict(
        status="no_selection",
        terminal="no_selection",
        attempts=0,
        heartbeat_ns=[i * 1_000_000_000 for i in range(12)],
        steps=7000,
        receipts=[],
        first_control=None,
        clock=dict(paused=False, lag_tripped=False),
        timeline=[
            dict(kind="published", frame=1, step=2000, ns=10),
            dict(kind="state", served_frame=1, ns=20),
            dict(kind="preview", channel="rgb", served_frame=1, ns=30),
            dict(kind="preview", channel="depth", served_frame=1, ns=40),
            dict(kind="terminal", frame=1, status="no_selection", step=7000, ns=10_000_000_010),
        ],
    )


class ObservationTests(unittest.TestCase):
    def test_no_selection_is_not_success(self):
        driver = Pipes()
        driver.prepare()
        self.assertEqual(driver.supervise(), "sealed")
        self.assertEqual((driver.station_exit, driver.host_exit), (1, 0))
        driver.observed = observe.no_input(report(), dict(edges=[], clicks=[]))
        self.assertTrue(driver.observed)
        driver.confirm = True
        self.assertEqual(driver.hold(True), "confirmed")
        self.assertTrue(driver.outputs[-1].startswith("SEALED "))
        self.assertEqual(driver.background.lines, [b"yield 110\n", b"stopped\n"])

    def test_focus_loss_and_external_stop(self):
        for interrupt, reason in (
            ("focus", "window_closed"),
            (b"stop\n", "stop"),
            (b"takeover\n", "takeover"),
            (b"", "control_eof"),
        ):
            driver = Pipes()
            driver.prepare()
            driver.interrupt = interrupt
            self.assertEqual(driver.supervise(), reason)
            self.assertIn(b"takeover\n", driver.station.lines)
            self.assertTrue(driver.host.reaped and driver.station.reaped)
            self.assertNotIn(b"stopped\n", driver.background.lines)

    def test_invalid_observation_requires_confirmation(self):
        driver = Pipes()
        driver.prepare()
        driver.close_at = 1
        driver.inputs = [f"stopped {driver.enable_token}\n".encode()]
        self.assertEqual(driver.hold(True), "manual_close")
        self.assertTrue(driver.outputs[-2].startswith("FAILED "))
        self.assertEqual(driver.background.lines, [])

    def test_tampering_and_lost_signal(self):
        native = dict(edges=[], clicks=[])
        for change in (
            dict(status="signal_lost"),
            dict(first_control=0),
            dict(receipts=[{}]),
            dict(attempts=1),
            dict(steps=0),
            dict(heartbeat_ns=[0, 2_000_000_000, 11_000_000_000]),
        ):
            self.assertFalse(observe.no_input(report() | change, native))
        for change in (dict(edges=[{}]), dict(clicks=[{}])):
            self.assertFalse(observe.no_input(report(), native | change))
        for index, change in ((3, dict(served_frame=2)), (4, dict(ns=100)), (2, dict(channel="depth"))):
            item = report()
            item["timeline"][index].update(change)
            self.assertFalse(observe.no_input(item, native))

    def test_read_only_page(self):
        for action in ("select", "confirm", "pick_place", "refresh", "estop"):
            page = cell.ObservationPage(cell.live.base.Mailbox())
            self.assertEqual(page._enabled(), ["estop"])
            self.assertEqual(page.command(dict(action=action))["result"], "rejected")
            self.assertTrue(page.box.stop.is_set() and page.box.pending.empty())
            self.assertEqual(page._enabled(), [])
            self.assertEqual(page.timeline[-1]["kind"], "command")
            self.assertEqual(page.failure, "operator_stop" if action == "estop" else "unexpected_input")
