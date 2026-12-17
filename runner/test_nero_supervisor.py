"""Memory-only control pipes and child lifetimes. Never construct the local launcher."""

import unittest

from runner import nero_supervisor as supervisor


class Child:
    def __init__(self):
        self.stdin = self
        self.lines = []
        self.code = None
        self.reaped = False
        self.hung = False
        self.signals = []

    def poll(self):
        return self.code

    def write(self, data):
        self.lines.append(data)
        if data == b"finish\n":
            self.code = 0

    def flush(self):
        pass

    def close(self):
        if self.code is None and not self.hung:
            self.code = 13

    def wait(self, timeout):
        if self.code is None:
            raise supervisor.subprocess.TimeoutExpired("fixture", timeout)
        self.reaped = True
        return self.code

    def terminate(self):
        self.signals.append("terminate")

    def kill(self):
        self.signals.append("kill")
        self.code = -9


class Memory(supervisor.Supervisor):
    def __init__(self, scenario):
        super().__init__()
        self.scenario = scenario
        self.t = 0
        self.bound = False

    def now(self):
        return self.t

    def sleep(self, seconds):
        self.t += seconds
        if self.scenario == "takeover":
            self.cancel()

    def start_station(self):
        self.station = Child()

    def port(self):
        return None if self.scenario == "port" else 18080

    def bind(self):
        if self.scenario == "bind":
            raise ValueError("binding failed")
        self.bound = True

    def start_host(self, port):
        if not self.bound or port != 18080:
            raise AssertionError("registration order")
        self.host = Child()
        if self.scenario == "start_failure":
            raise OSError("broken fixture pipe")

    def online(self):
        return self.scenario != "online"

    def closed(self):
        if self.scenario == "host_closed":
            self.host.code = 13
        if self.scenario in ("terminal", "signal_lost"):
            self.station.code = int(self.scenario == "signal_lost")
            return True
        return False


class Supervision(unittest.TestCase):
    def test_binding(self):
        reg = supervisor.registration(100)
        fields = supervisor.handshake(reg).decode().strip().split(" ")
        self.assertEqual(
            fields,
            [reg["window"], reg["session"], "100", "420000000100", supervisor.digest(reg), reg["commitments"][0]],
        )
        a = supervisor.binding(reg, "a" * 64)
        self.assertNotEqual(a, supervisor.binding(reg, "b" * 64))
        self.assertNotEqual(a, supervisor.binding(dict(reg, registered_ns=200), "a" * 64))
        with self.assertRaises(ValueError):
            supervisor.binding(reg, "a" * 32)
        driver = Memory("bind")
        self.assertEqual(driver.supervise(), "binding failed")
        self.assertIsNone(driver.host)
        self.assertTrue(driver.station.reaped)

    def test_ready_timeout(self):
        for phase in ("port", "online", "closed"):
            driver = Memory(phase)
            self.assertEqual(driver.supervise(), phase)
            self.assertTrue(driver.station.reaped)
            if phase == "port":
                self.assertIsNone(driver.host)
            else:
                self.assertTrue(driver.host.reaped)
                self.assertEqual(driver.host.lines, [b"takeover\n"])

    def test_takeover(self):
        driver = Memory("takeover")
        self.assertEqual(driver.supervise(), "takeover")
        for child in (driver.station, driver.host):
            self.assertEqual(child.lines, [b"takeover\n"])
            self.assertTrue(child.reaped)

    def test_terminal(self):
        driver = Memory("terminal")
        self.assertEqual(driver.supervise(), "sealed")
        self.assertEqual(driver.host.lines, [b"finish\n"])
        self.assertEqual(driver.station.lines, [])
        self.assertTrue(driver.host.reaped and driver.station.reaped)
        self.assertEqual((driver.station_exit, driver.host_exit), (0, 0))

    def test_signal_lost(self):
        driver = Memory("signal_lost")
        self.assertEqual(driver.supervise(), "sealed")
        self.assertEqual((driver.station_exit, driver.host_exit), (1, 0))
        self.assertTrue(driver.host.reaped and driver.station.reaped)

    def test_host_closed(self):
        driver = Memory("host_closed")
        self.assertEqual(driver.supervise(), "window_closed")
        self.assertEqual(driver.station.lines, [b"takeover\n"])
        self.assertTrue(driver.host.reaped and driver.station.reaped)

    def test_kill_fallback(self):
        child = Child()
        child.hung = True
        self.assertEqual(supervisor.reap(child, 1), -9)
        self.assertEqual(child.signals, ["terminate", "kill"])
        self.assertTrue(child.reaped)

    def test_start_failure(self):
        driver = Memory("start_failure")
        with self.assertRaises(OSError):
            driver.supervise()
        self.assertTrue(driver.host.reaped and driver.station.reaped)
