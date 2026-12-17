"""Single-use trusted plant boundary. No sample lookup, custody handle or scoring."""

import json
import os
import stat
import time
from pathlib import Path

import numpy as np

from cockpit import j02_gateway
from runner import j02_cell, j02_station
from sim import nero_operator as plant


def require(ok):
    if not ok:
        raise ValueError("invalid private station binding")


def array_pin(value):
    require(not value.dtype.hasobject)
    return [value.dtype.str, value.shape, j02_gateway.digest(value.tobytes(order="C"))]


def assembly(initial, model, home):
    """Independent implementation of the pre-motion three_binding fingerprint."""
    require(type(initial) is str and initial)
    require(type(home) is np.ndarray and home.dtype == np.float64 and home.shape == (16,) and np.isfinite(home).all())
    fields = {}
    for prefix, obj in (("", model), ("opt.", model.opt)):
        for key in dir(obj):
            if key.startswith("_"):
                continue
            value = getattr(obj, key)
            if isinstance(value, np.ndarray):
                fields[prefix + key] = array_pin(value)
            elif isinstance(value, (float, int)):
                fields[prefix + key] = value
    data = [j02_gateway.digest(initial.encode("utf-8")), fields, array_pin(home)]
    return j02_gateway.digest(json.dumps(data, sort_keys=True, separators=(",", ":"), allow_nan=False).encode())


def token(value, length):
    return type(value) is str and len(value) == length and all(c in "0123456789abcdef" for c in value)


class PrivateEvents(list):
    """Stamp the existing root event at creation without changing the public gateway schema."""

    def __init__(self, session_event, release, received):
        super().__init__([session_event])
        self.release = release
        self.received = received

    def append(self, row):
        if row["kind"] == "root":
            require(len(self) == 1 and row["ns"] > self.received and "release_sha256" not in row)
            row = dict(row, release_sha256=self.release)
        super().append(row)


class Binding:
    """The only opening transition. The reply must arrive on the trusted single-item channel."""

    def __init__(self, station, stamp):
        self.station = station
        self.session = station.session
        self.stamp = stamp
        self.used = False
        require(token(self.session, 32) and token(stamp, 64))
        self.event = json.loads(json.dumps(station.events[0], allow_nan=False))
        require(self.event["kind"] == "session" and self.event["session"] == self.session and self.event["step"] == 0)
        self.rules = station.rules

    def request(self):
        return dict(session=self.session, assembly_sha256=self.stamp)

    def consume(self, station, reply, current):
        with station.lock:
            try:
                require(station is self.station and not self.used)
                self.used = True
                require(type(reply) is dict and reply.keys() == {"session", "assembly_sha256", "release_sha256"})
                release = reply["release_sha256"]
                require(token(release, 64) and release not in (self.stamp, "0" * 64))
                require(token(reply["session"], 32) and token(reply["assembly_sha256"], 64))
                require(reply == self.request() | dict(release_sha256=release))
                require(station.session == self.session and station.rules == self.rules and current == self.stamp)
                require(station.events == [self.event] and station.step == station.frame == 0 and station.beat is None)
                require(not station.stop.is_set() and station.terminal is None and station.pending is None)
                received = time.monotonic_ns()
                require(self.event["ns"] < received)
                station.events = PrivateEvents(self.event, release, received)
                return dict(assembly_sha256=self.stamp, release_sha256=release, release_received_ns=received)
            except BaseException:
                self.used = True
                self.station.halt("interrupted")
                raise


class _Operator(plant.Operator):
    """Inherit the complete capture, integration and archive path, never the fixture constructor."""

    def __init__(self, initial, model, rules, prior_reads):
        text, history = j02_station.inputs(rules, prior_reads)
        require(type(initial) is str and initial and type(model) is plant.trial.m.MjModel)
        require(model.ncam == 7 and model.nsensordata == 30 and model.nu == 17 and model.opt.timestep == 0.002)
        self.expected = None
        self.initial = initial
        self.fixture = 0  # Report compatibility only. Never used to choose a model.
        self.station = plant.prior.Cell(model)
        self.receivers = np.array([model.geom("receive_" + name).id for name in plant.idx.LANES])
        self.gate = plant.feed_transfer.Gate()
        self.rest = plant.planner.home(plant.planner.press.Arm())
        self.trace = plant.Trace()
        self.receipts = []
        self.images = []
        self.step = self.stable = 0
        self.phases = {}
        self.cmd = self.first = self.base = self.anchor = self.ranges = self.plan = self.side = None
        self.error = self.folder = self.occupancy = self.start_ns = None
        images = self.images

        def review(shot, point):
            return bool(images and plant.printed.review(images[0], shot, point))

        self.gateway = j02_gateway.Station(
            text, j02_station.RULES, prior_reads=history, review=review, execute=True, refresh=False
        )

    def stamp(self):
        require(self.step == self.station.shots == 0 and self.station.data.time == 0)
        return assembly(self.initial, self.station.model, self.rest)

    def advance(self):
        if self.step == 0:
            log = self.gateway.events
            if not (
                isinstance(log, PrivateEvents)
                and len(log) > 1
                and log[1]["kind"] == "root"
                and log[1]["release_sha256"] == log.release
                and self.gateway.beat is not None
                and self.stamp() == self.expected
            ):
                self.halt()
                return False
        return super().advance()


class Pending:
    """Private process API. Construct once per independent model, including repeat codes."""

    def __init__(self, initial, model, rules, prior_reads):
        op = _Operator(initial, model, rules, prior_reads)
        self._trial = j02_cell.Online(op)
        self._binding = Binding(op.gateway, op.stamp())

    def request(self):
        return self._binding.request()

    def cancel(self):
        self._trial.cancel()

    def run(self, reply, port_fd):
        trial = self._trial
        try:
            fields = self._binding.consume(trial.gateway, reply, trial.op.stamp())
            trial.timing.update(fields)
            trial.op.expected = fields["assembly_sha256"]
            root = j02_cell.ROOT
            require(root.name == "snapshot" and root == Path.cwd())
            require(type(port_fd) is int and port_fd > 2 and stat.S_ISFIFO(os.fstat(port_fd).st_mode))
            require(stat.S_ISFIFO(os.fstat(0).st_mode))
            os.umask(0o077)
            assets = {key: (root / "cockpit" / (key[1:] or "j02.html")).read_bytes() for key in j02_gateway.PINS}
            require(not trial.cancelled.is_set() and not trial.gateway.stop.is_set())
            return j02_cell.launch(trial, "interact", assets, port_fd)
        except BaseException:
            trial.cancel()
            raise
