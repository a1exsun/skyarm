"""One local three-exposure trial. No automatic inputs, listener or scoring."""

import json
import threading
import time

from cockpit import j02_gateway

RULES = "94a48df244d9a583f89ebb591eb19089c01b0a897c902d0133b83f11d7041e41"
RULES_V2 = "9ee975be8eb96ac90878ee524cec40b5bcd27504f7497945e8d113bff510db5b"
SECOND = 1_000_000_000
DT = 2_000_000
MAX_STEPS = 115_000


def inputs(raw, prior_reads):
    if (
        type(raw) is not bytes
        or j02_gateway.digest(raw) not in (RULES, RULES_V2)
        or (j02_gateway.RULES_SHA256, j02_gateway.RULES_V2) != (RULES, RULES_V2)
    ):
        raise ValueError("unregistered public rules")
    return raw.decode("utf-8"), history(prior_reads)


def history(prior_reads):
    if type(prior_reads) is not list or len(prior_reads) > 1:
        raise ValueError("invalid group history")
    for row in prior_reads:
        if (
            type(row) is not list
            or len(row) > 64
            or not all(
                type(v) is str and len(v) == 10 and v.startswith("SA") and v[2:].isascii() and v[2:].isdigit()
                for v in row
            )
            or row != sorted(set(row))
        ):
            raise ValueError("invalid public reads")
    return [row.copy() for row in prior_reads]


def build(fixture, rules, prior_reads):
    """Private launcher boundary. Give only trial.gateway to the pinned page transport."""
    text, history = inputs(rules, prior_reads)
    if type(fixture) is not int or fixture not in range(128):
        raise ValueError("invalid development fixture")
    from sim.nero_operator import Operator

    return Trial(Operator(fixture, text, j02_gateway.digest(rules), history))


class Trial:
    """One simulation owner. The launching thread closes transport before seal()."""

    def __init__(self, op, *, clock=time.monotonic_ns, sleep=time.sleep):
        self.op = op
        self.gateway = op.gateway
        self.clock, self.sleep = clock, sleep
        self.cancelled = threading.Event()
        self.started = self.closed = self.sealed = False
        self.epoch = self.over = None
        self.peak = -1
        self.timing = dict(
            session=self.gateway.session,
            source="unverified",
            score=False,
            rules_sha256=self.gateway.rules_sha256,
            expected_assets=dict(j02_gateway.PINS),
            dt_ns=DT,
            stages=[],
        )

    def cancel(self):
        """May be called independently. Only the simulation owner touches the adapter."""
        self.cancelled.set()
        self.gateway.halt("interrupted")

    def guard(self, now):
        s = self.gateway
        if self.cancelled.is_set() or s.stop.is_set() or s.terminal is not None:
            return False
        if now >= self.limit:
            s.halt("timeout")
            return False
        with s.lock:
            if s.beat is not None and now - s.beat >= 2 * SECOND:
                s.halt("signal_lost")
                return False
        return True

    def pace(self, k):
        target = self.epoch + k * DT
        now = self.clock()
        while now < target:
            self.sleep((target - now) / SECOND)
            now = self.clock()
        lag = now - target
        phase = self.gateway.phase
        if lag > self.peak:
            self.peak = lag
            self.timing["peak"] = dict(step=k, ns=now, lag_ns=lag, phase=phase)
        if lag <= 250_000_000:
            self.over = None
        elif self.over is None:
            self.over = target
        if lag > 500_000_000 or self.over is not None and target - self.over >= 250_000_000:
            self.gateway.halt("clock_lag")
            return False
        stages = self.timing["stages"]
        if not stages or stages[-1]["phase"] != phase:
            stages.append(dict(step=k, ns=now, phase=phase))
        return self.guard(now)

    def drive(self):
        """Call after transport preparation. Only an actual state request starts the epoch."""
        if self.started:
            raise RuntimeError("single use")
        self.started = True
        s = self.gateway
        start = self.clock()
        self.timing["waiting_ns"] = start
        self.limit = start + 260 * SECOND
        try:
            if self.op.step != 0 or s.frame != 0:
                raise ValueError("dirty trial")
            while self.guard(self.clock()):
                now = self.clock()
                if now - start >= 15 * SECOND:
                    s.halt("first_connection_timeout")
                    break
                if s.beat is not None:
                    self.epoch = now
                    self.timing["epoch_ns"] = now
                    self.integrate()
                    break
                self.sleep(0.01)
        except BaseException:
            s.halt("execution")
            raise
        finally:
            self.timing.update(end_ns=self.clock(), steps=self.op.step)
            if s.terminal is None:
                s.halt("interrupted")
            if s.stop.is_set():
                self.op.halt()
            self.closed = True
        return s.terminal.copy()

    def integrate(self):
        s = self.gateway
        for k in range(MAX_STEPS):
            if not self.pace(k):
                return
            more = self.op.advance()
            actual = self.op.step
            if (
                type(more) is not bool
                or type(actual) is not int
                or actual != k + 1
                and not (more is False and actual == k)
            ):
                s.halt("step_gap")
                raise ValueError("nonconsecutive integration")
            if not more:
                return
        s.halt("timeout")

    def hold(self):
        """Keep the terminal page readable without advancing or issuing heartbeats."""
        if not self.closed or self.sealed:
            raise RuntimeError("not terminal")
        deadline = self.timing["end_ns"] + 20 * SECOND
        while not self.cancelled.is_set():
            left = deadline - self.clock()
            if left <= 0:
                return
            self.sleep(min(0.05, left / SECOND))

    def seal(self):
        if not self.closed or self.sealed:
            raise RuntimeError("not sealable")
        self.sealed = True
        folder = self.op.seal()
        raw = (folder / "report.json").read_bytes()
        report = json.loads(raw)
        if (
            report["session"] != self.gateway.session
            or report["source"] != "unverified"
            or report["rules_sha256"] != self.gateway.rules_sha256
            or report["steps"] != self.op.step
            or report["terminal"] != self.gateway.terminal
            or report["public_reads"] != sorted(self.gateway.public_reads)
            or report["sha256"]["events.json"] != j02_gateway.digest((folder / "events.json").read_bytes())
        ):
            raise ValueError("inconsistent sealed report")
        self.timing.update(
            report_sha256=j02_gateway.digest(raw),
            sealed_ns=self.clock(),
            public_reads=sorted(self.gateway.public_reads),
        )
        with (folder / "runner.json").open("x", encoding="utf-8") as stream:
            json.dump(self.timing, stream, allow_nan=False, sort_keys=True, separators=(",", ":"))
        return folder
