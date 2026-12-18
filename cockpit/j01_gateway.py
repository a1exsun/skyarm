"""Single-page J01 simulation gateway. Only injected public observations and pinned page bytes."""

import hashlib
import json
import math
import re
import secrets
import threading
import time
from http.server import BaseHTTPRequestHandler, HTTPServer

from cockpit import nero_panel

LANES = ("A", "B", "C", "D", "Q")
TARGETS = dict(select="rgb", confirm="confirm", refresh="refresh", execute="execute", estop="stop")
COMMAND = set("session frame ack id action point lane previous click".split())
ASSETS = {"/": "text/html", "/j01.css": "text/css", "/j01.js": "text/javascript"}
CSP = (
    "default-src 'none'; script-src 'self'; style-src 'self'; connect-src 'self'; "
    "img-src 'none'; frame-src 'none'; worker-src 'none'; frame-ancestors 'none'; base-uri 'none'; form-action 'none'"
)
SECOND = 1_000_000_000
RULES_SHA256 = "94a48df244d9a583f89ebb591eb19089c01b0a897c902d0133b83f11d7041e41"


def check(condition):
    if not condition:
        raise ValueError("invalid public evidence")


def token(value):
    return type(value) is str and re.fullmatch("[0-9a-f]{32}", value) is not None


def integer(n):
    return type(n) is int and 0 <= n < 2**53


def finite(v):
    return type(v) in (int, float) and -1000000 <= v <= 1000000


def pixel(p):
    return type(p) is list and len(p) == 2 and all(integer(v) for v in p) and p[0] < 1280 and p[1] < 800


def digest(data):
    return hashlib.sha256(data).hexdigest()


def copy(value):
    return json.loads(json.dumps(value, allow_nan=False))


def exposure(raw, step, narrow=False):
    check(
        type(raw) is dict and set(raw) == set("shot geometry_step camera t codes rgb sha256 associated reasons".split())
    )
    shot, g, camera = raw["shot"], raw["geometry_step"], raw["camera"]
    check(integer(shot) and shot > 0 and integer(g) and g % 10 == 0 and g + 1 == step)
    check(type(camera) is str and (re.fullmatch("scan_[01]_[012]", camera) if narrow else camera == "feed_top"))
    check(finite(raw["t"]) and abs(raw["t"] - step * 0.002) < 1e-8)
    data = raw["rgb"]
    check(type(data) is bytes and len(data) == 3072000 and digest(data) == raw["sha256"])
    codes = raw["codes"]
    check(type(codes) is list and len(codes) <= 32)
    for c in codes:
        check(
            type(c) is dict
            and set(c) == {"text", "format", "corners"}
            and type(c["text"]) is str
            and len(c["text"]) <= 512
        )
        check(c["format"] in ("QRCode", "Code128") and type(c["corners"]) is list and len(c["corners"]) == 4)
        for p in c["corners"]:
            check(
                type(p) is list and len(p) == 2 and all(finite(v) for v in p) and 0 <= p[0] < 1280 and 0 <= p[1] < 800
            )
        check(len({tuple(p) for p in c["corners"]}) == 4)
    texts = {c["text"] for c in codes}
    check(type(raw["associated"]) is list and type(raw["reasons"]) is list)
    clean = raw["reasons"] == [] and len(codes) == 1 and raw["associated"] == sorted(texts)
    public = copy({k: raw[k] for k in ("shot", "geometry_step", "camera", "t", "codes")})
    return public, data, texts, clean


def belt(r):
    check(type(r) is dict and set(r) == set("status speed target center velocity bounds".split()))
    b = r["bounds"]
    check(type(b) is list and len(b) == 4 and all(finite(x) for x in b) and b[0] < b[1] and b[2] < b[3])
    check(all(finite(r[k]) for k in ("target", "center", "velocity", "speed")))
    check(
        r["status"] == "stopped"
        and r["speed"] == 0
        and abs(r["velocity"]) <= 0.01
        and -0.40 <= r["target"] <= 0  # mixed parcels stop with the front edge at x = 0.03
        and abs(r["center"] - r["target"]) <= 0.02
        and abs(r["center"] - (b[0] + b[1]) / 2) < 1e-7
    )
    return copy(r)


def mapping(cmd, attempt, previous_ms):
    c = cmd["click"]
    target = cmd["lane"] if cmd["action"] == "route" else TARGETS[cmd["action"]]
    if type(c) is not dict or c.get("target") != target or not nero_panel.valid_click(dict(c, target="rgb")):
        return None, "invalid"
    if c["seq"] != attempt or c["at_ms"] <= previous_ms:
        return c, "sequence"
    x, y = c["client"]
    left, t, w, h = c["rect"]
    a, b = c["viewport"]
    if not (
        c["visible_frame"] == cmd["frame"]
        and c["visual"] == [0, 0, a, b, 1]
        and 0 <= x < a
        and 0 <= y < b
        and left <= x < left + w
        and t <= y < t + h
    ):
        return c, "geometry"
    if target == "rgb" and cmd["point"] != [math.floor((x - left) * 1280 / w), math.floor((y - t) * 800 / h)]:
        return c, "geometry"
    return c, "matched"


def pair(step, captured_ns, now, receipt, wide, narrow):
    check(integer(step) and type(captured_ns) is int and 0 <= captured_ns <= now and now - captured_ns < 5 * SECOND)
    r = belt(receipt)
    w, rgb, texts, clean = exposure(wide, step)
    images = {w["shot"]: rgb}
    n = None
    lanes = ()
    other = set()
    if narrow is not None:
        n, data, other, associated = exposure(narrow, step, True)
        check(n["shot"] == w["shot"] + 1 and n["t"] == w["t"])
        images[n["shot"]] = data
        blank = not texts and wide["associated"] == [] and wide["reasons"] == ["none"]
        if associated and (clean or blank) and texts <= other and all(re.fullmatch("SA[0-9]{8}", v) for v in other):
            lanes = LANES
        elif (
            blank
            and narrow["associated"] == []
            and (
                (not other and narrow["reasons"] == ["none"]) or (len(other) > 1 and narrow["reasons"] == ["conflict"])
            )
        ):
            lanes = ("Q",)
    return w, n, r, images, (texts, other), lanes


class Station:
    """One public trial. The runner owns the simulation clock, refresh and motion."""

    def __init__(
        self, rules, rules_sha256, *, prior_reads=(), review=None, execute=False, refresh=False, clock=time.monotonic_ns
    ):
        check(type(rules) is str and 0 < len(rules) <= 32768 and digest(rules.encode()) == rules_sha256)
        check(type(execute) is bool and type(refresh) is bool)
        check(type(prior_reads) in (tuple, list) and len(prior_reads) <= 30)
        history = []
        for entry in prior_reads:
            check(type(entry) in (tuple, list) and len(entry) <= 64)
            check(all(type(v) is str and re.fullmatch("SA[0-9]{8}", v) for v in entry))
            history.append(sorted(set(entry)))
        self.rules_sha256 = rules_sha256
        self.rules = rules
        if history:
            self.rules += "\n同批此前公开读数（每件一行）\n" + "\n".join(" · ".join(row) or "—" for row in history)
        self.public_reads = set()
        self.review, self.execute, self.refresh = review, execute, refresh
        self.clock = clock
        self.session = secrets.token_hex(16)
        self.lock = threading.RLock()
        self.stop = threading.Event()
        self.step = self.frame = self.ack = self.attempt = 0
        self.last_ms = -1
        self.wide = self.narrow = self.receipt = self.chain = self.terminal = None
        self.beat = self.captured = self.pending = None
        self.taken = self.started = False
        self.phase = "waiting"
        self.visible = set()
        self.seen = set()
        self.images = {}
        self.events = []
        self.recent = []
        self.note("session", session=self.session, rules_sha256=rules_sha256, prior_reads=history, source="unverified")

    def note(self, kind, **payload):
        if len(self.events) >= 4095 and kind != "terminal":
            if self.terminal is None:
                self.stop.set()
                self._end(None, "failed", "event_limit")
            return
        self.events.append(dict(kind=kind, ns=self.clock(), step=self.step, frame=self.frame, **copy(payload)))

    def _end(self, key, status, reason, actual=None):
        self.terminal = dict(id=key, status=status, reason=reason, verified=actual is not None, actual_lane=actual)
        self.phase = "stopped" if self.stop.is_set() else ("rejected" if status in ("rejected", "failed") else "done")
        self.pending = self.chain = None
        self.ack += 1
        self.note("terminal", ack=self.ack, **self.terminal)

    def halt(self, reason="interrupted", key=None):
        self.stop.set()
        with self.lock:
            if self.terminal is None:
                if self.pending:
                    self.note("dropped", id=self.pending["id"], reason=reason)
                self._end(key, "estop" if key else "failed", reason)

    def _watch(self):
        if self.terminal is None and self.beat is not None and self.clock() - self.beat >= 2 * SECOND:
            self.halt("signal_lost")

    def tick(self, step):
        with self.lock:
            check(integer(step) and step >= self.step)
            self.step = step
            self._watch()
            return not self.stop.is_set() and self.terminal is None

    def _fresh(self):
        return bool(
            self.frame
            and 0 <= self.clock() - self.captured < 5 * SECOND
            and self.step - self.wide["geometry_step"] < 2500
        )

    def _enabled(self):
        if self.terminal or self.stop.is_set():
            return []
        actions = ["estop"]
        if self.phase != "ready" or self.pending or self.visible != self.images.keys():
            return actions
        if self.refresh:
            actions.append("refresh")
        if not self._fresh() or not callable(self.review):
            return actions
        actions.append("select")
        if self.chain:
            if self.chain["action"] == "select":
                actions.append("confirm")
            elif self.lanes:
                actions.append("route")
                if self.execute and self.chain["action"] == "route":
                    actions.append("execute")
        return actions

    def publish(self, *, step, captured_ns, receipt, wide, narrow=None, refresh_id=None):
        """Submit fresh public exposures. Bad replacements invalidate the prior view."""
        try:
            w, n, r, images, reads, lanes = pair(step, captured_ns, self.clock(), receipt, wide, narrow)
        except (TypeError, ValueError, KeyError):
            self.halt("invalid_observation")
            raise
        with self.lock:
            self._watch()
            if self.terminal:
                return False
            if self.frame:
                if not (
                    self.pending
                    and self.taken
                    and self.pending["action"] == "refresh"
                    and self.pending["id"] == refresh_id
                ):
                    return False
            elif refresh_id is not None:
                return False
            if (
                step < self.step
                or w["shot"] <= max(self.images, default=0)
                or (
                    self.frame
                    and (
                        step <= self.wide["geometry_step"] + 1
                        or captured_ns <= self.captured
                        or captured_ns < self.issued
                    )
                )
            ):
                self.halt("stale")
                return False
            self.step, self.frame, self.captured = step, w["shot"], captured_ns
            self.wide, self.narrow, self.images, self.receipt = w, n, images, r
            self.reads, self.lanes = reads, lanes
            self.chain = self.pending = None
            self.visible.clear()
            self.phase = "ready"
            self.ack += 1
            self.note(
                "publish",
                wide=w,
                narrow=n,
                receipt=r,
                captured_ns=captured_ns,
                hashes=[digest(d) for d in images.values()],
                available=lanes,
                refresh_id=refresh_id,
            )
            return True

    def state(self, poll=None):
        with self.lock:
            self._watch()
            self.beat = self.clock()
            self.note("state", ack=self.ack, poll=nero_panel.poll_sample(poll))
            return copy(
                dict(
                    session=self.session,
                    source="unverified",
                    step=self.step,
                    frame=self.frame,
                    ack=self.ack,
                    phase=self.phase,
                    enabled=self._enabled(),
                    terminal=self.terminal,
                    rules=self.rules,
                    fresh=self._fresh(),
                    receipt=self.receipt,
                    wide=self.wide,
                    narrow=self.narrow,
                    recent=self.recent[:8],
                )
            )

    def command(self, obj):
        received = self.clock()
        uptime = time.clock_gettime_ns(time.CLOCK_UPTIME_RAW)
        sampled = self.clock()
        with self.lock:
            self._watch()
            if (
                type(obj) is not dict
                or set(obj) != COMMAND
                or obj["session"] != self.session
                or not token(obj["id"])
                or not integer(obj["ack"])
                or not integer(obj["frame"])
                or type(obj["action"]) is not str
                or obj["action"] not in (*TARGETS, "route")
            ):
                self.note("invalid")
                return dict(result="rejected", reason="invalid")
            key, action = obj["id"], obj["action"]
            linked = action in ("confirm", "route", "execute")
            point, lane = obj["point"], obj["lane"]
            if (
                (not pixel(point) if linked or action == "select" else point is not None)
                or (lane not in LANES if action in ("route", "execute") else lane is not None)
                or (not token(obj["previous"]) if linked else obj["previous"] is not None)
            ):
                self.note("invalid", id=key)
                return dict(result="rejected", reason="invalid")
            cmd = copy({k: v for k, v in obj.items() if k != "click"})
            self.attempt += 1
            click, match = mapping(obj, self.attempt, self.last_ms)
            if click:
                self.last_ms = max(self.last_ms, click["at_ms"])
            before = self.ack
            result, reason = "rejected", "interlock"
            if self.terminal:
                reason = "closed"
            elif action == "estop":
                self.halt("operator_stop", key)
                result, reason = "done", "stop_latched"
            elif key in self.seen:
                reason = "duplicate"
            elif len(self.seen) >= 256:
                self.halt("event_limit")
            else:
                self.seen.add(key)
                if self.beat is None or obj["frame"] != self.frame or obj["ack"] != before:
                    reason = "stale"
                elif match != "matched":
                    reason = "unmapped"
                elif action in self._enabled() and (
                    not linked or (self.chain and self.chain["id"] == obj["previous"] and self.chain["point"] == point)
                ):
                    result, reason = self._accept(cmd)
            if result == "rejected" and self.chain and not self.terminal:
                self.chain = None
                self.ack += 1
            reply = dict(id=key, frame=obj["frame"], request_ack=obj["ack"], ack=self.ack, result=result, reason=reason)
            self.note(
                "command",
                received_ns=received,
                uptime_ns=uptime,
                sampled_ns=sampled,
                observed_ack=before,
                attempt=self.attempt,
                command=cmd,
                click=click,
                mapping=match,
                reply=reply,
            )
            self.recent = [dict(reply, action=action), *self.recent[:7]]
            return reply

    def _accept(self, cmd):
        action = cmd["action"]
        if action == "route" and cmd["lane"] not in self.lanes:
            return "rejected", "observation_insufficient"
        if action == "execute" and self.chain["lane"] != cmd["lane"]:
            return "rejected", "lane_changed"
        if action in ("select", "confirm"):
            # Runner supplies only the public point review. No plant or I/O.
            try:
                valid = self.review(self.frame, cmd["point"].copy()) is True
            except (ValueError, RuntimeError, TypeError, KeyError):
                valid = False
            self._watch()
            if self.terminal or not valid or not self._fresh():
                self.chain = None
                self.ack += 1
                return "rejected", "point_unconfirmed"
        self.ack += 1
        if action in ("execute", "refresh"):
            self.pending = cmd
            self.chain = None
            self.taken = False
            self.phase = "recheck" if action == "refresh" else "index"
            self.issued = self.clock()
            return "queued", "await_station"
        self.chain = cmd
        return "done", "accepted"

    def take(self):
        with self.lock:
            self._watch()
            if self.stop.is_set() or not self.pending or self.taken:
                return None
            if self.clock() - self.issued >= 2 * SECOND or (self.pending["action"] == "execute" and not self._fresh()):
                self.halt("stale")
                return None
            self.taken = True
            self.note("dequeue", id=self.pending["id"])
            return copy(self.pending)

    def _active(self, key):
        with self.lock:
            self._watch()
            return bool(not self.stop.is_set() and self.pending and self.taken and self.pending["id"] == key)

    def allowed(self, key):
        with self.lock:
            if not self._active(key) or self.phase != "moving":
                return False
            if not self.started:
                if not self._fresh():
                    self.halt("stale")
                    return False
                self.started = True
                self.note("motion_permit", id=key)
            return not self.stop.is_set()

    def recheck(self, key, point, lane, *, confirmed, step, captured_ns, receipt, wide, narrow):
        with self.lock:
            if not self._active(key) or self.phase != "index":
                return False
            self.phase = "recheck"
        try:
            w, n, r, images, reads, lanes = pair(step, captured_ns, self.clock(), receipt, wide, narrow)
        except (TypeError, ValueError, KeyError):
            self.halt("invalid_observation")
            return False
        with self.lock:
            if not self._active(key):
                return False
            ok = (
                confirmed is True
                and pixel(point)
                and point == self.pending["point"]
                and lane == self.pending["lane"]
                and step >= self.step
                and step - self.wide["geometry_step"] == 3001
                and w["shot"] == max(self.images) + 1
                and n is not None
                and n["camera"] == self.narrow["camera"]
                and captured_ns > self.captured
                and captured_ns >= self.issued
                and r["target"] == self.receipt["target"]
                and lane in lanes
                and reads == self.reads
                and self.clock() - captured_ns < 5 * SECOND
            )
            self.note(
                "recheck",
                id=key,
                accepted=ok,
                wide=w,
                narrow=n,
                receipt=r,
                captured_ns=captured_ns,
                hashes=[digest(d) for d in images.values()],
            )
            if not ok:
                self._end(key, "rejected", "review_rejected")
                return False
            self.step, self.frame, self.captured = step, w["shot"], captured_ns
            self.wide, self.narrow, self.images, self.receipt = w, n, images, r
            self.visible.clear()
            self.phase = "moving"
            self.ack += 1
            return True

    def finish(self, key, status, reason):
        """The station may report execution, never an inferred landing."""
        with self.lock:
            if not self._active(key) or status not in ("done", "rejected", "failed"):
                return False
            if reason not in (
                "completed",
                "review_rejected",
                "unreachable",
                "timeout",
                "interlock",
                "interrupted",
                "tracking",
                "empty_or_lost",
                "execution",
            ):
                return False
            if (status == "done") != (reason == "completed") or (
                status == "done" and not (self.started and self.allowed(key))
            ):
                return False
            self._end(key, status, reason)
            return True

    def finish_verified(self, key, lane, report_sha256):
        """Independent landing evidence supplied before sealing, never by the page."""
        with self.lock:
            if not self.started or not self.allowed(key) or lane not in LANES:
                return False
            if type(report_sha256) is not str or not re.fullmatch("[0-9a-f]{64}", report_sha256):
                return False
            self.note("landing", id=key, actual_lane=lane, report_sha256=report_sha256)
            self._end(key, "verified", "independent_report", lane)
            return True


PINS = {
    "/": "4d4d27d85c7ea854407fb83551c12d6e641a66be80de6e6a6b68e70aa4463cef",
    "/j01.js": "6e36ffd4b10be4afe9b18da93301c0c848ffb66d6505744d3f81ff990861f653",
    "/j01.css": "da998af7fc5f407afcf62860857057b4b298b7ba780871d42b9c6ade1c5748fb",
}


def unique(pairs):
    result = dict(pairs)
    check(len(result) == len(pairs))
    return result


class Transport:
    """In-memory routes. No file lookup, static directory or browser management."""

    def __init__(self, station, assets):
        self.station = station
        self.assets = dict(assets)
        self.root = False

    def handle(self, port, method, path, fields, body=b""):
        s = self.station
        try:
            h = unique([(k.lower(), v) for k, v in fields])
        except ValueError:
            return 400, {}
        host = f"127.0.0.1:{port}"
        origin = "http://" + host
        if (
            h.get("host") != host
            or h.get("origin", origin) != origin
            or h.get("sec-fetch-site", "none") not in ("none", "same-origin")
            or "transfer-encoding" in h
        ):
            return 403, {}
        if method == "GET" and path == "/":
            with s.lock:
                if self.root:
                    s.halt("takeover")
                    return 409, {}
                self.root = True
                s.note("root")
                return 200, self.assets[path].replace(b"__SESSION__", s.session.encode())
        if not self.root:
            return 403, {}
        if method == "GET" and path in ASSETS:
            return 200, self.assets[path]
        if h.get("x-nero-session") != s.session:
            return 403, {}
        if method == "GET":
            if path == "/state":
                return 200, s.state(h.get("x-nero-poll"))
            with s.lock:
                for shot, image in s.images.items():
                    if path == f"/{shot}/rgb" and h.get("accept") == "application/octet-stream":
                        return 200, image
            return 404, {}
        if method != "POST" or path != "/review" or h.get("origin") != origin:
            return 403, {}
        if (
            h.get("content-type") != "application/json"
            or h.get("content-length") != str(len(body))
            or not 0 < len(body) <= 1024
        ):
            return 400, {}
        try:
            cmd = json.loads(body, object_pairs_hook=unique)
        except (ValueError, RecursionError):
            return 400, {}
        return 200, s.command(cmd)

    def delivered(self, path):
        s = self.station
        with s.lock:
            for shot in s.images:
                if path == f"/{shot}/rgb" and shot not in s.visible:
                    s.visible.add(shot)
                    s.note("preview", shot=shot)
                    if s.visible == s.images.keys():
                        for group in s.reads:
                            s.public_reads.update(v for v in group if re.fullmatch("SA[0-9]{8}", v))
                        s.note("public_reads", texts=sorted(s.public_reads))


def gateway(station, assets):
    check(station.rules_sha256 == RULES_SHA256)
    routes = Transport(station, assets)
    check(
        set(routes.assets) == set(PINS)
        and all(type(v) is bytes and digest(v) == PINS[k] for k, v in routes.assets.items())
    )

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def setup(self):
            super().setup()
            self.connection.settimeout(1)

        def do_GET(self):
            self.reply(b"")

        def do_POST(self):
            length = self.headers.get("Content-Length", "")
            size = int(length) if re.fullmatch("[0-9]{1,4}", length) else 0
            self.reply(self.rfile.read(size) if 0 < size <= 1024 else b"")

        def reply(self, body):
            code, data = routes.handle(self.server.server_port, self.command, self.path, self.headers.items(), body)
            mime = "application/json"
            if type(data) is bytes:
                mime = ASSETS.get(self.path, "application/octet-stream")
            else:
                data = json.dumps(data, allow_nan=False).encode()
            self.send_response(code)
            self.send_header("Content-Type", mime)
            self.send_header("Content-Length", str(len(data)))
            self.send_header("Content-Security-Policy", CSP)
            self.send_header("Cache-Control", "no-store")
            self.send_header("Cross-Origin-Resource-Policy", "same-origin")
            self.send_header("X-Content-Type-Options", "nosniff")
            if mime == "application/octet-stream":
                self.send_header("X-Nero-Preview", f"{self.path} 1280x800")
            self.end_headers()
            self.wfile.write(data)
            if mime == "application/octet-stream":
                routes.delivered(self.path)

    return HTTPServer(("127.0.0.1", 0), Handler)
