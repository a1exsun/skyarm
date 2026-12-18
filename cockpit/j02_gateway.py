"""Three snapshots per sorting request. Only the operator can attest continuous public observations."""

import json
from http.server import BaseHTTPRequestHandler, HTTPServer

from cockpit import j01_gateway

PINS = {
    "/": "b1716b6ffded6f4d8e0e0be912274895d6292117cfa96f6343f3b383d3bebdc1",
    "/j02.js": "7c496a01f2c8997df0c39e057d64d955a92d845cc9241d31f02df3557993588c",
    "/j01.css": j01_gateway.PINS["/j01.css"],
}
RULES_SHA256 = j01_gateway.RULES_SHA256
# evaluation/nero_routes_v2.txt: fresh codes for the second blind set
RULES_V2 = "9ee975be8eb96ac90878ee524cec40b5bcd27504f7497945e8d113bff510db5b"
digest = j01_gateway.digest
SECOND = j01_gateway.SECOND


CREEP = 1e-5  # metres a resting soft or round parcel may creep in the solver; any real disturbance is millimetres


def same_stop(first, current):
    if type(first) is not dict or type(current) is not dict or first.keys() != current.keys() or "bounds" not in first:
        return False
    for r in (first, current):
        if (
            type(r["bounds"]) is not list
            or len(r["bounds"]) != 4
            or not all(j01_gateway.finite(v) for v in r["bounds"])
        ):
            return False
    return all(first[k] == current[k] for k in first if k != "bounds") and all(
        abs(a - b) <= CREEP for a, b in zip(first["bounds"], current["bounds"], strict=True)
    )


class Station(j01_gateway.Station):
    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        j01_gateway.check(self.refresh is False)
        self.intent_frame = self.renew_frame = self.grip_frame = 0
        self.index_step = None
        self.fixed_rules = self.rules

    def publish(self, **sample):
        with self.lock:
            if self.intent_frame or not super().publish(**sample):
                return False
            self.intent_frame = self.frame
            self.first_ns = self.captured
            self.geometry = self.wide["geometry_step"]
            return True

    def _within_limit(self):
        return bool(
            self.intent_frame and 0 <= self.clock() - self.first_ns < 180 * SECOND and self.step - self.geometry < 90000
        )

    def _watch(self):
        super()._watch()
        if self.terminal or not self.intent_frame:
            return
        if self.rules != self.fixed_rules:
            self.halt("history_changed")
        elif not self.renew_frame and not self._within_limit():
            self.halt("intent_expired")

    def tick(self, step, *, continuous=None):
        """Every completed step, including waiting. Repeating the same step only checks the guard."""
        with self.lock:
            if self.terminal:
                return False
            if not j01_gateway.integer(step) or step < self.step or (self.intent_frame and step > self.step + 1):
                self.halt("step_gap")
                return False
            if continuous is False or (self.intent_frame and continuous is not True):
                self.note("continuity_lost", observed_step=step)
                self.halt("continuity_lost")
                return False
            if self.phase == "index" and step > self.step and self.index_step != self.step:
                self.halt("unpermitted_step")
                return False
            return super().tick(step)

    def _enabled(self):
        if self.terminal or self.stop.is_set():
            return []
        actions = ["estop"]
        if (
            self.phase != "ready"
            or self.pending
            or self.visible != self.images.keys()
            or not self._within_limit()
            or not callable(self.review)
            or not self.lanes
        ):
            return actions
        if self.chain is None:
            actions.append("select")
        elif self.chain["action"] == "select":
            actions.append("confirm")
        elif self.chain["action"] == "confirm":
            actions.append("route")
        elif self.execute:
            actions.append("execute")
        return actions

    def state(self, poll=None):
        with self.lock:
            data = super().state(poll)
            return data | dict(
                intent_frame=self.intent_frame,
                renew_frame=self.renew_frame,
                grip_frame=self.grip_frame,
                intent_open=any(a != "estop" for a in data["enabled"]),
            )

    def _accept(self, cmd):
        if cmd["action"] in ("select", "confirm"):
            try:
                valid = self.review(self.frame, cmd["point"].copy()) is True
            except (ValueError, RuntimeError, TypeError, KeyError):
                valid = False
            self._watch()
            if self.terminal or self.stop.is_set() or not valid:
                return "rejected", "point_unconfirmed"
            self.chain = cmd
            self.ack += 1
            return "done", "intent_only"
        reply = super()._accept(cmd)
        if reply[0] == "queued":
            self.phase = "renew"
        return reply

    def take(self):
        with self.lock:
            self._watch()
            if self.stop.is_set() or not self.pending or self.taken:
                return None
            self.dequeued = self.clock()
            if self.dequeued - self.issued >= 2 * SECOND:
                self.halt("stale")
                return None
            self.taken = True
            self.next_capture = ((self.step + 9) // 10) * 10 + 1
            self.note("dequeue", id=self.pending["id"], next_capture=self.next_capture)
            return j01_gateway.copy(self.pending)

    def renew(self, key, point, lane, *, confirmed, step, captured_ns, receipt, wide, narrow):
        """No motion until the operator checks identity, pose, depth and association on fresh images."""
        if not self._active(key):
            return False
        try:
            w, n, r, images, reads, lanes = j01_gateway.pair(step, captured_ns, self.clock(), receipt, wide, narrow)
        except (TypeError, ValueError, KeyError):
            self.halt("invalid_observation")
            return False
        with self.lock:
            if not self._active(key) or self.phase != "renew":
                return False
            ok = (
                confirmed is True
                and self.next_capture == step == self.step
                and captured_ns > max(self.captured, self.dequeued)
                and self.clock() - captured_ns < 5 * SECOND
                and j01_gateway.pixel(point)
                and point == self.pending["point"]
                and lane == self.pending["lane"]
                and w["shot"] == self.intent_frame + 2
                and n is not None
                and n["camera"] == self.narrow["camera"]
                and same_stop(self.receipt, r)
                and reads == self.reads
                and lanes == self.lanes
                and lane in lanes
                and w["codes"] == self.wide["codes"]
                and n["codes"] == self.narrow["codes"]
                and list(images.values()) == list(self.images.values())
            )
            self.note(
                "renew",
                id=key,
                intent_frame=self.intent_frame,
                accepted=ok,
                wide=w,
                narrow=n,
                receipt=r,
                captured_ns=captured_ns,
                hashes=[digest(d) for d in images.values()],
            )
            if not ok:
                self._end(key, "rejected", "renew_rejected")
                return False
            self.frame = self.renew_frame = w["shot"]
            self.wide, self.narrow, self.receipt, self.images, self.captured = w, n, r, images, captured_ns
            self.visible.clear()
            self.phase = "index"
            self.ack += 1
            return True

    def index_allowed(self, key):
        with self.lock:
            if not self._active(key) or self.phase != "index" or self.step >= self.next_capture + 3000:
                return False
            if self.step == self.next_capture and not self._fresh():
                self.halt("stale")
                return False
            if self.index_step is None:
                self.note("index_permit", id=key)
            self.index_step = self.step
            return not self.stop.is_set()

    def recheck(self, key, point, lane, **sample):
        with self.lock:
            if not self._active(key):
                return False
            if self.phase != "index" or self.step != self.next_capture + 3000 or sample.get("step") != self.step:
                self._end(key, "rejected", "index_incomplete")
                return False
            if not same_stop(self.receipt, sample.get("receipt")):
                self._end(key, "rejected", "stop_changed")
                return False
            if not super().recheck(key, point, lane, **sample):
                return False
            self.grip_frame = self.frame
            return True

    def allowed(self, key):
        with self.lock:
            if (
                self._active(key)
                and self.phase == "moving"
                and self.step == self.next_capture + 3000
                and not self._fresh()
            ):
                self.halt("stale")
                return False
            return super().allowed(key)


class Transport(j01_gateway.Transport):
    def __init__(self, station, assets):
        super().__init__(station, {"/j01.js" if k == "/j02.js" else k: v for k, v in assets.items()})

    def handle(self, port, method, path, fields, body=b""):
        if path == "/j01.js":
            return 404, {}
        return super().handle(port, method, "/j01.js" if path == "/j02.js" else path, fields, body)


def gateway(station, assets):
    j01_gateway.check(type(station) is Station and station.rules_sha256 in (RULES_SHA256, RULES_V2))
    j01_gateway.check(
        set(assets) == set(PINS) and all(type(v) is bytes and digest(v) == PINS[k] for k, v in assets.items())
    )
    routes = Transport(station, assets)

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
            size = int(length) if length.isascii() and length.isdigit() and len(length) <= 4 else 0
            self.reply(self.rfile.read(size) if 0 < size <= 1024 else b"")

        def reply(self, body):
            code, data = routes.handle(self.server.server_port, self.command, self.path, self.headers.items(), body)
            mime = "application/json"
            if type(data) is bytes:
                mime = j01_gateway.ASSETS.get(
                    "/j01.js" if self.path == "/j02.js" else self.path, "application/octet-stream"
                )
            else:
                data = json.dumps(data, allow_nan=False).encode()
            self.send_response(code)
            self.send_header("Content-Type", mime)
            self.send_header("Content-Length", str(len(data)))
            self.send_header("Content-Security-Policy", j01_gateway.CSP)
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
