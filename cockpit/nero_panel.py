"""NERO read-only feed_top review. No plant, prediction, scoring or browser imports."""

import argparse
import hashlib
import io
import json
import math
import secrets
import threading
import time
from http.server import BaseHTTPRequestHandler, HTTPServer
from pathlib import Path

import numpy as np
from PIL import Image

HERE = Path(__file__).resolve().parent
PUBLIC = HERE.parent / "perception/out/belt_pose"
FIELDS = set("x y height length width yaw period edge_m pitch_m top_fill".split())
REASONS = set("missing_depth insufficient_surface nonplanar_or_occluded boundary upright thin undersampled".split())
ACTIONS = ("select", "confirm", "clear")
ASSETS = {
    "/": ("nero.html", "text/html"),
    "/nero.js": ("nero.js", "text/javascript"),
    "/nero.css": ("nero.css", "text/css"),
}


def number(x):
    return type(x) in (int, float) and math.isfinite(x)


def checked_pose(p):
    if type(p) is not dict or type(p.get("reasons")) is not list or any(r not in REASONS for r in p["reasons"]):
        raise ValueError("invalid reasons")
    if set(p) == {"reasons"} and p["reasons"]:
        return p
    if (
        set(p) != FIELDS | {"identity", "reasons"}
        or p["identity"] != "unverified"
        or not all(number(p[k]) for k in FIELDS)
        or not 0 < p["height"] < 1.4
        or p["period"] not in (90, 180)
        or min(p["width"], p["length"], p["pitch_m"]) <= 0
    ):
        raise ValueError("invalid public pose")
    return p


def exposure(frame):
    """Serialize exactly three public channels for the external estimator."""
    if (
        set(frame) != {"camera", "shot", "t", "rgb", "depth", "focal", "gray"}
        or frame["camera"] != "feed_top"
        or type(frame["shot"]) is not int
        or frame["shot"] < 1
        or not number(frame["t"])
        or frame["t"] < 0
    ):
        raise ValueError("invalid exposure")
    out = io.BytesIO()
    np.savez(out, rgb=frame["rgb"], depth=frame["depth"], focal=frame["focal"])
    return out.getvalue()


def unpack(packet, prediction):
    digest = hashlib.sha256(packet).hexdigest()
    if set(prediction) != {"sha256", "pose"} or prediction["sha256"] != digest:
        raise ValueError("unpaired prediction")
    with np.load(io.BytesIO(packet), allow_pickle=False) as z:
        if sorted(z.files) != ["depth", "focal", "rgb"]:
            raise ValueError("unexpected channel")
        rgb, d, f = z["rgb"], z["depth"], z["focal"]
    if (
        rgb.dtype != np.uint8
        or rgb.shape != (800, 1280, 3)
        or d.dtype != np.float32
        or d.shape != (800, 1280)
        or f.dtype != np.float64
        or f.shape != ()
        or not math.isclose(float(f), 400 / math.tan(math.pi / 8), abs_tol=1e-6)
    ):
        raise ValueError("invalid feed_top")
    pose = checked_pose(prediction["pose"])
    if not pose["reasons"] and (not np.isfinite(d).all() or (d <= 0).any()):
        raise ValueError("unreported missing depth")
    return digest, rgb, d, float(f), pose


def archive(digest, root=PUBLIC):
    for path in sorted((root / "public").glob("*.npz")):
        if path.is_symlink() or path.resolve() != path.absolute():
            raise ValueError("redirected input")
        packet = path.read_bytes()
        key = hashlib.sha256(packet).hexdigest()
        if not digest or digest == key:
            rows = root / "predictions.jsonl"
            if rows.resolve() != rows.absolute():
                raise ValueError("redirected predictions")
            if root != PUBLIC:
                meta = path.with_suffix(".json")
                if meta.resolve() != meta.absolute():
                    raise ValueError("redirected receipt")
                raw = meta.read_bytes()
                stamp = hashlib.sha256(raw).hexdigest()
                (record,) = [r for r in map(json.loads, rows.read_text().splitlines()) if r["meta"] == stamp]
                return packet, json.loads(raw), record["picks"]
            (prediction,) = [r for r in map(json.loads, rows.read_text().splitlines()) if r["sha256"] == key]
            return packet, prediction
    raise ValueError("no matching public packet")


def stop_sample(header, digest, trigger, t_sim):
    """Only the registered 2 ms post-step exposure has this geometry timestamp."""
    if (
        type(header) is not dict
        or set(header) != {"sha256", "shot", "t", "geometry_t", "receipt"}
        or header["sha256"] != digest
        or type(header["shot"]) is not int
        or header["shot"] != trigger
        or type(header["t"]) is not float
        or header["t"] != t_sim
        or type(header["geometry_t"]) is not float
        or not 0 <= header["geometry_t"] < t_sim
        or abs(t_sim - header["geometry_t"] - 0.002) > 1e-8
    ):
        raise ValueError("unpaired stop receipt")
    r = header["receipt"]
    short = {"status", "distances"}
    ramp = short | {"speed", "target", "center", "velocity"}
    if type(r) is not dict or set(r) not in (short, ramp) or type(r["status"]) is not str:
        raise ValueError("invalid stop receipt")
    d = np.array(r["distances"], copy=True)
    a02 = set(r) == ramp
    ok = (
        r["status"] == "stopped"
        and d.shape == (2, 231 if a02 else 161)
        and d.dtype.kind in "if"
        and np.isfinite(d).all()
        and np.all((d == -1) | ((d >= 0) & (d <= 0.718)))
    )
    if a02:
        ok = (
            ok
            and all(number(r[k]) or (type(r[k]) is np.float64 and math.isfinite(r[k])) for k in ramp - short)
            and r["speed"] == 0
            and abs(r["velocity"]) <= 0.01
            and r["target"] in (0.0, 0.30)
            and abs(r["center"] - r["target"]) <= 0.020
        )
    d.flags.writeable = False
    return dict(r, distances=d), ("stopped" if ok else "blocked")


def depth_preview(d):
    return np.clip(np.nan_to_num((1.4 - d) * 510), 0, 255).astype(np.uint8)


def png(array):
    out = io.BytesIO()
    Image.fromarray(array).save(out, "PNG")
    return out.getvalue()


POLL_STAGES = {"ok", "state", "draw", "superseded"} | {
    f"{name}-{stage}" for name in ("rgb", "depth") for stage in ("fetch", "headers", "bytes", "pixels")
}


def unique_fields(pairs):
    fields = dict(pairs)
    if len(fields) != len(pairs):
        raise ValueError("duplicate field")
    return fields


def poll_sample(value):
    """Optional page-local timing. This never updates the station heartbeat."""
    if type(value) is not str or len(value) > 512:
        return None
    try:
        row = json.loads(value, object_pairs_hook=unique_fields)
    except (ValueError, RecursionError):
        return None
    if (
        type(row) is not dict
        or set(row) != {"seq", "planned_ms", "start_ms", "visible", "previous"}
        or type(row["visible"]) is not bool
        or not all(type(row[k]) is int for k in ("seq", "planned_ms", "start_ms"))
        or not 1 <= row["seq"] <= 100000
        or not 0 <= row["planned_ms"] <= row["start_ms"] <= 86400000
    ):
        return None
    prev = row["previous"]
    if prev is None:
        return row if row["seq"] == 1 else None
    if (
        type(prev) is not dict
        or set(prev) != {"seq", "returned_ms", "drawn_ms", "end_ms", "stage"}
        or type(prev["seq"]) is not int
        or prev["seq"] != row["seq"] - 1
        or prev["seq"] < 1
        or type(prev["stage"]) is not str
        or prev["stage"] not in POLL_STAGES
        or type(prev["end_ms"]) is not int
        or not 0 <= prev["end_ms"] <= row["start_ms"]
    ):
        return None
    returned, drawn = prev["returned_ms"], prev["drawn_ms"]
    if returned is None:
        return row if drawn is None and prev["stage"] == "state" else None
    if type(returned) is not int or not 0 <= returned <= prev["end_ms"]:
        return None
    if drawn is not None and (type(drawn) is not int or not returned <= drawn <= prev["end_ms"]):
        return None
    return row


CLICK_ACTIONS = {
    "rgb": "select",
    "depth": "select",
    "confirm": "confirm",
    "clear": "clear",
    "refresh": "refresh",
    "pick": "pick_place",
    "stop": "estop",
}
CLICK_VECTORS = dict(client=2, rect=4, viewport=2, visual=5, scroll=2)


def valid_click(click):
    """Bounded diagnostic data only. Never substitute it for command coordinates."""
    if (
        type(click) is not dict
        or set(click) != set(CLICK_VECTORS) | {"seq", "target", "dpr", "at_ms", "visible_frame"}
        or type(click["target"]) is not str
        or click["target"] not in CLICK_ACTIONS
        or type(click["seq"]) is not int
        or not 1 <= click["seq"] <= 4096
        or type(click["visible_frame"]) is not int
        or not 0 <= click["visible_frame"] < 2**53
        or type(click["at_ms"]) not in (int, float)
        or not 0 <= click["at_ms"] <= 86400000
        or type(click["dpr"]) not in (int, float)
        or not 0 < click["dpr"] <= 32
    ):
        return False
    for key, length in CLICK_VECTORS.items():
        values = click[key]
        if (
            type(values) is not list
            or len(values) != length
            or not all(type(v) in (int, float) and -65536 <= v <= 65536 for v in values)
        ):
            return False
    return True


def click_matches(obj, click):
    """Check page-local geometry only. Session, ordering and independent input are verified separately."""
    if not valid_click(click) or type(obj) is not dict:
        return False
    target = click["target"]
    x, y = click["client"]
    left, top, w, h = click["rect"]
    width, height = click["viewport"]
    if (
        type(obj.get("frame")) is not int
        or obj["frame"] <= 0
        or obj["frame"] != click["visible_frame"]
        or obj.get("action") != CLICK_ACTIONS[target]
        or click["visual"] != [0, 0, width, height, 1]
        or not (0 <= x < width and 0 <= y < height and left <= x < left + w and top <= y < top + h)
    ):
        return False
    point = obj.get("point")
    if target not in ("rgb", "depth", "pick"):
        return point is None
    if not (
        type(point) is list
        and len(point) == 2
        and all(type(n) is int for n in point)
        and 0 <= point[0] < 1280
        and 0 <= point[1] < 800
    ):
        return False
    return target == "pick" or point == [math.floor((x - left) * 1280 / w), math.floor((y - top) * 800 / h)]


class Panel:
    """One session per review, one immutable exposure per trigger. Times are local monotonic seconds."""

    mapped_command = None

    def __init__(self, clock=time.monotonic):
        self.clock = clock
        self.session = secrets.token_hex(16)
        self.lock = threading.RLock()
        self.frame = 0
        self.when = None
        self.beat = None
        self.ack = 0
        self.seen = set()
        self.events = []
        self.selection = None
        self.confirmed = False

    def invalidate(self):
        self.selection = None
        self.confirmed = False
        self.ack += 1

    def publish(
        self,
        packet,
        prediction,
        *,
        trigger,
        t_sim=None,
        captured=None,
        header=None,
        select=None,
        select_ramp=None,
        review=None,
    ):
        """The producer pairs the exposure and stop curtain in the same step. None denotes archive review."""
        with self.lock:
            self.invalidate()
            self.beat = None
            self.ready = False
            if type(trigger) is not int or trigger <= self.frame:
                raise ValueError("old trigger")
            offline = t_sim is None
            if offline:
                if self.frame or any(v is not None for v in (captured, header, select, select_ramp, review)):
                    raise ValueError("archive has no clock or stop receipt")
            elif (
                not number(t_sim)
                or t_sim < 0
                or (self.frame and (self.when is None or t_sim <= self.when))
                or not number(captured)
                or not 0 <= self.clock() - captured <= 5
            ):
                raise ValueError("unpaired exposure")
            digest, rgb, d, f, pose = unpack(packet, prediction)
            sample, gate = (None, "archive") if offline else stop_sample(header, digest, trigger, t_sim)
            ramp = sample is not None and "speed" in sample
            if not offline:
                if ramp:
                    if select is not None or not callable(select_ramp) or (review is not None and not callable(review)):
                        raise ValueError("expected ramp selector only")
                elif not callable(select) or select_ramp is not None or review is not None:
                    raise ValueError("expected short selector only")
            rgb.flags.writeable = d.flags.writeable = False
            pose = json.loads(json.dumps(pose))
            self.arrays = rgb, d, f
            images = {
                "rgb": png(rgb),
                "depth": png(depth_preview(d)),
            }
            self.images = images
            self.frame, self.when, self.captured = trigger, t_sim, captured
            self.receipt = sample
            self.select = select_ramp if ramp else select
            self.review = review
            self.meta = dict(
                session=self.session,
                source="unverified",
                frame=trigger,
                t_sim=t_sim,
                sha256=digest,
                focal=f,
                pose=pose,
                gate=gate,
                archived=offline,
                curtain=0 if offline else 231 if ramp else 161,
                points=[],
                geometry_t=None if offline else header["geometry_t"],
            )
            self.ready = True

    def arrival(self, packet, header, picks):
        """Load a sealed exposure with precomputed hits. Never snap a new point to the nearest hit."""
        digest = hashlib.sha256(packet).hexdigest()
        sample, gate = stop_sample(header, digest, header["shot"], header["t"])
        known = {}
        for pick in picks:
            u, v = pick["click"]
            if type(u) is not int or type(v) is not int or not 0 <= u < 1280 or not 0 <= v < 800 or (u, v) in known:
                raise ValueError("invalid archived point")
            if pick["pose"] is not None:
                checked_pose(pick["pose"])
                known[u, v] = pick
        if not known:
            raise ValueError("no archived surface points")
        with self.lock:
            self.publish(packet, dict(sha256=digest, pose=next(iter(known.values()))["pose"]), trigger=header["shot"])
            self.receipt = sample
            self.meta.update(
                gate=gate,
                curtain=231 if "speed" in sample else 161,
                geometry_t=header["geometry_t"],
                t_sim=header["t"],
                pose=None,
                points=[list(pt) for pt in known],
            )
            self.select = lambda rgb, d, f, point, r: known[tuple(point)]

    def fresh(self):
        return self.ready and (self.when is None or 0 <= self.clock() - self.captured <= 5)

    def connected(self):
        return self.beat is not None and 0 <= self.clock() - self.beat < 2

    def state(self):
        with self.lock:
            if (not self.connected() or not self.fresh()) and (self.selection or self.beat is not None):
                self.invalidate()
            self.beat = self.clock() if self.fresh() else None
            return dict(
                self.meta,
                ack=self.ack,
                fresh=self.fresh(),
                selection=self.selection,
                confirmed=self.confirmed,
                recent=self.events[-5:][::-1],
            )

    def command(self, obj):
        with self.lock:
            if (
                type(obj) is not dict
                or set(obj) != {"session", "frame", "id", "ack", "action", "point"}
                or obj["session"] != self.session
                or type(obj["id"]) is not str
                or len(obj["id"]) != 32
                or any(c not in "0123456789abcdef" for c in obj["id"])
                or type(obj["frame"]) is not int
                or type(obj["ack"]) is not int
                or obj["action"] not in ACTIONS
            ):
                return {"result": "rejected", "reason": "invalid"}
            key = obj["id"]
            if key in self.seen:
                return {"result": "rejected", "reason": "debounced", "id": key}
            self.seen.add(key)
            action = obj["action"]
            point = obj["point"]
            if obj["frame"] != self.frame or obj["ack"] != self.ack or not self.connected() or not self.fresh():
                result, reason = "rejected", "stale"
            elif action != "select" and point is not None:
                result, reason = "rejected", "invalid"
            elif action == "clear":
                self.invalidate()
                result, reason = "no_action", "cancelled"
            elif action == "select":
                self.invalidate()
                result, reason = self.choose(point)
            elif not self.selection or not self.selection["reviewable"] or self.confirmed:
                result, reason = "rejected", "interlock"
            else:
                self.confirmed = True
                self.ack += 1
                result, reason = "done", "completed"
            target = {"confirm": 1, "clear": 2}.get(action)
            if action == "select" and type(point) is list and len(point) == 2 and all(type(i) is int for i in point):
                if 0 <= point[0] < 1280 and 0 <= point[1] < 800:
                    target = [point[0] * 1024 // 1280, point[1] * 1024 // 800]
            row = dict(
                target=target,
                seq=len(self.events) + 1,
                ns=time.monotonic_ns(),
                id=key,
                frame=obj["frame"],
                action=action,
                result=result,
                reason=reason,
                ack=self.ack,
                request_ack=obj["ack"],
                cmd_sha256=hashlib.sha256(json.dumps(obj, sort_keys=True).encode()).hexdigest()
                if result != "no_action"
                else None,
            )
            self.events.append(row)
            return row

    def choose(self, point):
        return self._inspect(point, lambda: self.fresh() and self.connected())

    def _inspect(self, point, active):
        if (
            type(point) is not list
            or len(point) != 2
            or any(type(i) is not int for i in point)
            or not 0 <= point[0] < 1280
            or not 0 <= point[1] < 800
        ):
            return "rejected", "invalid"
        u, v = point
        _, d, f = self.arrays
        z = float(d[v, u])
        if not 0 < z < 1.397:
            return "no_action", "outside"
        pose = self.meta["pose"]
        valid = False
        reasons = pose["reasons"] if pose else []
        if self.meta["gate"] == "stopped" or self.meta["points"]:
            try:
                check = self.select(*self.arrays, point.copy(), self.receipt.copy())
                if set(check) != {"click", "pose", "reasons", "confirmed"} or check["click"] != point:
                    raise ValueError("unpaired selection")
                reasons = check["reasons"]
                if type(reasons) is not list or not set(reasons) <= REASONS | {
                    "arrival_unconfirmed",
                    "background",
                    "click_boundary",
                }:
                    raise ValueError("unrecognized reasons")
                if check["pose"] is not None:
                    pose = checked_pose(check["pose"])
                    valid = self.meta["gate"] == "stopped" and check["confirmed"] is True and check["reasons"] == []
            except (ValueError, TypeError, KeyError, RuntimeError):
                return "rejected", "interlock"
        x, y = (u - 639.5) * z / f, (399.5 - v) * z / f
        if pose and not pose["reasons"]:
            angle = math.radians(pose["yaw"])
            c, s = math.cos(angle), math.sin(angle)
            dx, dy = x - pose["x"], y - pose["y"]
            inside = (
                abs(c * dx + s * dy) < pose["length"] / 2
                and abs(c * dy - s * dx) < pose["width"] / 2
                and abs(1.4 - z - pose["height"]) < 0.003
            )
            valid = (
                (valid or self.meta["gate"] == "archive")
                and inside
                and pose["top_fill"] >= 0.98
                and pose["edge_m"] >= 0.01
            )
        else:
            valid = False
        if not active():
            return "rejected", "stale"
        single = None
        if valid and self.review is not None:
            try:
                item = self.review(*self.arrays, self.receipt.copy(), click=point.copy())
                if (
                    type(item) is not dict
                    or set(item) != {"click", "pose", "confirmed", "reasons"}
                    or item["click"] != point
                    or item["pose"] != pose
                    or type(item["reasons"]) is not list
                    or not set(item["reasons"])
                    <= REASONS
                    | {"non_unique", "near_edge", "grip_size", "click_boundary", "arrival_unconfirmed", "background"}
                ):
                    raise ValueError("unpaired review")
                single = dict(
                    reasons=item["reasons"],
                    matched=item["confirmed"] is True and not item["reasons"] and pose["edge_m"] >= 0.020,
                )
            except (KeyError, TypeError, RuntimeError, ValueError):
                return "rejected", "interlock"
            if not active():
                return "rejected", "stale"
        self.selection = dict(
            point=point, reasons=reasons, xyz=[x, y, 1.4 - z], pose=pose, reviewable=valid, single=single
        )
        return "no_action", "selection"


def gateway(panel):
    """Loopback only. The browser cannot provide observations or enable skills."""

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def setup(self):
            super().setup()
            self.connection.settimeout(2)

        def respond(self, status, body=None, mime="application/json"):
            if not isinstance(body, bytes):
                body = json.dumps(body, allow_nan=False).encode()
            self.send_response(status)
            self.send_header("Content-Type", mime)
            self.send_header("Content-Length", str(len(body)))
            if mime == "application/octet-stream":
                self.send_header("X-Nero-Preview", f"{self.path} 1280x800")
            self.send_header("Cache-Control", "no-store")
            self.send_header("X-Content-Type-Options", "nosniff")
            self.send_header(
                "Content-Security-Policy",
                "default-src 'none'; script-src 'self'; style-src 'self'; connect-src 'self'; img-src blob:; "
                "frame-src 'none'; worker-src 'none'; frame-ancestors 'none'; base-uri 'none'; form-action 'none'",
            )
            self.send_header("Cross-Origin-Resource-Policy", "same-origin")
            self.end_headers()
            self.wfile.write(body)

        def allowed(self):
            host = f"127.0.0.1:{self.server.server_port}"
            return (
                self.headers.get("Host") == host
                and self.headers.get("Sec-Fetch-Site", "none") in ("none", "same-origin")
                and (self.path in ASSETS or self.headers.get("X-Nero-Session") == panel.session)
                and (self.command != "POST" or self.headers.get("Origin") == "http://" + host)
            )

        def do_GET(self):
            if not self.allowed():
                return self.respond(403)
            if self.path in ASSETS:
                file, mime = ASSETS[self.path]
                return self.respond(
                    200,
                    (HERE / file)
                    .read_bytes()
                    .replace(b"__SESSION__", panel.session.encode())
                    .replace(b"__MAPPING__", b"1" if callable(panel.mapped_command) else b"0"),
                    mime + "; charset=utf-8",
                )
            if self.path == "/state":
                return self.respond(200, panel.state())
            with panel.lock:
                for name in panel.images:
                    if self.path == f"/{panel.frame}/{name}":
                        image = panel.images[name]
                        rgb, d, _ = panel.arrays
                        break
                else:
                    return self.respond(404)
            if self.headers.get("Accept") == "application/octet-stream":
                pixels = rgb if name == "rgb" else depth_preview(d)
                return self.respond(200, pixels.tobytes(), "application/octet-stream")
            self.respond(200, image, "image/png")

        def do_POST(self):
            if not self.allowed() or self.path != "/review":
                return self.respond(403)
            try:
                size = int(self.headers.get("Content-Length", "0"))
                if not 0 < size <= 1024 or self.headers.get("Content-Type") != "application/json":
                    return self.respond(400)
                obj = json.loads(self.rfile.read(size), object_pairs_hook=unique_fields)
            except (ValueError, RecursionError):
                return self.respond(400)
            if type(obj) is dict and "click" in obj and callable(panel.mapped_command):
                if set(obj) != {"session", "frame", "id", "ack", "action", "point", "click"}:
                    return self.respond(400)
                click = obj.pop("click")
                return self.respond(200, panel.mapped_command(obj, click if valid_click(click) else None))
            self.respond(200, panel.command(obj))

    return HTTPServer(("127.0.0.1", 0), Handler)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--sha256", help="public NPZ digest, default first archive exposure")
    parser.add_argument("--arrival", action="store_true", help="review archived stop curtain and exact picks")
    parser.add_argument("--seconds", type=int, default=600)
    args = parser.parse_args()
    if not 1 <= args.seconds <= 1800:
        parser.error("expected 1 to 1800 seconds")
    panel = Panel()
    if args.arrival:
        panel.arrival(*archive(args.sha256, PUBLIC.parent / "arrival"))
    else:
        panel.publish(*archive(args.sha256), trigger=1)
    with gateway(panel) as server:
        print(f"http://127.0.0.1:{server.server_port}/", flush=True)
        server.timeout = 0.25
        deadline = time.monotonic() + args.seconds
        while time.monotonic() < deadline:
            server.handle_request()


if __name__ == "__main__":
    main()
