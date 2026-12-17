"""Single-item E development policy. Only public pixels, text and acknowledged intents."""

import hashlib
import math
import re

import numpy as np

ACTIONS = ("select", "confirm", "route", "execute")
NUMBER = r"SA[0-9]{8}"
HISTORY = "\n同批此前公开读数（每件一行）\n"


def require(ok, reason):
    if not ok:
        raise ValueError(reason)


def natural(value):
    return type(value) is int and 0 <= value < 2**53


def destination(rules, texts):
    """Parse the displayed v1 table, never derive a lane from digits or prose."""
    table, sep, history = rules.partition(HISTORY)
    lines = table.splitlines()
    require(
        len(lines) == 12
        and lines[0] == "NERO 开发分拣规则 v1"
        and lines[1] == "单号为 SA 加八位 ASCII 数字，按完整单号查表，数字本身不表示出口。"
        and lines[-1]
        == "无法确认归属、重复拍摄结果不一致或工位拒绝时安全停机，不以停机代替送达。禁止根据件序或场景推测出口。",
        "rules",
    )
    routes = {}
    for row in lines[2:-2]:
        m = re.fullmatch(f"({NUMBER}) ([A-D])", row)
        require(m and m[1] not in routes, "table")
        routes[m[1]] = m[2]
    anomaly = re.fullmatch(
        "同件复拍的相同单号只计一次。两次有效读数必须一致，单码须归属本件。"
        "空白、冲突、未列单号，以及同批此前不同件已公开读到的同号，均选 ([A-DQ])。"
        "只有实际送至 \\1 才算隔离。",
        lines[-2],
    )
    require(anomaly and anomaly[1] not in routes.values(), "exceptions")
    seen = set()
    if sep:
        require(history and len(history.splitlines()) <= 30, "history")
        for row in history.splitlines():
            if row != "—":
                entries = row.split(" · ")
                require(all(re.fullmatch(NUMBER, k) for k in entries), "history")
                seen.update(entries)
    if len(texts) != 1 or texts[0] in seen:
        return anomaly[1]
    return routes.get(texts[0], anomaly[1])


def locate(image, center, fovy):
    """Use belt contrast around the displayed stop, rejecting separated peaks and edge clutter."""
    require(
        type(image) is np.ndarray
        and image.shape == (800, 1280, 3)
        and image.dtype == np.uint8
        and image.flags.c_contiguous,
        "rgb",
    )
    h, w = image.shape[:2]
    focal = h / 2 / math.tan(math.radians(fovy / 2))
    u, v = round((w - 1) / 2 + center * focal / 1.4), (h - 1) // 2
    radius = round(focal * 0.055 / 1.4)
    crop = image[v - radius : v + radius, u - radius : u + radius].astype(np.int16)
    require(crop.shape[:2] == (2 * radius, 2 * radius), "edge")
    border = np.concatenate((crop[:3], crop[-3:], crop[:, :3].transpose(1, 0, 2), crop[:, -3:].transpose(1, 0, 2)))
    belt = np.median(border, axis=(0, 1))
    mask = np.max(np.abs(crop - belt), axis=2) > 28
    limits = []
    for profile in (mask.sum(axis=0), mask.sum(axis=1)):
        peaks = np.flatnonzero(profile >= radius * 0.3)
        require(len(peaks) >= radius * 0.65 and len(peaks) <= radius * 1.5 and np.all(np.diff(peaks) == 1), "ambiguous")
        limits.append((int(peaks[0]), int(peaks[-1])))
    (a, b), (c, d) = limits
    require(min(a, c, 2 * radius - b, 2 * radius - d) > 3 and abs(b - a - d + c) < radius * 0.25, "boundary")
    require(mask[c : d + 1, a : b + 1].mean() > 0.66, "occluded")
    mask[max(c - 3, 0) : d + 4, max(a - 3, 0) : b + 4] = False
    require(mask.sum() < radius * 0.25, "neighbor")
    x, y = u - radius, v - radius
    return (x + a, x + b, y + c, y + d), focal


def readings(shot, box):
    a, b, c, d = box
    texts = []
    require(type(shot["codes"]) is list and len(shot["codes"]) <= 32, "codes")
    for code in shot["codes"]:
        require(set(code) == {"corners", "format", "text"} and code["format"] in ("QRCode", "Code128"), "code")
        pts = code["corners"]
        require(len(pts) == 4 and len({tuple(p) for p in pts}) == 4, "corners")
        for x, y in pts:
            require(
                type(x) in (float, int) and type(y) in (float, int) and a + 2 < x < b - 2 and c + 2 < y < d - 2,
                "unassigned",
            )
        turns = []
        for i, (x, y) in enumerate(pts):
            x1, y1 = pts[i - 1]
            x2, y2 = pts[(i + 1) % 4]
            turns.append((x - x1) * (y2 - y) - (y - y1) * (x2 - x))
        require(min(turns) > 1 or max(turns) < -1, "corners")
        text = code["text"]
        require(re.fullmatch(NUMBER, text) and text not in texts, "ambiguous_text")
        texts.append(text)
    return texts


def observe(s, rgb):
    wide, narrow = s["wide"], s["narrow"]
    for shot in (wide, narrow):
        require(set(shot) == {"camera", "shot", "geometry_step", "codes", "t"} and natural(shot["shot"]), "pair")
    require(set(s["receipt"]) == {"status", "center", "target"}, "receipt_fields")
    f = s["frame"]
    require(f == s["intent_frame"] and f > 0 and s["renew_frame"] == s["grip_frame"] == 0, "intent")
    require(
        wide["shot"] == f
        and narrow["shot"] == f + 1
        and wide["camera"] == "feed_top"
        and re.fullmatch("scan_[01]_[012]", narrow["camera"]),
        "pair",
    )
    g = wide["geometry_step"]
    require(
        natural(g)
        and g % 10 == 0
        and narrow["geometry_step"] == g
        and 0 < s["step"] - g < 2500
        and wide["t"] == narrow["t"]
        and abs(wide["t"] - (g + 1) * 0.002) < 1e-8,
        "stale",
    )
    r = s["receipt"]
    require(
        r["status"] == "stopped"
        and type(r["center"]) in (int, float)
        and math.isfinite(r["center"])
        and r["target"] in (0, -0.3)
        and abs(r["center"] - r["target"]) <= 0.02,
        "belt",
    )
    require(type(r["target"]) in (int, float) and narrow["camera"] == f"scan_{int(r['target'] != 0)}_0", "lens")
    require(set(rgb) == {f, f + 1}, "frames")
    point = None
    extents = []
    reads = []
    hashes = []
    for shot, center, angle in ((wide, r["center"], 45), (narrow, r["center"] - r["target"], 11.5)):
        image = rgb[shot["shot"]]
        box, focal = locate(image, center, angle)
        a, b, c, d = box
        mid = ((a + b) // 2, (c + d) // 2)
        require(abs((mid[0] - (image.shape[1] - 1) / 2) * 1.4 / focal - center) < 0.008, "position")
        extents.append(((b - a) / focal, (d - c) / focal))
        if point is None:
            point = mid
            scale = focal
        else:
            require(
                abs((mid[1] - image.shape[0] / 2) / focal - (point[1] - image.shape[0] / 2) / scale) < 0.006, "position"
            )
        reads.append(readings(shot, box))
        hashes.append(hashlib.sha256(image).digest())
    require(math.dist(*extents) < 0.009, "size_disagreement")
    require(set(reads[0]) <= set(reads[1]), "disagreement")
    return point, destination(s["rules"], reads[1]), (f, g, tuple(hashes), repr((wide, narrow, r)), s["rules"])


class Policy:
    """One fresh public snapshot per call. Never retry, simulate clicks or report success."""

    def __init__(self):
        self.session = None
        self.pending = None
        self.anchor = None
        self.step = 0
        self.reason = None

    def _request(self, s, action, point=None, lane=None):
        key = hashlib.sha256(f"{self.session}/{action}/{s['ack']}".encode()).hexdigest()[:32]
        prev = self.pending["id"] if self.pending and action != "estop" else None
        return dict(
            source="script",
            session=self.session,
            frame=s["frame"],
            ack=s["ack"],
            id=key,
            previous=prev,
            action=action,
            point=list(point) if point else None,
            lane=lane,
        )

    def decide(self, s, rgb):
        if self.reason:
            return None
        if (
            type(s) is not dict
            or s.get("source") != "script"
            or type(s.get("session")) is not str
            or not re.fullmatch("[0-9a-f]{32}", s["session"])
            or self.session not in (None, s["session"])
            or not all(natural(s.get(k)) for k in ("frame", "step", "ack"))
        ):
            self.reason = "invalid_session"
            return None
        self.session = s["session"]
        if s.get("terminal") is not None or s.get("phase") == "stopped":
            self.reason = "terminal"
            return None
        try:
            require(
                set(s)
                == set(
                    "session source frame step ack phase terminal enabled fresh intent_open "
                    "intent_frame renew_frame grip_frame receipt rules wide narrow recent".split()
                ),
                "fields",
            )
            require(type(s["enabled"]) is list and type(s["recent"]) is list, "protocol")
            require(s["step"] >= self.step, "rewind")
            self.step = s["step"]
            if s["phase"] == "waiting" and not self.pending and not s["frame"]:
                return None
            if (
                not self.pending
                and s["phase"] == "ready"
                and s["intent_open"] is False
                and s["fresh"] is True
                and not s["recent"]
                and s["enabled"] == ["estop"]
            ):
                return None
            index = 0
            if self.pending:
                last = self.pending
                if s["ack"] == last["ack"] and (not s["recent"] or s["recent"][0]["id"] == last["previous"]):
                    require(
                        s["fresh"] is True
                        and s["intent_open"] is True
                        and s["frame"] == last["frame"]
                        and s["phase"] == "ready",
                        "stale",
                    )
                    require(observe(s, rgb)[2] == self.anchor, "changed")
                    return None
                row = s["recent"][0]
                require(
                    row["id"] == last["id"]
                    and row["frame"] == last["frame"]
                    and row["action"] == last["action"]
                    and row["request_ack"] == last["ack"]
                    and row["ack"] == last["ack"] + 1,
                    "receipt",
                )
                if last["action"] == "execute" and row["result"] == "queued" and s["ack"] >= row["ack"]:
                    self.reason = "queued"
                    return None
                require(row["result"] == "done" and row["ack"] == s["ack"] and last["action"] != "execute", "rejected")
                index = ACTIONS.index(last["action"]) + 1
            else:
                require(not s["recent"], "mixed")
            require(
                s["phase"] == "ready"
                and s["fresh"] is True
                and s["intent_open"] is True
                and ACTIONS[index] in s["enabled"],
                "unavailable",
            )
            point, lane, snapshot = observe(s, rgb)
            require(self.anchor in (None, snapshot), "changed")
            self.anchor = snapshot
            cmd = self._request(s, ACTIONS[index], point, lane if index >= 2 else None)
            self.pending = cmd.copy()
            return cmd
        except (TypeError, KeyError, IndexError, ValueError, OverflowError, AttributeError) as exc:
            self.reason = str(exc) if type(exc) is ValueError and str(exc).isidentifier() else "invalid"
            if type(s.get("enabled")) is list and "estop" in s["enabled"]:
                return self._request(s, "estop")
            return None
