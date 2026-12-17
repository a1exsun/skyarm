"""Local viewer for sealed compact public J02 trials. No station dependencies."""

import base64
import hashlib
import io
import json
import os
import re
import stat
import struct
import zipfile
import zlib
from http.server import BaseHTTPRequestHandler, HTTPServer
from pathlib import Path

ROOT = Path(__file__).resolve().parent
BASE = "j02-compact-observe-4f1009fbe3d1c89e46a9ec70759971d1"
VERSION = "a37100f8a27810085d171b04cda454ce06fc5af8262cdbc95fd496ba8abfa51d"
HOST = "127.0.0.1:18762"
ORIGIN = "http://" + HOST
ACTIONS = dict(select="点选", confirm="确认", route="选道", execute="执行", refresh="刷新", estop="急停")
STAGES = dict(
    publish="双镜头发布",
    preview="原图请求",
    public_reads="公开读码",
    dequeue="指令出队",
    renew="重新采集",
    index_permit="分度许可",
    recheck="复核",
    motion_permit="运动许可",
    landing="落道记录",
    invalid="无效输入",
    post_rejected="请求拒绝",
    terminal="结束",
)
REPLIES = dict(done="接受", queued="已排队", rejected="拒绝", duplicate="重复")
STATUSES = dict(failed="未完成", rejected="已拒绝", estop="急停", done="流程完成")
MONITOR = dict(
    window_closed="窗口关闭（window_closed）",
    station_closed="工位关闭",
    window_failed="窗口异常",
    verification_failed="核验失败",
    takeover="接管中止",
    stop="停止",
    background_closed="背景窗口关闭",
    aborted="中止",
    closed="等待关闭超时",
    online="等待上线超时",
    port="等待端口超时",
    archive="等待归档超时",
)
REASONS = dict(
    interrupted="已中断（interrupted）",
    clock_lag="时钟滞后",
    operator_stop="操作急停",
    review_rejected="复核拒绝",
    renew_rejected="重采拒绝",
    first_connection_timeout="首次连接超时",
    no_selection="未选取",
    completed="流程完成",
    stopped="已停止",
    timeout="超时",
)


def require(ok):
    if not ok:
        raise ValueError("invalid archive")


def digest(data):
    return hashlib.sha256(data).hexdigest()


def read(parts, pin=None, *, modified=False):
    listing = parts == ("out",) or (len(parts) == 6 and parts[2:] == ("snapshot", "sim", "out", "nero_operator"))
    controller = (
        len(parts) == 3
        and parts[2] == "controller.json"
        and re.fullmatch("j02-compact-interact-[0-9a-f]{32}", parts[1])
    )
    if not (listing or controller):
        require(isinstance(pin, str) and re.fullmatch("[0-9a-f]{64}", pin))
    fd = os.open(ROOT, os.O_RDONLY | os.O_DIRECTORY | os.O_NOFOLLOW)
    try:
        for part in parts:
            require(re.fullmatch(r"[a-zA-Z0-9_.-]+", part) and part not in (".", ".."))
            child = os.open(part, os.O_RDONLY | os.O_NOFOLLOW | os.O_NONBLOCK, dir_fd=fd)
            os.close(fd)
            fd = child
        info = os.fstat(fd)
        if listing:
            require(stat.S_ISDIR(info.st_mode))
            return os.listdir(fd)
        require(stat.S_ISREG(info.st_mode) and info.st_nlink == 1 and 0 < info.st_size <= 8_000_000)
        if modified:
            require(controller)
            return info.st_mtime_ns
        blob = os.read(fd, info.st_size)
        require(len(blob) == info.st_size and (pin is None or digest(blob) == pin))
        return blob
    finally:
        os.close(fd)


def chunk(tag, body):
    return struct.pack(">I", len(body)) + tag + body + struct.pack(">I", zlib.crc32(tag + body))


def picture(blob, pin):
    with zipfile.ZipFile(io.BytesIO(blob)) as archive:
        require(sorted(archive.namelist()) == sorted(k + ".npy" for k in "shot t camera rgb gray depth focal".split()))
        require(archive.getinfo("rgb.npy").file_size == 3072128)
        require(archive.getinfo("rgb.npy").compress_type == zipfile.ZIP_DEFLATED)
        data = archive.read("rgb.npy")
        require(len(data) == 3072128)
    header = b"\x93NUMPY\x01\x00v\x00{'descr': '|u1', 'fortran_order': False, 'shape': (800, 1280, 3), }"
    rgb = data[128:]
    require(data[:128] == header.ljust(127) + b"\n" and digest(rgb) == pin)
    rows = b"".join(b"\0" + rgb[i : i + 3840] for i in range(0, len(rgb), 3840))
    png = b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", struct.pack(">IIBBBBB", 1280, 800, 8, 2, 0, 0, 0))
    return base64.b64encode(png + chunk(b"IDAT", zlib.compress(rows, 2)) + chunk(b"IEND", b"")).decode()


def lane(value):
    return value if value in ("A", "B", "C", "D", "Q") else "—"


def timeline(events, epoch):
    rows = []
    for event in events:
        kind = event["kind"]
        if kind == "command":
            cmd, reply = event["command"], event["reply"]
            label = ACTIONS.get(cmd["action"], "其他输入")
            point = cmd.get("point")
            if point and len(point) == 2 and all(type(n) is int and 0 <= n < 1280 for n in point):
                label += f" ({point[0]}, {point[1]})"
            if cmd.get("lane"):
                label += " · " + lane(cmd["lane"])
            require(type(reply["ack"]) is int)
            label += f" → {REPLIES.get(reply['result'], '未知')} · ACK {reply['ack']}"
        elif kind == "preview":
            require(type(event["shot"]) is int)
            label = f"原图请求 · 第 {event['shot']} 张"
        elif kind in STAGES:
            label = STAGES[kind]
            if "accepted" in event:
                label += " · " + ("通过" if event["accepted"] else "拒绝")
        else:
            continue
        rows.append([round((event["ns"] - epoch) / 1e9, 3), label])
    return rows


def canonical_hash(data):
    return digest(json.dumps(data, sort_keys=True, separators=(",", ":"), allow_nan=False).encode())


INTERRUPTED = "j02-compact-interact-925432a43e332a61d092c078a5c04ef4"
FIXED = {
    BASE: "db1b6f7eecd4770219b3b30741838739396c671bf7e754e797d0c052d8e47a20",
    INTERRUPTED: "b583465bbbe7232b450a7993e9f77ae50a8cc55d07fee483fbf683461eddbc31",
}


def audit_rows(native):
    # Native timestamps use uptime. Do not mix them with the station monotonic epoch.
    origin = native["registration"]["registered_ns"]
    rows = []
    for index, edge in enumerate(native["edges"], 1):
        require(edge["order"] == index and type(edge["down"]) is bool and type(edge["click_seq"]) is int)
        label = "按下" if edge["down"] else "松开"
        rows.append([round((edge["ns"] - origin) / 1e9, 3), f"{index} · {label} · 点击序号 {edge['click_seq']}"])
    return rows


def outcome(result, terminal, mode):
    reason = terminal["reason"]
    status = terminal["status"]
    require(type(result["complete"]) is bool)
    if mode == "observe" or result["complete"]:
        require(result["status"] == reason)
    else:
        require(result["status"] != "completed")
    if reason == "completed" or status == "done":
        require(
            mode == "interact"
            and result["complete"]
            and status == "done"
            and reason == "completed"
            and result["station_exit"] == 0
            and result["host_exit"] == 0
        )
    else:
        require(status in ("failed", "estop", "rejected") and (mode == "observe" or not result["complete"]))
    return REASONS.get(reason, STATUSES[status])


def project(name):
    mode = "observe" if name == BASE else "interact"
    require(name == BASE or re.fullmatch("j02-compact-interact-[0-9a-f]{32}", name))
    root = ("out", name)
    pin = FIXED.get(name)
    control = json.loads(read((*root, "controller.json"), pin))
    require(control["missing"] == [])
    result = json.loads(read((*root, "result.json"), control["sha256"]["result.json"]))
    pins = result["evidence"]
    pre = json.loads(read((*root, "preregistration.json"), pins["preregistration.json"]))
    native = json.loads(read((*root, "native.json"), pins["native.json"]))
    require(pre["layout"] == "compact" and pre["inputs"] == VERSION and pre["fixture"] == 0 and not pre["prior_reads"])
    require(pre["source"] == native["operator"] == result["operator"] == "unverified")
    binding = json.loads(read((*root, "binding.json"), pins["binding.json"]))
    reg = native["registration"]
    path = ("snapshot", "sim", "out", "nero_operator")
    (session,) = read(root + path)
    require(re.fullmatch("[0-9a-f]{32}", session))
    bound = dict(registration_sha256=canonical_hash(reg), page_session_sha256=digest(session.encode()))
    require(binding == dict(bound, binding_sha256=canonical_hash(bound), bound_ns=binding["bound_ns"]))
    require(reg["registered_ns"] < binding["bound_ns"] < reg["expires_ns"])
    trial = (*path, session, "trial")

    def record(key):
        return json.loads(read(root + trial + (key,), pins["/".join((*trial, key))]))

    timing, report, events = map(record, ("runner.json", "report.json", "events.json"))
    require(all(d["mode"] == mode and d["score"] is False for d in (result, pre, timing)))
    require(
        all(d["session"] == session and d["source"] == "unverified" and d["fixture"] == 0 for d in (report, timing))
    )
    require(events[0]["session"] == session and report["steps"] == timing["steps"])
    require(all(type(d["fixture"]) is int and d["fixture"] == 0 for d in (pre, timing, report)))
    require(timing["report_sha256"] == pins["/".join((*trial, "report.json"))])
    require(report["sha256"]["events.json"] == pins["/".join((*trial, "events.json"))])
    terminal = report["terminal"]
    (end,) = [e for e in events if e["kind"] == "terminal"]
    require(all(end[k] == v for k, v in terminal.items()))
    status = outcome(result, terminal, mode)
    if terminal["status"] == "done":
        require(report["command"] and terminal["id"] == report["command"]["id"] and len(report["exposures"]) == 3)
    if name == INTERRUPTED:
        require(
            result["status"] == "window_closed"
            and terminal["reason"] == "interrupted"
            and report["steps"] == 9453
            and not native["clicks"]
            and not native["edges"]
        )
    if mode == "observe":
        background = json.loads(read((*root, "background.json"), control["sha256"]["background.json"]))
        require(
            background["no_input_observed"] is True
            and result["complete"] is True
            and not native["edges"]
            and not native["clicks"]
            and report["command"] is None
            and terminal["reason"] == "no_selection"
            and not any(e["kind"] == "command" for e in events)
        )
    shots = []
    for event in events:
        if event["kind"] not in ("publish", "renew", "recheck") or not event.get("narrow"):
            continue
        require(len(shots) < 12)
        pair = []
        for camera, pin in zip(("wide", "narrow"), event["hashes"], strict=True):
            frame = event[camera]
            n = frame["shot"]
            require(type(n) is int and 1 <= n <= 99)
            key = f"frame{n}.npz"
            blob = read(root + trial + (key,), report["sha256"][key])
            codes = [
                c["text"]
                for c in frame["codes"]
                if re.fullmatch(r"SA[0-9]{8}", c["text"]) and c["text"] in report["public_reads"]
            ]
            pair.append(dict(image=picture(blob, pin), codes=codes))
        shots.append(dict(pair=pair, step=int(event["step"]), stage=STAGES[event["kind"]]))
    require(shots or (mode == "interact" and not result["complete"]))
    origin = timing.get("epoch_ns") or timing["waiting_ns"]
    return dict(
        observe=mode == "observe",
        shots=shots,
        clicks=len(native["clicks"]),
        edges=len(native["edges"]),
        selected=lane((report["command"] or {}).get("lane")),
        actual=lane(terminal["actual_lane"]),
        verified=terminal["verified"] is True,
        status=status,
        monitor=MONITOR.get(result["status"], "核验通过" if result["complete"] else "未完成"),
        commands=sum(e["kind"] == "command" for e in events),
        nativeRows=audit_rows(native),
        epoch=bool(timing.get("epoch_ns")),
        duration=round((timing["end_ns"] - origin) / 1e9, 3),
        version=59,
        rows=timeline(events, origin),
        steps=int(report["steps"]),
    )


def payload():
    runs = [project(BASE)]
    if INTERRUPTED in read(("out",)):
        try:
            runs.append(project(INTERRUPTED))
        except Exception:
            pass
    names = [n for n in read(("out",)) if n != INTERRUPTED and re.fullmatch("j02-compact-interact-[0-9a-f]{32}", n)]
    sealed = []
    for name in names:
        try:
            sealed.append((read(("out", name, "controller.json"), modified=True), name))
        except (OSError, ValueError):
            continue
    for _, name in sorted(sealed)[-4:]:
        try:
            runs.append(project(name))
        except Exception:
            continue  # Incomplete or invalid archives never become public.
    return json.dumps(runs, ensure_ascii=False).encode()


def allowed(headers):
    return (
        headers.get_all("Host") == [HOST]
        and headers.get_all("Origin", []) in ([], [ORIGIN])
        and headers.get_all("Sec-Fetch-Site", []) in ([], ["none"], ["same-origin"])
        and not headers.get_all("Referer")
        and not headers.get_all("Transfer-Encoding")
        and not headers.get_all("Content-Length")
    )


class Handler(BaseHTTPRequestHandler):
    def setup(self):
        super().setup()
        self.connection.settimeout(3)

    def log_message(self, *args):
        pass

    def send_error(self, code, *args):
        self.close_connection = True
        self.send_response_only(code)
        self.end_headers()

    def do_GET(self):
        if not allowed(self.headers) or self.requestline != f"GET {self.path} HTTP/1.1":
            return self.send_error(403)
        if self.path == "/":
            body, mime = self.server.page, "text/html"
        elif self.path == "/data":
            body, mime = self.server.data, "application/json"
        else:
            return self.send_error(404)
        self.send_response_only(200)
        self.send_header("Content-Type", mime + "; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        self.send_header(
            "Content-Security-Policy",
            "default-src 'none'; script-src 'unsafe-inline'; style-src 'unsafe-inline'; "
            "connect-src 'self'; img-src data:; frame-ancestors 'none'; base-uri 'none'; form-action 'none'",
        )
        self.send_header("Cache-Control", "no-store")
        self.send_header("Referrer-Policy", "no-referrer")
        self.send_header("Cross-Origin-Resource-Policy", "same-origin")
        self.send_header("X-Content-Type-Options", "nosniff")
        self.end_headers()
        self.wfile.write(body)


def main():
    page = read(("j02_preview.html",), "6d2a3166268a02dcd26866189d24552c87697a30e9de378ad7eb2c149f3bf7f1")
    data = payload()
    with HTTPServer(("127.0.0.1", 18762), Handler) as server:
        server.page, server.data = page, data
        server.timeout = 1
        while True:
            for _ in range(12):
                server.handle_request()
            try:
                server.data = payload()
            except Exception:
                server.data = b"[]"


if __name__ == "__main__":
    main()
