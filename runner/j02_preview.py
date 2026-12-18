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
HANDOFF_VERSION = "e10228a3d5a9ea1687c157e13631a845bdd4d74a381de90d7893dccbc894f3fb"
HANDOFF_PLAN = "a6d747190ff03a28bc644132237fa485bc48ed36b461c4f9fe25a098e0c9cc0f"
PANEL_VERSION = "ddceff600eed07b68e2aed3eb1dfeb5ad69d1b6267e1edb641bf27718bdf6dae"
PANEL_PLAN = "70c7e6148b52a5f979064d28668d11ed4a0cc6195123c9b7b5f6e4b50e30e5fa"
INTERACTION = r"j02-(compact|handoff|panel)-interact-[0-9a-f]{32}"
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
    controller = len(parts) == 3 and parts[2] == "controller.json" and re.fullmatch(INTERACTION, parts[1])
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
            if reply["result"] == "rejected" and reply.get("reason") == "point_unconfirmed":
                label += " · 工位未确认点位（point_unconfirmed）"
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
HANDOFF_INTERRUPTED = "j02-handoff-interact-d62d60e1b6689e0d147bc277dd77d533"
PANEL_INTERRUPTED = "j02-panel-interact-4ced6e8f4ddddb28782d52c52ac4d7f4"
REVIEWED = "j02-panel-interact-eb07836111c155c522f770f914fba48f"
REVIEWED_REPORT = "96ea866471af4283139c28de60efa27677e93ffeca0abf4add08c3afea060d78"
FIXED = {
    PANEL_INTERRUPTED: "6166072cc63d7af9bec6db64e6403cd9e24f8925fa183d536ab0f262be88ce9b",
    REVIEWED: "970b9544f0616065ac6b425e5112cf3cf0c11fa7c441c8d3c6b1a103bff37de7",
    BASE: "db1b6f7eecd4770219b3b30741838739396c671bf7e754e797d0c052d8e47a20",
    HANDOFF_INTERRUPTED: "1cde547bd8d03c80cfad865147970b1c7154c189bfb163219afed61fed9db139",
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


def version_for(name, pre, pin):
    require(
        pre["layout"] == "compact" and type(pre["fixture"]) is int and pre["fixture"] == 0 and pre["prior_reads"] == []
    )
    if name.startswith("j02-panel-"):
        require(
            pin == PANEL_PLAN
            and pre["inputs"] == PANEL_VERSION
            and pre["compact_parent"] == VERSION
            and pre["handoff_parent"] == HANDOFF_VERSION
            and pre["focus_policy"] == "official-panel-104-before-input-v1"
        )
        return 61
    require("handoff_parent" not in pre)
    if name.startswith("j02-handoff-"):
        require(
            pin == HANDOFF_PLAN
            and pre["inputs"] == HANDOFF_VERSION
            and pre["compact_parent"] == VERSION
            and pre["focus_policy"] == "official-launcher-once-before-input-v1"
        )
        return 60
    require(pre["inputs"] == VERSION and "focus_policy" not in pre and "compact_parent" not in pre)
    if name != BASE:
        require(pin == "3260bc31a4e88e0f8356faa2ced6cfe9e8c5875444b1897dd41240220e595027")
    return 59


FAULTS = dict(
    fail_focus="焦点丢失",
    fail_occluded="窗口遮挡",
    fail_closed="窗口关闭",
    fail_terminated="窗口进程结束",
    fail_unverified="交接未核验",
    fail_transition_timeout="切换超时",
    fail_launcher_timeout="启动器超时",
    fail_repeat_loss="再次失去焦点",
    fail_edge="输入边沿异常",
    fail_input="输入异常",
    fail_output="输出异常",
    fail_navigation="导航失败",
    fail_expired="已过期",
    fail_ready_timeout="就绪超时",
    fail_startup="启动失败",
    fail_pipe="管道异常",
    fail_registration="注册失败",
    fail_control="控制通道异常",
)


PANEL_FAULTS = dict(
    fail_panel_query="面板查询失败",
    fail_panel_missing="未找到面板",
    fail_panel_owner="面板所属进程不符",
    fail_panel_geometry="面板位置或尺寸不符",
    fail_panel_signature="官方签名核验失败",
    fail_panel_changed="面板所属应用变化",
    fail_panel_inactive="宿主失活或前台条件不符",
)


def diagnostics(background, version=60):
    faults = FAULTS | PANEL_FAULTS if version == 61 else FAULTS
    counts = [background.get("host_activation_down"), background.get("host_activation_up")]
    first = background.get("host_first_failure")
    public = dict(
        activation=counts if all(type(n) is int and 0 <= n <= 8192 for n in counts) else None,
        failure=faults.get(first.get("code"), "其他异常") if first else None,
    )
    if version == 61:
        count = background.get("host_panel_verified")
        public["panelChecks"] = count if type(count) is int and 0 <= count <= 8192 else None
    return public


def incomplete(result, extra, native=None, *, version=60):
    require(result["complete"] is False and result["status"] != "completed")
    return dict(
        version=version,
        partial=True,
        observe=False,
        status="缺失",
        monitor=MONITOR.get(result["status"], "未完成"),
        nativeRows=audit_rows(native) if native else [],
        clicks=len(native["clicks"]) if native else None,
        edges=len(native["edges"]) if native else None,
        rows=[],
        shots=[],
        selected="—",
        actual="—",
        verified=False,
        **extra,
    )


def offline_review(name, controller_pin, report_pin):
    # Only the two immutable hashes bind the static samples and support assessment.
    if name != REVIEWED:
        return {}
    require(controller_pin == FIXED[REVIEWED] and report_pin == REVIEWED_REPORT)
    return {"offlineSupport": "B"}


def project(name):
    mode = "observe" if name == BASE else "interact"
    require(name == BASE or re.fullmatch(INTERACTION, name))
    root = ("out", name)
    controller_pin = FIXED.get(name)
    control = json.loads(read((*root, "controller.json"), controller_pin))
    require(control["missing"] == [])
    result = json.loads(read((*root, "result.json"), control["sha256"]["result.json"]))
    pins = result["evidence"]
    pre = json.loads(read((*root, "preregistration.json"), pins["preregistration.json"]))
    version = version_for(name, pre, pins["preregistration.json"])
    require(pre["source"] == result["operator"] == "unverified")
    require(all(d["mode"] == mode and d["score"] is False for d in (result, pre)))
    background = json.loads(read((*root, "background.json"), control["sha256"]["background.json"]))
    has_diagnostics = version in (60, 61)
    extra = diagnostics(background, version) if has_diagnostics else {}
    if has_diagnostics and ("native.json" not in pins or pins["native.json"] == digest(b"")):
        return incomplete(result, extra, version=version)
    native = json.loads(read((*root, "native.json"), pins["native.json"]))
    require(native["operator"] == "unverified")
    if has_diagnostics and "binding.json" not in pins:
        return incomplete(result, extra, version=version)
    binding = json.loads(read((*root, "binding.json"), pins["binding.json"]))
    reg = native["registration"]
    path = ("snapshot", "sim", "out", "nero_operator")
    if has_diagnostics and not any(key.startswith("snapshot/") for key in pins):
        return incomplete(result, extra, version=version)
    (session,) = read(root + path)
    require(re.fullmatch("[0-9a-f]{32}", session))
    bound = dict(registration_sha256=canonical_hash(reg), page_session_sha256=digest(session.encode()))
    require(binding == dict(bound, binding_sha256=canonical_hash(bound), bound_ns=binding["bound_ns"]))
    require(reg["registered_ns"] < binding["bound_ns"] < reg["expires_ns"])
    trial = (*path, session, "trial")

    def record(key):
        return json.loads(read(root + trial + (key,), pins["/".join((*trial, key))]))

    required = ("runner.json", "report.json", "events.json")
    require(all(key.startswith("/".join(trial) + "/") for key in pins if key.startswith("snapshot/")))
    if has_diagnostics and any("/".join((*trial, key)) not in pins for key in required):
        return incomplete(result, extra, native, version=version)
    timing, report, events = map(record, required)
    require(timing["mode"] == mode and timing["score"] is False)
    require(
        all(d["session"] == session and d["source"] == "unverified" and d["fixture"] == 0 for d in (report, timing))
    )
    require(events[0]["session"] == session and report["steps"] == timing["steps"])
    require(all(type(d["fixture"]) is int and d["fixture"] == 0 for d in (pre, timing, report)))
    require(timing["report_sha256"] == pins["/".join((*trial, "report.json"))])
    require(report["sha256"]["events.json"] == pins["/".join((*trial, "events.json"))])
    terminal = report["terminal"]
    # These builds do not independently verify a landing.
    require(terminal["actual_lane"] is None and terminal["verified"] is False)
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
    extra.update(offline_review(name, controller_pin, timing["report_sha256"]))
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
        monitor=MONITOR.get(
            result["status"],
            "观察结束"
            if mode == "observe"
            else "监督正常退出"
            if result["complete"] and control["exit_code"] == 0
            else "未完成",
        ),
        commands=sum(e["kind"] == "command" for e in events),
        nativeRows=audit_rows(native),
        epoch=bool(timing.get("epoch_ns")),
        duration=round((timing["end_ns"] - origin) / 1e9, 3),
        version=version,
        **extra,
        rows=timeline(events, origin),
        steps=int(report["steps"]),
    )


def payload():
    runs = [project(BASE)]
    names = [n for n in read(("out",)) if re.fullmatch(INTERACTION, n)]
    sealed = []
    for name in names:
        try:
            sealed.append((read(("out", name, "controller.json"), modified=True), name))
        except (OSError, ValueError):
            continue
    # Retain the pinned archives when the latest four trials rotate.
    candidates = [n for n in (INTERRUPTED, HANDOFF_INTERRUPTED, PANEL_INTERRUPTED, REVIEWED) if n in names]
    candidates.extend(n for _, n in sorted(entry for entry in sealed if entry[1] not in FIXED)[-4:])
    for name in candidates:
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


STUDIO = {
    "studio.html": "dfa8a60ca8500a90a0719c6dcfdcec2fd1caf3690d4e863b177fb809074da7e5",
    "studio.js": "bad54fcabf2f47bb79cbe1ce5f201bc9295a7233ef09fc5e6de7718ef7ef8b96",
    "studio.css": "cdab353b1428808eac10c5a0e20e9d6dec6ce69d220aaeabaef50d1956db2cf6",
}
VIEW_INDEX = "5ba3cd68597a19e5078780dfeb0edb008defd99d88c494bb52f227da7cf9313b"
MIME = {
    "html": "text/html",
    "js": "text/javascript",
    "css": "text/css",
    "json": "application/json",
    "bin": "application/octet-stream",
    "jpg": "image/jpeg",
    "png": "image/png",
}


MIX_INDEX = {
    41: "efe6d1f5a2c971d64c3138a19d8d7c0b7108bd6a8c4bf871067107b5e979fff5",
    42: "1b41d3cbc5d56da46627dc11a7aab96045c43a4bbfcb725f7d38d5af27ef4ef8",
    43: "fd1e83913a109945bf1347909cb9ba252fbddb6a1b9a92a4ea013bc0563f22cc",
    44: "76f40bb547fccc702c8ae72a3547e44aea3b5dd0dc6285b1e218d5d41858192f",
    45: "b81ecdce5ce6cad059784e29e85ad306993cd14ce04e24d59c9d58be2f02307f",
    51: "17263ed2a80f10561c97212c58ebb11f91d38bdaa79dbd22511964f5b547dd0e",
    52: "9a02109453229b7f28672eaca11ecc772cbe3bbe875aa76789f436335deed605",
    53: "4276d3115ccfd5e1e9434efaa9ab170fa216f8c9600a79da1d9fb4ecbf61d48a",
    54: "37a688a5ff0b553cf4cbbe58fcfd21d17e6b2932fab520186ac153c060374ad3",
    55: "ec52267c34618abb03ebf15d25fadfc2389f7dd8347bf2cefaa36c7ec4d5d66c",
    56: "4ba165d636a46261121fed9a209eb07a1450f0d72fcd498fe56839b05f72f2bd",
    57: "70160e1e768a8549ea33f19a286724fb98784082505bbd1c34b8af9446f04d34",
    58: "4a6c06c1d72b0e0225c8097bf7f891a7ed24bab993270731b0d7e1ec7fbe183e",
    59: "3b947572b9ceaa0e4d1249d39f625b3ebd929ef0a8243ca448840c54ca207a4d",
}
PAPERS = {
    "paper0.png": "1f47bc1afd84ea544742d11c9cd3b7334c3d453d793528b7824e908e9b37f6c9",
    "paper1.png": "e939ffc5dedbf2f5ab6809b2461a72e663adb6c97f5be182d7ca2814f6ac14c9",
    "paper2.png": "0ec2128908f50d979d3455dfdfe2c70c02776c610a24f681d7c471aafd9cb4ba",
    "paper3.png": "fcfc7ea8d8fe5cdfbb1614c62bfbf9a3681a7ac6ecb6153530bf97ca2c151d4b",
}


def mixed_assets(routes, seed, index_pin):
    prefix = ("out", "mix-views-v2", str(seed))
    index = json.loads(read((*prefix, "index.json"), index_pin))
    require(isinstance(index, dict) and "scene.json" in index and len(index) < 600)
    blob = read((*prefix, "scene.json"), index["scene.json"])
    scene = json.loads(blob)
    require(
        scene["seed"] == seed
        and len(scene["cameras"]) == 7
        and len(scene["items"]) == (1 if seed in (51, 52, 53, 54, 58) else 4)
    )
    expected = (
        {"scene.json"}
        | {f"cam{row[1]}.jpg" for row in scene["frames"]}
        | {f"shot{t}-{i}.png" for t, indices in scene["shots"].items() for i in indices}
    )
    require(set(index) == expected)
    root = f"/mix{seed}"
    routes[root] = routes["/"]
    for name, pin in index.items():
        require(re.fullmatch(r"scene\.json|cam[0-9]+\.jpg|shot[0-9]+-[0-6]\.png", name))
        routes[root + "/" + name] = (
            blob if name == "scene.json" else read((*prefix, name), pin),
            MIME[name.rsplit(".", 1)[1]],
        )


def assets():
    """Validate every local bundle before binding the loopback listener."""
    directory = ("out", "panel-views-v1")
    index = json.loads(read((*directory, "index.json"), VIEW_INDEX))
    keys = {*range(0, 24111, 40), 2050, 24110}
    require(
        isinstance(index, dict)
        and set(index) == {"scene.json", "three.js", "links.bin"} | {f"cam{i}.jpg" for i in keys}
    )
    routes = {}
    for prefix, pins in (((), STUDIO), (directory, index)):
        for name, pin in pins.items():
            path = "/" if name == "studio.html" else "/" + name
            routes[path] = read((*prefix, name), pin), MIME[name.rsplit(".", 1)[1]]
    routes["/single"] = routes["/"]
    for name, pin in PAPERS.items():
        routes["/" + name] = read(("out", "mix-views-v2", name), pin), MIME["png"]
    for seed, index_pin in MIX_INDEX.items():
        mixed_assets(routes, seed, index_pin)
    return routes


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
        if self.path == "/archive":
            body, mime = self.server.page, "text/html"
        elif self.path == "/data":
            body, mime = payload(), "application/json"
        elif self.path in self.server.assets:
            body, mime = self.server.assets[self.path]
        else:
            return self.send_error(404)
        self.send_response_only(200)
        self.send_header("Content-Type", mime + ("; charset=utf-8" if mime.startswith("text/") else ""))
        self.send_header("Content-Length", str(len(body)))
        scripts = "'unsafe-inline'" if self.path == "/archive" else "'self'"
        self.send_header(
            "Content-Security-Policy",
            f"default-src 'none'; script-src {scripts}; style-src 'self' 'unsafe-inline'; "
            "connect-src 'self'; img-src 'self' data:; frame-ancestors 'none'; base-uri 'none'; form-action 'none'",
        )
        self.send_header("Cache-Control", "no-store")
        self.send_header("Referrer-Policy", "no-referrer")
        self.send_header("Cross-Origin-Resource-Policy", "same-origin")
        self.send_header("X-Content-Type-Options", "nosniff")
        self.end_headers()
        self.wfile.write(body)


def main():
    page = read(("j02_preview.html",), "ab191e50844760e9dee163c8c33f51701ede804c8fc2bba11224c55f5cb18567")
    require(project(REVIEWED).get("offlineSupport") == "B")
    bundle = assets()
    with HTTPServer(("127.0.0.1", 18762), Handler) as server:
        server.page, server.assets = page, bundle
        server.serve_forever()


if __name__ == "__main__":
    main()
