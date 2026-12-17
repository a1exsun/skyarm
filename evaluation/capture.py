"""One-shot passive witness for two explicitly selected macOS windows. No station or scoring imports."""

import argparse
import base64
import datetime
import hashlib
import json
import os
import re
import stat
import subprocess
import tempfile
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
ORCA = "/Applications/Orca.app/Contents/Resources/bin/orca"
TITLE = "SkyArm 合成分拣台"
BUNDLE = "com.openai.sky.dive"
RECEIPT = re.compile(
    r"#(\d+) ([a-f0-9]{8}) (start|pick_aligned|pick|scan_top|scan|rotate|home|release|handover|flip|jog|grip|place|"
    r"reset|estop|item_done) "
    r"(done|failed|dropped|rejected)\b"
)
MAX_BYTES = 1024 * 1024
MAX_PAIRS = 16


def sha(raw):
    return hashlib.sha256(raw).hexdigest()


def utc():
    return datetime.datetime.now(datetime.UTC).isoformat()


class Rejected(ValueError):
    """Only literal policy reasons, never external exception messages."""


def require(ok, reason):
    if not ok:
        raise Rejected(reason)


def options(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    for key in ("browser-pid", "window-id", "launcher-pid", "seconds"):
        parser.add_argument("--" + key, type=int, required=True)
    parser.add_argument("--items", type=int, choices=[1, 2, 3], default=1)
    parser.add_argument("--title", choices=[TITLE], required=True)
    parser.add_argument("--bundle", choices=[BUNDLE], required=True)
    parser.add_argument("--prompt-sha256", required=True)
    parser.add_argument("--reply-sha256")
    parser.add_argument("--out", type=Path, required=True)
    a = parser.parse_args(argv)
    require(
        0 < a.seconds <= 240
        and min(a.browser_pid, a.window_id, a.launcher_pid) > 0
        and a.browser_pid != a.launcher_pid,
        "invalid duration or identifiers",
    )
    require(re.fullmatch("[a-f0-9]{64}", a.prompt_sha256), "expected lowercase SHA-256")
    if a.reply_sha256 is not None:
        require(a.items == 1 and re.fullmatch("[a-f0-9]{64}", a.reply_sha256), "bad reply commitment")
    return a


def command(a, browser, pixels):
    pid = a.browser_pid if browser else a.launcher_pid
    cmd = [ORCA, "computer", "get-app-state", "--environment", "local", "--json", "--app", f"pid:{pid}"]
    if browser:
        cmd.extend(["--window-id", str(a.window_id)])
    cmd.extend(["--screenshot-format", "jpeg", "--screenshot-max-edge", "1280"] if pixels else ["--no-screenshot"])
    return cmd


def read(cmd, timeout):
    r = subprocess.run(
        cmd, stdin=subprocess.DEVNULL, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, timeout=timeout
    )
    require(r.returncode == 0 and len(r.stdout) < 2 * MAX_BYTES, "Orca read failed or too large")
    return json.loads(r.stdout)["result"]


def lines(result, a, browser):
    sn = result["snapshot"]
    require(not sn.get("treeDiff") and not (sn.get("truncation") or {}).get("truncated"), "partial AX")
    tree = sn["treeText"]
    rows = [x.strip() for x in tree.splitlines() if x.strip()]
    require(3 <= len(rows) <= 600 and len(tree) < 60000, "unexpected tree")
    pid, bundle, title, name, role = (
        (a.browser_pid, "com.google.Chrome", TITLE, "Google Chrome", "standard window")
        if browser
        else (a.launcher_pid, BUNDLE, "Skydive Launcher", "Skydive", "system dialog")
    )
    require(
        rows[:3] == [f"App={bundle} (pid {pid})", f'Window: "{title}", App: {name}.', f"0 {role} {title}"],
        "window identity mismatch",
    )
    wid = ((result.get("screenshotStatus") or {}).get("metadata") or {}).get("windowId")
    if browser and wid is not None:
        require(int(wid) == a.window_id, "browser window changed")
    body = []
    for row in rows[3:]:
        row = row.removeprefix("The focused UI element is ").removesuffix(".")
        m = re.fullmatch(r"\d+ (.+)", row)
        require(m, "unexpected AX line")
        body.append(m[1])
    return body, wid


def launcher_state(rows, digest):
    seen, typed, working = False, False, "container Working" in rows
    scroll = False
    remaining = iter(rows)
    for row in remaining:
        bar = re.fullmatch(r"scroll bar (0(?:\.[0-9]+)?|1(?:\.0+)?)", row)
        if bar and typed and not scroll:
            scroll = True
            for expected in (
                "value indicator " + bar[1],
                "increment arrow button",
                "decrement arrow button",
                "increment page button",
                "decrement page button",
            ):
                require(next(remaining, None) == expected, "unknown Launcher content")
            continue
        m = re.fullmatch(r"text entry area \(settable\) Instructions(?: (.+))?, Placeholder: Control computer", row)
        if m:
            seen = True
            if m[1]:
                require(sha(m[1].encode()) == digest, "foreign instruction")
                typed = True
        elif row == "container Working" or (working and row in ("image", "text 处理仿真包裹")):
            continue
        else:
            require(
                re.fullmatch(
                    r"system dialog Skydive Launcher|container|scroll area"
                    r"(?:, Secondary Actions: scroll up, scroll down)?"
                    r"|button (?:Stop Skydive|Speak to Skydive|Dismiss usage notice)|text Control computer"
                    r"|text Usage Weekly usage · \d{1,3}%",
                    row,
                ),
                "unknown Launcher content",
            )
    require(seen, "missing instruction field")
    return ("working" if working else "idle", typed)


# Fail closed on unexpected AX vocabulary. No raw tree, routing table or instruction text is persisted.
VOCAB = re.compile(
    r"抓前顶扫|top_unverified|clear|decode_error|glare|outside|partial|"
    r"本批前件已读|与前件同码|无报警|无|承托|载荷|外展|预载|接管|泄压|复吸已退叉|复吸确认|复吸|已退叉|"
    r"held support=clear offset_x=|quarantine_required support=recovered offset_x=|"
    r"axlistmarker, Value: •|column header|settable|Value:|量规纠偏吸取|请先在顶视画面上选点|，|"
    r"infeed_started|held offset_x=|triggered|placed|closed|operator|start|"
    r"pick_aligned|pick|scan_bottom|scan_side|scan_top|scan|place"
    r"|item_done|handover|flip|home|reset|release|jog|rotate|grip|estop|cam|top|yaw_deg|arm|outlet|left|right|u\b|v\b"
    r"|本件已结束|只读|已发指令|终态回执|扫码原文与结束记录|本件结束|已选点|执行中|作废|失败|完成|拒收"
    r"|code|list item|pop up|check box|generic|navigation|banner|main|region|figure|definition|term|toolbar"
    r"|SkyArm|HTML|Text|content|container|standard|window|scroll|area|Secondary|Actions|up|down|text|static|group"
    r"|heading|level|button|disabled|enabled|radio|selected|checked|image|popup|menu|table|row|column|cell|list"
    r"|item|label|value|description|link|control|unverified|skydive|script|human|ms|mm|kPa|N|s\b|SA\d+|LEGACY-\d+"
    r"|scan_bottom|scan_side|ok|none|unknown|conflict|damaged|multiple|ambiguous|[A-DQXYZ]"
    r"|合成分拣台|仿真时钟|当前件|等待来件|待命|本件用时|皮带|滞后峰值|来源|第|件|连接中|已连接|运行|减速|停止|无报警"
    r"|急停中|掉件|真空不足|顶视主相机|点击画面选取吸取点|未选点|换抓请选中心下方约|像素|偏航|顶视相机画面|视角"
    r"|工位近景|全景|左腕|右腕|所选视角画面|传感器|接近|真空|夹爪开口|夹力|两臂|一段|二段|止挡|有件|空闲|空|左臂|右臂"
    r"|左|右|运动|扫码原文|本件尚无扫码帧|本件|未读出|公开路由表|单号|出口|指令状态|忙|排队|启动进料|吸盘|吸取偏航"
    r"|在选点吸取|释放真空|转|归位|扫码位|底扫读底面|侧扫读朝向它的侧面|扫码|底扫相机|侧扫相机|夹爪|交接|夹紧|张开"
    r"|翻面并交回|放到|放件手臂|隔离|微动手臂|微动|完成本件|复位|急停|后|[\s0-9.,:()（）·：°+%#、/|_−{}\"-]+"
)


REPLY = r"([a-f0-9]{8}) (SA[0-9]{8}) ([ABCDQ])"


def station_view(rows, commitment):
    if not commitment:
        return (*station_state(rows), None)
    closed = any("本件已结束" in row and "只读" in row for row in rows)
    clean = []
    reply = None
    for row in rows:
        heading = re.fullmatch("heading 本地答复 " + REPLY, row)
        if closed and re.fullmatch(
            r"(?:container, Text: |text )?本地答复内容 确认本地答复 "
            r"短码、单号、出口用单个空格分隔。仅在此窗口显示一次。",
            row,
        ):
            continue
        field = re.fullmatch(
            r"text (?:field|entry area) \(settable\) 本地答复内容(?:(?:, Value: | )" + REPLY + r")?", row
        )
        if (
            heading
            or field
            or row
            in (
                "button 确认本地答复",
                "text 本地答复内容",
                "text 短码、单号、出口用单个空格分隔。仅在此窗口显示一次",
                "text 短码、单号、出口用单个空格分隔。仅在此窗口显示一次。",
            )
        ):
            require(closed, "reply before closure")
            match = heading or field
            if match and match[1]:
                require(sha(match[1].encode()) == commitment, "wrong reply nonce")
                if heading:
                    require(reply is None, "duplicate local reply")
                    reply = {"nonce_sha256": commitment, "code": match[2], "outlet": match[3]}
        else:
            clean.append(row)
    challenge, receipts = station_state(clean)
    if reply:
        require(any(x[2:] == ("item_done", "done") for x in receipts), "reply without final receipt")
    return challenge, receipts, reply


def station_state(rows):
    codes = set()
    receipts = set()
    require("HTML content " + TITLE in rows, "missing synthetic page")
    for row in rows:
        for match in re.finditer(r"挑战码 ([a-f0-9]{32})\b", row):
            codes.add(match[1])
        for match in RECEIPT.finditer(row):
            receipts.add((int(match[1]), *match.groups()[1:]))
        plain = RECEIPT.sub("", re.sub(r"挑战码 [a-f0-9]{32}\b", "", row))
        plain = re.sub(r"#\d+ [a-f0-9]{8} (?=[a-z_]+ \{)", "", plain)
        require(not VOCAB.sub("", plain), "unknown station content")
    require(len(codes) == 1, "missing or ambiguous challenge")
    return codes.pop(), sorted(receipts)


def image_data(result):
    shot = result["screenshot"]
    if shot.get("path"):
        path = Path(shot["path"])
        if str(path).startswith("/var/folders/"):
            path = Path("/private") / path.relative_to("/")
        base = Path(tempfile.gettempdir()).resolve() / "orca-computer-use"
        require(
            re.fullmatch(r"/private/var/folders/[a-z0-9_]+/[a-zA-Z0-9_]+/T/orca-computer-use", str(base))
            and path.parent == base
            and path.resolve(strict=True) == path
            and re.fullmatch(r"[0-9a-f]{8}(?:-[0-9a-f]{4}){3}-[0-9a-f]{12}-screenshot\.(png|jpe?g)", path.name),
            "unexpected screenshot location",
        )
        fd = os.open(path, os.O_RDONLY | os.O_NOFOLLOW | os.O_NONBLOCK)
        with os.fdopen(fd, "rb") as stream:
            st = os.fstat(fd)
            require(
                st.st_uid == os.getuid()
                and stat.S_ISREG(st.st_mode)
                and st.st_nlink == 1
                and st.st_size <= MAX_BYTES
                and abs(time.time() - st.st_mtime) < 10,
                "bad screenshot file",
            )
            raw = stream.read(MAX_BYTES + 1)
    else:
        raw = base64.b64decode(shot["data"], validate=True)
    require(len(raw) <= MAX_BYTES and raw.startswith(b"\xff\xd8\xff") and raw.endswith(b"\xff\xd9"), "bad JPEG")
    return raw


def write_new(path, data):
    fd = os.open(path, os.O_WRONLY | os.O_CREAT | os.O_EXCL | os.O_NOFOLLOW, 0o600)
    with os.fdopen(fd, "wb") as stream:
        stream.write(data)


def collect(a, fetch=read, clock=time.monotonic, wait=time.sleep):
    a.stage = "setup"
    a.failure_path = None
    try:
        return observe(a, fetch, clock, wait)
    except (ValueError, TypeError, KeyError, AttributeError, OSError, subprocess.TimeoutExpired) as exc:
        code = str(exc).replace(" ", "_") if isinstance(exc, Rejected) else type(exc).__name__
        if a.failure_path:
            error = {"utc": utc(), "stage": a.stage, "reason": code}
            write_new(a.failure_path, json.dumps(error).encode())
        raise


def observe(a, fetch, clock, wait):
    out = a.out.absolute()
    require(
        (out.is_relative_to(ROOT / "evaluation/out") or out.is_relative_to(ROOT / "runner/out"))
        and out.suffix == ".json"
        and out.parent.is_dir()
        and out.resolve() == out
        and not out.exists()
        and not out.is_symlink(),
        "need a new JSON in an existing real directory",
    )
    folder = out.with_suffix(".images")
    folder.mkdir(mode=0o700)
    a.failure_path = folder / "stopped.json"
    deadline = clock() + a.seconds
    events = []
    prior = None
    launcher_id = None
    challenge = None
    history = {}
    typed = False
    started = utc()

    def sample(browser, pixels):
        nonlocal launcher_id
        a.stage = ("station" if browser else "launcher") + ("_image" if pixels else "_ax")
        remain = deadline - clock()
        require(remain > 0, "deadline reached")
        result = fetch(command(a, browser, pixels), min(4, remain))
        body, wid = lines(result, a, browser)
        if pixels:
            require(wid is not None and int(wid) > 0, "no single-window image metadata")
        if not browser and wid is not None:
            if launcher_id is None:
                launcher_id = int(wid)
            require(launcher_id == int(wid), "Launcher window changed")
        return (station_view(body, a.reply_sha256) if browser else launcher_state(body, a.prompt_sha256)), result

    while deadline - clock() > 1 and len(events) < MAX_PAIRS:
        tick = clock()
        (code, receipts, reply), _ = sample(True, False)
        (state, has_input), _ = sample(False, False)
        a.stage = "event"
        require(challenge in (None, code), "challenge changed")
        challenge = code
        if prior != (state, has_input, receipts, reply):
            event = {"utc": utc(), "launcher": state, "input_visible": has_input, "receipts": receipts}
            if reply:
                require(typed and any(x["launcher"] == "working" for x in events), "reply without working history")
                event["local_reply"] = reply
            shots = []
            for browser, expected in [(True, (code, receipts, reply)), (False, (state, has_input))]:
                observed, result = sample(browser, True)
                require(observed == expected, "state changed during capture")
                shots.append(image_data(result))
            a.stage = "save"
            for side, raw in zip(("station", "launcher"), shots, strict=True):
                path = folder / f"{len(events):02d}-{side}.jpg"
                write_new(path, raw)
                event[side + "_image"] = {"path": str(path.relative_to(out.parent)), "sha256": sha(raw)}
            for receipt in receipts:
                require(history.setdefault(receipt[0], receipt) == receipt, "conflicting receipts")
            require(len({x[1] for x in history.values()}) == len(history), "receipt ID suffix collision")
            events.append(event)
            if has_input and not typed:
                print("Matched Instructions saved.", flush=True)
            typed |= has_input
            prior = state, has_input, receipts, reply
            if (not a.reply_sha256 or reply) and sum(
                x[2:] == ("item_done", "done") for x in history.values()
            ) >= a.items:
                break
        wait(max(0, min(deadline - clock(), tick + 1 - clock())))
    a.stage = "finish"
    require(events, "no events")
    if a.reply_sha256:
        require(events[-1].get("local_reply"), "missing local reply")
    record = {
        "format": "skyarm-window-evidence-v1",
        "start_utc": started,
        "end_utc": utc(),
        "browser_pid": a.browser_pid,
        "window_id": a.window_id,
        "launcher_pid": a.launcher_pid,
        "launcher_window_id": launcher_id,
        "bundle": a.bundle,
        "title": a.title,
        "challenge": challenge,
        "input_sha256": a.prompt_sha256 if typed else None,
        "final_text": None,
        "receipts": sorted(history.values()),
        "events": events,
    }
    write_new(out, (json.dumps(record, indent=1, ensure_ascii=False) + "\n").encode())
    return record


if __name__ == "__main__":
    try:
        collect(options())
    except (ValueError, TypeError, KeyError, AttributeError, OSError, subprocess.TimeoutExpired):
        raise SystemExit("Capture stopped. No complete evidence record.") from None
