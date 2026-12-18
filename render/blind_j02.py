"""J02 round-one blind set (28 Skydive trials): offline replay preview from the sealed archives. sim/.venv, python -I.

  plan          facts from each archive, cross-checked with runner/BLIND_J02.md, into render/out/blind_j02/plan.json
  rgb           composed 1920x1080 RGB24 ticks at 24 fps to stdout (render/out/blind_j02_item_NN must exist)
  sheet PNG     28-cell overview
  verify        compare a decoded RGB24 stream on stdin with the composed frames

Facts on the overlay come from the archives (report, events, native clicks, landing grade). Only the Skydive time
comes from BLIND_J02.md: the archive does not hold the moment Skydive got the instruction.
"""

import ast
import functools
import hashlib
import io
import json
import re
import subprocess
import sys
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFont

sys.path.insert(0, str(Path(__file__).resolve().parent))
import nero_raw as nr  # noqa: E402

ROOT = nr.ROOT
OUT = ROOT / "render/out/blind_j02"
MD = ROOT / "runner/BLIND_J02.md"
SIZE = (1920, 1080)
FONT = Path("/System/Library/Fonts/Hiragino Sans GB.ttc")
FONT_HASH = "ca1e9bf621f13ddc4800bfb74d0124571dfc25a1678a28d6e7dbcf39fad2504a"  # as render/j02_film.py
FPS = 24
HOLD = 3  # each Blender frame stays three ticks: 8 rendered frames per second
FRAMES = {"done": 52, "failed": 64}
CARD = 96
VIEW = ((0.30, 0.0, 0.34), (1.0, -0.42, 0.62), 2.8)
SCALE = 0.8  # Blender renders 1600x900 at 80 %
IMAGE_AT = (0, 84)
NOTICE = "离线回放：按真实 Skydive 试次封存轨迹渲染，不是 Skydive 屏幕录像"
PHASES = dict(
    feed="进料",
    wait="等待 Skydive 选点、核对、选道",
    check="复拍核对",
    index="横架对位",
    lock="锁定",
    approach="接近",
    near="贴近",
    close="夹取",
    raise_="提起",
    hold="稳持",
    transfer="跨带",
    lower="下放",
    release="释放",
    settle="静置",
    leave="离开",
    retreat="回退",
    convey="输送",
    stop="停带",
)
COLORS = dict(bg=(13, 18, 24), ink=(235, 238, 242), dim=(150, 160, 172), ok=(96, 200, 140), bad=(240, 96, 84))
COLORS.update(accent=(255, 196, 64), card=(22, 30, 40))


def md_rows():
    rows = []
    for line in MD.read_text(encoding="utf-8").splitlines():
        cells = [c.strip() for c in line.strip().strip("|").split("|")]
        if len(cells) == 9 and cells[0].isdecimal():
            n, fixture, expected, archive, secs, reads, req, actual, result = cells
            rows.append(
                dict(
                    item=int(n),
                    fixture=int(fixture),
                    expected=expected,
                    archive=archive,
                    seconds=int(secs.removesuffix(" s")),
                    reads=[] if reads == "无" else reads.split("、"),
                    requested=None if req == "无" else req,
                    actual=None if actual == "无" else actual,
                    result=result,
                )
            )
    nr.check([r["item"] for r in rows] == list(range(1, 29)), "28 result rows")
    return rows


def constant(file, name):
    """A literal table exactly as the trial ran it, read from the archived source without importing it."""
    tree = ast.parse(file.read_text())
    (node,) = [n for n in tree.body if isinstance(n, ast.Assign) and getattr(n.targets[0], "id", "") == name]
    return ast.literal_eval(node.value)


def routes(snapshot):
    table = {}
    for line in (snapshot / "evaluation/nero_routes.txt").read_text(encoding="utf-8").splitlines():
        if re.fullmatch(r"SA\d{8} [ABCD]", line):
            code, lane = line.split()
            table[code] = lane
    return table


def papers(snapshot, registration, fixture, m):
    """Paper corners in the parcel frame, as sim/nero_printed_trial.build placed them, checked against the model."""
    _, face, prints = fixture
    files = registration["files"]
    for name in ("perception/labels.py", "sim/nero_printed_trial.py"):
        nr.check(hashlib.sha256((snapshot / name).read_bytes()).hexdigest() == files[name], name)
    u, v = (np.array(a, float) for a in constant(snapshot / "perception/labels.py", "FACES")[face])
    n = np.cross(u, v)
    out = []
    for i, index in enumerate(prints):
        corners = n * (0.035 + 0.0001) + 0.035 * np.array([-u + v, u + v, u - v, -u - v])
        corners *= (55 if len(prints) == 1 else 28) / 70
        if len(prints) == 2:
            corners += (2 * i - 1) * 0.0145 * u
        corners[:, "xyz".index(face[1])] = 0.0301 if face[0] == "+" else -0.0301
        g = 15 + i
        nr.check(m["geom_bodyid"][g] == 2 and np.allclose(corners.mean(0), m["geom_pos"][g], atol=1e-9), "paper")
        name = f"perception/prints/{index}.png"
        image = snapshot / name
        nr.read(image, files[name])
        out.append(dict(image=str(image.relative_to(ROOT)), sha256=files[name], vertices=corners.tolist(), index=index))
    return out


def label_codes(paper):
    import zxingcpp

    texts = []
    for p in paper:
        with Image.open(ROOT / p["image"]) as im:
            texts += [r.text for r in zxingcpp.read_barcodes(im)]
    return texts


def landing(run, expected):
    raw = subprocess.run(
        [sys.executable, "-I", str(ROOT / "evaluation/j02_landing.py"), str(run), expected],
        check=True,
        capture_output=True,
    ).stdout
    return json.loads(raw)


def item_facts(row):
    run = ROOT / "runner/out" / f"j02-panel-interact-{row['archive']}"
    result = json.loads((run / "result.json").read_text())
    (trial,) = sorted((run / "snapshot/sim/out/nero_operator").glob("*/trial"))
    rel = trial.relative_to(ROOT)
    pin = result["evidence"][str((trial / "report.json").relative_to(run))]
    report = json.loads(nr.read(trial / "report.json", pin))
    sealed = result["evidence"][str((trial / "events.json").relative_to(run))]
    events = json.loads(nr.read(trial / "events.json", sealed))
    native = json.loads(nr.read(run / "native.json", result["evidence"]["native.json"]))
    prereg = json.loads(nr.read(run / "preregistration.json", result["evidence"]["preregistration.json"]))
    registration = json.loads((run / "registration.json").read_text())
    snapshot = run / "snapshot"
    fixture = prereg["fixture"]
    m = dict(np.load(io.BytesIO(nr.read(trial / "model.npz", report["sha256"]["model.npz"])), allow_pickle=False))
    paper = papers(snapshot, registration, constant(snapshot / "sim/nero_printed_trial.py", "FIXTURES")[fixture], m)
    codes = label_codes(paper)
    table = routes(snapshot)
    derived = table[codes[0]] if len(codes) == 1 and codes[0] in table else "Q"
    grade = landing(run, row["expected"])

    states = [(e["ns"], e["step"]) for e in events if "ns" in e]
    ns, st = np.array(states, float).T

    def step_of(t):
        return int(round(np.interp(t, ns, st)))

    publish = next(e for e in events if e["kind"] == "publish")
    commands = [e for e in events if e["kind"] == "command"]
    shots = [e for e in events if e["kind"] == "publish"]
    reads = sorted({c["text"] for e in shots for c in (e.get("narrow") or {}).get("codes", [])})
    timeline = [(publish["step"], "首拍发布（广角 + 窄镜）", "ink")]
    accepted = set()
    names = dict(select="选点受理", confirm="核对受理", route="选道", execute="执行受理")
    for c in commands:
        cmd = c["command"]
        text = names[cmd["action"]] + (f" {cmd['lane']}" if cmd["action"] == "route" else "")
        if cmd["action"] == "select":
            text += f" ({cmd['point'][0]}, {cmd['point'][1]})"
        timeline.append((c["step"], text, "ink"))
        match = [k for k in native["clicks"] if 0 <= c["received_ns"] - k["ns"] < 2e8]
        nr.check(len(match) == 1, "native click for command")
        accepted.add(match[0]["seq"])
    # The first native click is the Launcher focus click, before any page frame exists.
    swallowed = [k for k in native["clicks"][1:] if k["seq"] not in accepted]
    for i, k in enumerate(swallowed):
        first = i == 0 and not any(c["command"]["action"] == "select" for c in commands)
        timeline.append((step_of(k["ns"]), "选点被拒（页面未受理）" if first else "点击被吞（按钮禁用）", "bad"))
    for e in events:
        if e["kind"] in ("recheck",) and e.get("accepted"):
            timeline.append((e["step"], "复拍复核通过", "ink"))
        if e["kind"] == "terminal":
            terminal = e
    reason = terminal["reason"]
    if reason == "completed":
        timeline.append((terminal["step"], "工位终态：完成", "ink"))
    else:
        timeline.append(
            (terminal["step"], f"{ {'intent_expired': '意向过期'}.get(reason, '终态') }，包裹未分流", "bad")
        )
    timeline.sort(key=lambda x: x[0])
    select = next((c for c in commands if c["command"]["action"] == "select"), None)
    estimate = None
    if select is None and swallowed:
        first = swallowed[0]
        estimate = dict(
            native=first["target"], step=step_of(first["ns"]), after_publish_s=(first["ns"] - publish["ns"]) / 1e9
        )
    actual = grade["actual"]
    expected = row["expected"]
    if actual is None:
        verdict = f"失败（{reason}）"
    elif actual != expected:
        verdict = "误投"
    else:
        verdict = "正确隔离" if expected == "Q" else "正确"
    steps = report["steps"]
    n = FRAMES["done" if report["terminal"]["status"] == "done" else "failed"]
    phases = {("raise_" if k == "raise" else k): v for k, v in report["phases"].items()}
    return dict(
        item=row["item"],
        archive=row["archive"],
        run=str(run.relative_to(ROOT)),
        trial=str(rel),
        report_sha256=pin,
        fixture=fixture,
        expected_md=expected,
        expected_label=derived,
        label_codes=codes,
        papers=paper,
        point=select["command"]["point"] if select else None,
        rect=select["click"]["rect"] if select else None,
        client=select["click"]["client"] if select else None,
        native_select=next((k["target"] for k in native["clicks"] if select and k["seq"] in accepted), None),
        rejected_click=estimate,
        lane=report["command"]["lane"] if report["command"] else None,
        reads=reads,
        actual=actual,
        moved_mm=grade["moved_mm"],
        final_m=grade["final_m"],
        verdict=verdict,
        swallowed=len(swallowed),
        terminal=report["terminal"],
        arm_arm=grade["arm_arm_contact_steps"],
        arm_structure=grade["arm_structure_contact_steps"],
        steps_total=steps,
        steps=[round(j * (steps - 1) / (n - 1)) for j in range(n)],
        phases=phases,
        timeline=timeline,
        seconds=row["seconds"],
        md=row,
    )


def mismatches(f):
    row = f["md"]
    bad = []
    if f["fixture"] != row["fixture"]:
        bad.append(f"工装 档案 {f['fixture']} / md {row['fixture']}")
    if f["expected_label"] != row["expected"]:
        bad.append(f"期望 面单查表 {f['expected_label']} / md {row['expected']}")
    if f["reads"] != sorted(row["reads"]):
        bad.append(f"读数 档案 {f['reads']} / md {row['reads']}")
    if f["lane"] != row["requested"]:
        bad.append(f"请求 档案 {f['lane']} / md {row['requested']}")
    if f["actual"] != row["actual"]:
        bad.append(f"实到 档案 {f['actual']} / md {row['actual']}")
    head = row["result"].split("，")[0].split("：")[0]
    want = "失败" if f["actual"] is None else f["verdict"]
    if head != want or (f["actual"] is None and f["terminal"]["reason"] not in row["result"]):
        bad.append(f"结果 档案 {f['verdict']} / md {row['result']}")
    if ("重点" in row["result"]) != (f["swallowed"] > 0 and f["actual"] is not None):
        bad.append(f"重点 档案未受理点击 {f['swallowed']} / md {row['result']}")
    if f["arm_arm"] or f["arm_structure"]:
        bad.append("臂接触非零")
    return bad


def plan():
    rows = md_rows()
    items = [item_facts(r) for r in rows]
    # Panel click to image pixel: the page's own client offset, then the image rect of the same layout.
    good = [f for f in items if f["native_select"]]
    offset = np.median([np.subtract(f["client"], f["native_select"]) for f in good], axis=0)
    for f in items:
        f["mismatches"] = mismatches(f)
        if f["rejected_click"]:
            ref = good[0]
            x, y, w, h = ref["rect"]
            cx, cy = np.add(f["rejected_click"]["native"], offset)
            f["rejected_click"]["image"] = [round((cx - x) / w * 1280), round((cy - y) / h * 800)]
    data = dict(view=VIEW, items=items, client_offset=offset.tolist())
    OUT.mkdir(parents=True, exist_ok=True)
    (OUT / "plan.json").write_text(json.dumps(data, ensure_ascii=False, indent=1))
    for f in items:
        print(f["item"], f["fixture"], f["expected_label"], f["lane"], f["actual"], f["verdict"], f["mismatches"])


def load_plan():
    return json.loads((OUT / "plan.json").read_text())


@functools.cache
def font(size):
    return ImageFont.truetype(io.BytesIO(nr.read(FONT, FONT_HASH)), size)


def text(draw, xy, s, size, color="ink", anchor="la"):
    draw.text(xy, s, font=font(size), fill=COLORS[color], anchor=anchor)


def thumb(f):
    """The wide frame Skydive clicked on, with its point. Item 20 shows the estimated, rejected point."""
    trial = ROOT / f["trial"]
    report = json.loads(nr.read(trial / "report.json", f["report_sha256"]))
    with np.load(io.BytesIO(nr.read(trial / "frame1.npz", report["sha256"]["frame1.npz"])), allow_pickle=False) as z:
        nr.check(int(z["shot"]) == 1 and z["rgb"].shape == (800, 1280, 3), "wide frame")
        pic = Image.fromarray(z["rgb"])
    s = 0.375
    pic = pic.resize((480, 300), Image.Resampling.LANCZOS)
    d = ImageDraw.Draw(pic)
    point, color = (f["point"], "accent") if f["point"] else (f["rejected_click"]["image"], "bad")
    x, y = point[0] * s, point[1] * s
    for r, w, c in ((13, 5, "bg"), (12, 2, color)):
        d.ellipse((x - r, y - r, x + r, y + r), outline=COLORS[c], width=w)
    d.line((x - 20, y, x - 8, y), fill=COLORS[color], width=2)
    d.line((x + 8, y, x + 20, y), fill=COLORS[color], width=2)
    d.line((x, y - 20, x, y - 8), fill=COLORS[color], width=2)
    d.line((x, y + 8, x, y + 20), fill=COLORS[color], width=2)
    return pic


def lanes_px(rack_y):
    target, basis = nr.sensor(VIEW)
    out = {}
    for lane, y in zip("ABCDQ", (-1.2, -0.6, 0.0, 0.6, 1.2), strict=True):
        px, py = (np.array([0.35, rack_y + y, 0.0]) - target) @ basis * SCALE + np.array([800, 450]) * SCALE
        if 0 <= px < 1280 and 0 <= py < 720:
            out[lane] = (px + IMAGE_AT[0], py + IMAGE_AT[1])
    return out


def phase_at(f, k):
    for name, (a, b) in f["phases"].items():
        if a <= k < b:
            return PHASES[name]
    return "等待 Skydive（未受理）" if f["actual"] is None else PHASES["stop"]


def panel(f, k, render, rack_y, side):
    c = Image.new("RGB", SIZE, COLORS["bg"])
    c.paste(render, IMAGE_AT)
    d = ImageDraw.Draw(c)
    speed = f["steps_total"] * 0.002 / (len(f["steps"]) * HOLD / FPS)
    text(d, (24, 22), f"件 {f['item']:02d} / 28   ·   工装 {f['fixture']}   ·   档案 …{f['archive'][:8]}", 30)
    text(d, (1896, 26), f"离线回放 ×{speed:.1f}", 26, "accent", "ra")
    for lane, (x, y) in lanes_px(rack_y).items():
        d.ellipse((x - 18, y - 18, x + 18, y + 18), fill=COLORS["bg"])
        text(d, (x, y), lane, 24, "accent" if lane == f["lane"] else "ink", "mm")
    c.paste(side, (1300, 84))
    t = k * 0.002
    text(d, (24, 816), f"仿真 {t:6.2f} s / {f['steps_total'] * 0.002:.2f} s   ·   步 {k}   ·   {phase_at(f, k)}", 28)
    x0, x1, y = 24, 1896, 880
    d.rectangle((x0, y, x1, y + 8), fill=COLORS["card"])
    d.rectangle((x0, y, x0 + (x1 - x0) * k / (f["steps_total"] - 1), y + 8), fill=COLORS["dim"])
    last = k == f["steps"][-1]  # the terminal event is one step past the last traced state
    shown = [e for e in f["timeline"] if e[0] <= k or last][-4:]
    for i, (s, label, color) in enumerate(shown):
        xs = x0 + (x1 - x0) * s / (f["steps_total"] - 1)
        d.line((xs, y - 4, xs, y + 12), fill=COLORS[color], width=3)
        text(d, (24 + 470 * i, 904), f"{s * 0.002:6.2f} s  {label}", 22, color)
    text(d, (24, 1040), NOTICE, 22, "dim")
    text(d, (1896, 1040), "Skydive 用时取自 BLIND_J02.md，其余取自档案", 22, "dim", "ra")
    return c


def sidebar(f):
    s = Image.new("RGB", (600, 716), COLORS["card"])
    d = ImageDraw.Draw(s)
    y = 18

    def row(key, value, color="ink", size=30):
        nonlocal y
        text(d, (20, y + 4), key, 22, "dim")
        text(d, (190, y), value, size, color)
        y += 46

    row("期望道", f["expected_label"])
    if f["point"]:
        row("Skydive 选点", f"({f['point'][0]}, {f['point'][1]})", "accent")
        row("Skydive 选道", f["lane"], "accent")
    else:
        r = f["rejected_click"]
        row("Skydive 选点", f"约 ({r['image'][0]}, {r['image'][1]}) 被拒", "bad", 28)
        row("Skydive 选道", "无（意向过期）", "bad")
    row("窄镜读数", "、".join(f["reads"]) or "无", size=26 if len(f["reads"]) < 2 else 20)
    row("实到道", f["actual"] or "无（包裹未分流）", "ink" if f["actual"] else "bad")
    ok = f["actual"] == f["expected_label"]
    row("判分", f["verdict"], "ok" if ok else "bad")
    row("Skydive 用时", f"{f['seconds']} s")
    if f["swallowed"] and f["actual"]:
        text(d, (20, y), f"执行键点击被吞 {f['swallowed']} 次，重点后受理", 22, "dim")
    y += 30
    s.paste(thumb(f), (60, y))
    note = "Skydive 选点（广角首拍）"
    if not f["point"]:
        note = f"估算点位：首拍发布后 {f['rejected_click']['after_publish_s']:.2f} s 点图，页面未受理"
    text(d, (300, y + 306), note, 20, "dim" if f["point"] else "bad", "ma")
    return s


def frames_of(f):
    folder = OUT.parent / f"blind_j02_item_{f['item']:02d}"
    log = json.loads((folder / "index.json").read_text())
    nr.check(log["report"] == f["report_sha256"] and [r["step"] for r in log["images"]] == f["steps"], "render index")
    side = sidebar(f)
    for r in log["images"]:
        nr.check(r["world_error_m"] < 2e-6, "world error")
        raw = nr.read(folder / f"{r['step']:06d}.png", r["sha256"])
        with Image.open(io.BytesIO(raw)) as im:
            nr.check(im.size == (1280, 720), "render size")
            yield panel(f, r["step"], im.convert("RGB"), r["rack_y"], side)


def card(lines):
    c = Image.new("RGB", SIZE, COLORS["bg"])
    d = ImageDraw.Draw(c)
    y = 300
    for s, size, color in lines:
        text(d, (960, y), s, size, color, "ma")
        y += size + 34
    return c


def title():
    return card(
        [
            ("J02 第一轮未见面单盲集 · 28 件 Skydive 试次", 56, "ink"),
            (NOTICE, 34, "accent"),
            ("轨迹、回执、窄镜读数与面单取自 runner/out/j02-panel-interact-* 封存档案", 26, "dim"),
            ("未重新仿真，未改结果", 26, "dim"),
            ("按件序 1–28 拼接，每件加速播放；Skydive 用时取自 runner/BLIND_J02.md", 26, "dim"),
        ]
    )


def ending(items):
    normal = [f for f in items if f["expected_label"] != "Q"]
    odd = [f for f in items if f["expected_label"] == "Q"]
    good = sum(f["actual"] == f["expected_label"] for f in normal)
    iso = sum(f["actual"] == "Q" for f in odd)
    wrong = sum(f["actual"] not in (None, f["expected_label"]) for f in items)
    return card(
        [
            (f"正常件 {good}/{len(normal)} 正确 · 异常件 {iso}/{len(odd)} 隔离 · 误投 {wrong}", 48, "ink"),
            *[
                (f"失败：件 {f['item']}（工装 {f['fixture']}，期望 {f['expected_label']}）{f['verdict']}", 30, "bad")
                for f in items
                if f["actual"] != f["expected_label"]
            ],
            (f"Skydive 用时合计 {sum(f['seconds'] for f in items)} s（BLIND_J02.md）", 26, "dim"),
            (NOTICE, 34, "accent"),
        ]
    )


def ticks():
    p = load_plan()
    yield title(), CARD
    for f in p["items"]:
        for pic in frames_of(f):
            yield pic, HOLD
    yield ending(p["items"]), CARD


def rgb():
    for pic, n in ticks():
        raw = pic.tobytes()
        for _ in range(n):
            sys.stdout.buffer.write(raw)


def verify():
    """Decoded stream against the composed frames, 384x216 grey mean absolute difference below 3."""
    n = SIZE[0] * SIZE[1] * 3
    worst = 0.0
    count = 0
    for pic, hold in ticks():
        want = np.asarray(pic.convert("L").resize((384, 216)), dtype=np.int16)
        for _ in range(hold):
            raw = sys.stdin.buffer.read(n)
            nr.check(len(raw) == n, "short decode")
            got = np.asarray(Image.frombytes("RGB", SIZE, raw).convert("L").resize((384, 216)), dtype=np.int16)
            delta = float(np.abs(got - want).mean())
            nr.check(delta < 3, f"decoded mismatch at tick {count}: {delta}")
            worst = max(worst, delta)
            count += 1
    nr.check(not sys.stdin.buffer.read(1), "extra decoded bytes")
    print(json.dumps(dict(ticks=count, worst_mad=worst)))


def sheet(path):
    p = load_plan()
    cells = []
    for f in p["items"]:
        folder = OUT.parent / f"blind_j02_item_{f['item']:02d}"
        # Last rendered frame: where the parcel ended up.
        k = f["steps"][-1]
        with Image.open(folder / f"{k:06d}.png") as im:
            pic = im.convert("RGB").resize((448, 252), Image.Resampling.LANCZOS)
        cell = Image.new("RGB", (448, 330), COLORS["card"])
        cell.paste(pic, (0, 0))
        d = ImageDraw.Draw(cell)
        ok = f["actual"] == f["expected_label"]
        pick = f["lane"] or "无"
        text(d, (10, 258), f"件 {f['item']:02d} · 工装 {f['fixture']} · 期望 {f['expected_label']}", 22)
        verdict = f["verdict"] if f["actual"] else "失败"
        line = f"选道 {pick} · 实到 {f['actual'] or '无'} · {verdict} · {f['seconds']} s"
        text(d, (10, 292), line, 20, "ok" if ok else "bad")
        cells.append(cell)
    cols, rows = 7, 4
    out = Image.new("RGB", (cols * 456 + 8, rows * 338 + 8 + 70), COLORS["bg"])
    d = ImageDraw.Draw(out)
    text(d, (14, 18), "J02 第一轮盲集 28 件 · 末帧总览 · " + NOTICE, 28)
    for i, cell in enumerate(cells):
        out.paste(cell, (8 + (i % cols) * 456, 78 + (i // cols) * 338))
    out.save(path)


if __name__ == "__main__":
    mode, args = sys.argv[1], sys.argv[2:]
    {"plan": plan, "rgb": rgb, "verify": verify, "sheet": sheet}[mode](*args)
