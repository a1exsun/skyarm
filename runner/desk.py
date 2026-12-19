"""J02 operator desk: the panel Skydive clicks, one simulated parcel at a time, live to the owner's viewer.

  sim/.venv/bin/python -m runner.desk [--items N] [--seed S] [--port 8790]

Serves the panel on http://127.0.0.1:PORT/ (loopback only) and streams the station to sim/live.py's port. Each item
is a fresh station with one mixed parcel upstream on the feed belt. The item ends once the feed belt has been
empty and both arms idle for 60 s, or after 15 minutes; its trace is sealed under runner/out/desk/ and graded by
evaluation/j02_landing.py against the lane the public rules give for its label. Nothing here moves an arm except a
panel command.
"""

import hashlib
import io
import json
import queue
import subprocess
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import mujoco
import numpy as np
from PIL import Image, ImageDraw, ImageFont

from perception import top_read
from sim import feed_transfer_trial, live
from sim import nero_desk as desk
from sim import nero_mixed as mixed

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "runner/out/desk"
PAGES = {"/": ("desk.html", "text/html"), "/desk.js": ("desk.js", "text/javascript")}
# label: a zoom over the parcel; the wrist cameras ride on each gripper and look along its fingers
VIEWS = {
    "overview": ("feed_top", 1280, 800),
    "label": (None, 640, 400),
    "left_wrist": ("left_wrist", 640, 400),
    "right_wrist": ("right_wrist", 640, 400),
}
RENDER = 0.5  # s between camera updates
IDLE = 60.0  # s of empty belt and idle arms that end an item: Skydive may still be pushing a parcel between lanes
CAP = 900.0  # s, longest item, on the simulation clock or the wall clock, whichever runs ahead: a soft bag
# simulates at about a fifth of real time
FOCAL = top_read.FOCAL["feed_top"]


def lanes():
    """Each lane's receiver as world x and y ranges in mm."""
    x, hx = mixed.DESK_X, mixed.DESK_LONG
    return {
        lane: dict(
            x=[round(1000 * (x - hx)), round(1000 * (x + hx))], y=[round(1000 * (y - hy)), round(1000 * (y + hy))]
        )
        for lane, (y, hy) in mixed.DESK_LANES.items()
    }


def expected(code):
    """The lane the desk rules give this label: A or B by the table; blank or unlisted is Q. A repeat of an earlier
    code keeps its table lane (2026-12-19 coordinator, stage 1). For grading only, after the item."""
    table = dict(row.split() for row in mixed.DESK_TABLE.read_text().splitlines() if row.startswith("SA"))
    return table.get(code, "Q")


def back_project(depth, u, v):
    """World point on the surface seen at overview pixel (u, v)."""
    d = float(depth[v, u])
    return np.array([(u - 639.5) * d / FOCAL, (399.5 - v) * d / FOCAL, 1.4 - d])


class Item:
    """One parcel at the desk: the simulation thread owns the physics, the others read copies under the lock."""

    def __init__(self, seed, pub):
        self.desk = desk.Desk(seed)
        self.pub = pub
        self.lock = threading.Lock()
        self.ops = queue.Queue()
        self.pose = self.desk.data.qpos.copy()
        self.views, self.depths, self.shot = {}, {}, 0
        self.state = {}
        self.done = threading.Event()
        shown = self.desk.item | dict(code="SA00000000" if self.desk.item["code"] else None)
        pub.start("desk", shown, self.desk.model.nq)

    def run(self):
        """1x clock. Commands land between steps; frames go to the viewer every 16 steps."""
        d = self.desk
        start = time.monotonic()
        quiet = 0.0
        k = 0
        while not self.done.is_set():
            while not self.ops.empty():
                op, value = self.ops.get()
                d.command(op, value)
            d.step()
            k += 1
            if k % live.EVERY == 0:
                self.pub.frame(d.data, dict(panel="desk", arm=d.arm, belt="run" if d.speed else "stop", last=d.message))
                with self.lock:
                    self.pose = d.data.qpos.copy()
                    self.state = self.read()
            if k % 50 == 0:
                busy = d.speed or any(d.motion.values()) or (feed_transfer_trial.sample(d.model, d.data) >= 0).any()
                quiet = 0.0 if busy else quiet + 0.1
                if quiet >= IDLE or max(d.data.time, time.monotonic() - start) >= CAP:
                    self.done.set()
            time.sleep(max(0.0, start + d.data.time - time.monotonic()))

    def read(self):
        d = self.desk
        arms = {}
        for s in desk.SIDES:
            tip, yaw, tilt = d.tool(s)
            gap, press = d.gripper(s)
            arms[s] = dict(
                tool_mm=[round(1000 * v) for v in tip], yaw_deg=round(yaw), tilt_deg=round(tilt), gap_mm=round(gap),
                finger_n=[round(f, 1) for f in press], moving=d.motion[s] is not None,
            )  # fmt: skip
        return dict(
            arm=d.arm, arms=arms, belt="run" if d.speed else "stop", message=d.message, history=d.history[-6:],
            t=round(d.data.time, 1), commands=d.commands,
        )  # fmt: skip

    def render(self):
        """Camera thread: its own data and renderer, posed from the latest copy, never stepped."""
        m = self.desk.model
        data = mujoco.MjData(m)
        cams = {}
        while not self.done.is_set():
            with self.lock:
                data.qpos[:] = self.pose  # policy: allow B2 private -- camera copy, posed and never stepped
            mujoco.mj_forward(m, data)
            views = {}
            depth = None
            for name, (camera, w, h) in VIEWS.items():
                view = cams.setdefault(name, mujoco.Renderer(m, h, w))
                cam = camera or zoom(m, data)
                view.update_scene(data, camera=cam)
                rgb = view.render()
                if name == "overview":
                    rgb = overlay(rgb, tips(m, data), fingers(m, data))
                elif name == "label":
                    rgb = close(rgb, cam, m)
                elif camera:
                    rgb = wrist(rgb, m, data, camera, tips(m, data)[camera.split("_")[0]])
                views[name] = png(rgb)
                if name == "overview":
                    view.enable_depth_rendering()
                    depth = view.render()
                    view.disable_depth_rendering()
            with self.lock:
                self.shot += 1
                self.views, self.depths[self.shot] = views, depth
                self.depths.pop(self.shot - 10, None)  # a click may name any of the last ten overview shots
            time.sleep(RENDER)
        for view in cams.values():
            view.close()

    def click(self, body):
        """One panel command. A point is an overview pixel of a given shot, back-projected here."""
        op, value = body.get("op"), body.get("value")
        if op == "point":
            with self.lock:
                depth = self.depths.get(body.get("shot"))
            u, v = value if isinstance(value, list) and len(value) == 2 else (-1, -1)
            if depth is None or not (isinstance(u, int) and isinstance(v, int) and 0 <= u < 1280 and 0 <= v < 800):
                return "refused: that overview is too old or the pixel is outside it, click again"
            value = back_project(depth, int(u), int(v))
        elif op == "jog" and isinstance(value, list):
            value = tuple(value)
        self.ops.put((op, value))
        return "sent"

    def seal(self):
        folder = OUT / f"{time.strftime('%Y%m%d-%H%M%S')}-seed{self.desk.seed}"
        self.desk.seal(folder)
        # every command outcome in order, for runner/autoloop.py
        (folder / "history.json").write_text(json.dumps(self.desk.history, ensure_ascii=False))
        (folder / "commands.json").write_text(json.dumps(self.desk.log, ensure_ascii=False))
        if isinstance(self.pub, Recorder):
            self.pub.save(folder / "frames.npz")  # exact poses for the viewer's 回放
        want = expected(self.desk.item["code"])
        grade = subprocess.run(
            [sys.executable, "-I", str(ROOT / "evaluation/j02_landing.py"), str(folder), want],
            capture_output=True,
            text=True,
        )
        result = json.loads(grade.stdout) if grade.returncode == 0 else dict(error=grade.stderr[-400:])
        (folder / "grade.json").write_text(json.dumps(result))
        return folder, result


# Each arm's reach at hover height over the overview, filled once by a background solve (same solver as a click).
REACH = {}
GRID = (np.arange(-0.90, 0.901, 0.05), np.arange(-0.55, 0.551, 0.05))  # the overview's footprint at hover height


def footprint(model, data):
    """The parcel's x and y range in world metres: its geoms' boxes, or a bag's nodes."""
    ids = [g for g in range(model.ngeom) if model.body(model.geom_bodyid[g]).name.startswith("feed_000")]
    corners = [data.xpos[b] for b in range(model.nbody) if model.body(b).name.startswith("feed_000_")]
    for g in ids:
        centre, half = model.geom_aabb[g, :3], model.geom_aabb[g, 3:]
        box = centre + half * np.array(np.meshgrid(*[(-1, 1)] * 3)).reshape(3, -1).T
        corners.extend(box @ data.geom_xmat[g].reshape(3, 3).T + data.geom_xpos[g])
    pts = np.array(corners)[:, :2]
    return pts.min(axis=0), pts.max(axis=0)


def zoom(model, data):
    """Top-down close view of the parcel wherever it is: on the belt, held, or being pushed between lanes. Framed
    on its outline, not on what the infeed curtain sees, which an arm reaching over the belt also blocks (5038)."""
    lo, hi = footprint(model, data)
    (x, y), (along, across) = (lo + hi) / 2, hi - lo + 0.08  # a margin
    cam = mujoco.MjvCamera()
    cam.lookat[:] = (x, y, 0.0)
    # close enough that the parcel fills the image along the belt (its long side) or across it (its short side),
    # whichever comes first, so its printed number is as large as the frame allows
    _, w, h = VIEWS["label"]
    half = np.tan(np.radians(model.vis.global_.fovy / 2))
    cam.distance = float(np.clip(max(along * h / w, across) / (2 * half), 0.2, 0.55))
    cam.elevation, cam.azimuth = -90.0, 90.0
    return cam


FONT = ImageFont.load_default(size=36)
SMALL = ImageFont.load_default(size=24)
COLOURS = {"left": (90, 200, 255, 150), "right": (255, 170, 60, 150), "lane": (255, 255, 255, 200)}


def reach_cache():
    """Where the reach grid is kept, keyed by the grid and the station and solver sources."""
    key = hashlib.sha256(repr(GRID).encode())
    for name in ("sim/nero_desk.py", "sim/nero_mixed.py", "sim/nero_press.py", "sim/nero.py"):
        key.update((ROOT / name).read_bytes())
    return OUT / f"reach-{key.hexdigest()[:16]}.npz"


def survey(seed):
    """Background: the reach grid of both arms at hover height above the belt top. A solve takes minutes, so it is kept
    on disk; any change to the station or solver solves afresh."""
    cache = reach_cache()
    if cache.exists():
        with np.load(cache, allow_pickle=False) as kept:
            REACH.update({side: kept[side] for side in desk.SIDES})
        return
    d = desk.Desk(seed)
    for side in desk.SIDES:
        REACH[side] = d.reach_grid(side, *GRID, desk.HOVER)
    OUT.mkdir(parents=True, exist_ok=True)
    np.savez(cache, **REACH)


def pixel(x, y, z):
    d = 1.4 - z
    return (639.5 + x * FOCAL / d, 399.5 - y * FOCAL / d)


def tips(model, data):
    """Each arm's tool point (the fingertip midpoint the readouts and moves use), in world metres."""
    out = {}
    for side in desk.SIDES:
        link = model.body(f"{side}_link7").id
        out[side] = data.xpos[link] + data.xmat[link].reshape(3, 3) @ desk.press.TIP
    return out


def fingers(model, data):
    """Each arm's two fingertips, in world metres: the tool point moved half the finger gap each way along the
    fingers' closing line (link7 z)."""
    out = {}
    for side, tip in tips(model, data).items():
        link = model.body(f"{side}_link7").id
        close = data.xmat[link].reshape(3, 3)[:, 2]
        q1, q2 = (data.qpos[model.jnt_qposadr[model.joint(f"{side}_gripper_joint{i}").id]] for i in (1, 2))
        out[side] = (tip + close * (q1 - q2) / 2, tip - close * (q1 - q2) / 2)
    return out


def arrow(pen, start, vector, text, colour, font):
    end = (start[0] + vector[0], start[1] + vector[1])
    pen.line([start, end], fill=colour, width=4)
    n = max(1e-9, (vector[0] ** 2 + vector[1] ** 2) ** 0.5)
    ux, uy = vector[0] / n, vector[1] / n
    head = [
        end,
        (end[0] - 16 * ux - 8 * uy, end[1] - 16 * uy + 8 * ux),
        (end[0] - 16 * ux + 8 * uy, end[1] - 16 * uy - 8 * ux),
    ]
    pen.polygon(head, fill=colour)
    pen.text(
        (end[0] + 22 * ux, end[1] + 22 * uy),
        text,
        fill=colour,
        font=font,
        anchor="mm",
        stroke_width=2,
        stroke_fill="black",
    )


def marker(pen, at, text, colour, font):
    """A ringed cross at an image point, named beside it."""
    u, v = at
    pen.ellipse([u - 14, v - 14, u + 14, v + 14], outline=colour, width=3)
    pen.line([(u - 22, v), (u + 22, v)], fill=colour, width=2)
    pen.line([(u, v - 22), (u, v + 22)], fill=colour, width=2)
    pen.text((u + 18, v - 18), text, fill=colour, font=font, anchor="lb", stroke_width=2, stroke_fill="black")


def wrist(rgb, model, data, camera, tip):
    """On a wrist image: where world +X and +Y point in it, and the tool point between the fingers."""
    image = Image.fromarray(rgb)
    pen = ImageDraw.Draw(image)
    h, w = rgb.shape[:2]
    cam = data.camera(camera)
    axes = cam.xmat.reshape(3, 3)  # columns: image right, image up, back out of the lens, in world
    for k, text in enumerate(("+X", "+Y")):
        right, up = axes[k, 0], axes[k, 1]  # world axis k in image right and up
        if right * right + up * up > 0.04:  # an axis seen nearly end-on gets no arrow
            arrow(pen, (w - 110, 90), (44 * right, -44 * up), text, (255, 255, 255), SMALL)  # clear of the caption
    rel = axes.T @ (tip - cam.xpos)
    if rel[2] < -1e-3:
        f = h / 2 / np.tan(np.radians(model.cam_fovy[model.camera(camera).id]) / 2)
        marker(pen, (w / 2 + f * rel[0] / -rel[2], h / 2 - f * rel[1] / -rel[2]), "tool", (255, 220, 0), SMALL)
    return np.asarray(image)


def overlay(rgb, tools=None, pads=None):
    """On the overview: each arm's reach at hover height, each lane's receiver, each arm's tool point and its two
    fingertips joined by the closing line, and the world axes as the image shows them (+Z points up, out of the
    image towards the camera)."""
    image = Image.fromarray(rgb).convert("RGBA")
    layer = Image.new("RGBA", image.size)
    pen = ImageDraw.Draw(layer)
    for side, ends in (pads or {}).items():
        a, b = (pixel(*p) for p in ends)
        colour = COLOURS[side][:3] + (255,)
        pen.line([a, b], fill=colour, width=3)
        for u, v in (a, b):
            pen.ellipse([u - 6, v - 6, u + 6, v + 6], fill=colour, outline=(0, 0, 0, 255), width=2)
    for side, tip in (tools or {}).items():
        marker(pen, pixel(*tip), "L" if side == "left" else "R", COLOURS[side][:3] + (255,), FONT)
    white = (255, 255, 255, 255)
    arrow(pen, (50, 750), (110, 0), "+X", white, FONT)
    arrow(pen, (50, 750), (0, -110), "+Y", white, FONT)
    pen.text((50, 780), "+Z up", fill=white, font=SMALL, anchor="lm", stroke_width=2, stroke_fill="black")
    xs, ys = GRID
    half = 0.025
    for side, mask in list(REACH.items()):
        for i, x in enumerate(xs):
            for j, y in enumerate(ys):
                if not mask[i, j]:
                    continue
                for di, dj, a, b in (
                    (-1, 0, (-1, -1), (-1, 1)),
                    (1, 0, (1, -1), (1, 1)),
                    (0, -1, (-1, -1), (1, -1)),
                    (0, 1, (-1, 1), (1, 1)),
                ):
                    ii, jj = i + di, j + dj
                    if not (0 <= ii < len(xs) and 0 <= jj < len(ys)) or mask[ii, jj]:
                        continue  # no edge inside the reach, or at the survey's own border
                    ends = [pixel(x + sx * half, y + sy * half, desk.HOVER) for sx, sy in (a, b)]
                    pen.line(ends, fill=COLOURS[side], width=2)
    lane_marks(pen, lambda x, y: pixel(x, y, 0.0), image.size)
    return np.asarray(Image.alpha_composite(image, layer).convert("RGB"))


def lane_marks(pen, project, size):
    """Each lane's receiver outline, and its name inside the downstream end of the part in frame, where a parcel
    pushed off the belt rarely covers it. `project` maps world (x, y) on the pad top to an image point."""
    w, h = size
    for lane, r in lanes().items():
        (x0, x1), (y0, y1) = (np.array(r["x"]) / 1000, np.array(r["y"]) / 1000)
        (u0, bottom), (u1, top) = project(x0, y0), project(x1, y1)  # image v grows downwards
        pen.rectangle([u0, top, u1, bottom], outline=COLOURS["lane"], width=3)
        u0, u1, top, bottom = max(u0, 0), min(u1, w), max(top, 0), min(bottom, h)
        if u1 - u0 > 60 and bottom - top > 60:
            at = (u1 - 30, (top + bottom) / 2)
            pen.text(at, lane, fill=(255, 255, 255, 255), font=FONT, anchor="mm", stroke_width=2, stroke_fill="black")


def close(rgb, cam, model):
    """On the close view: the lane outlines and names, through its top-down camera."""
    h, w = rgb.shape[:2]
    f = h / 2 / np.tan(np.radians(model.vis.global_.fovy / 2)) / cam.distance  # px per m on the pad top
    image = Image.fromarray(rgb).convert("RGBA")
    layer = Image.new("RGBA", image.size)
    lx, ly = cam.lookat[:2]
    lane_marks(ImageDraw.Draw(layer), lambda x, y: (w / 2 + (x - lx) * f, h / 2 - (y - ly) * f), image.size)
    return np.asarray(Image.alpha_composite(image, layer).convert("RGB"))


def png(rgb):
    buf = io.BytesIO()
    Image.fromarray(rgb).save(buf, format="PNG", compress_level=1)
    return buf.getvalue()


def handler(current):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def send(self, body, kind):
            self.send_response(200)
            self.send_header("Content-Type", kind)
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            item = current[0]
            path = self.path.split("?")[0]
            if path in PAGES:
                name, kind = PAGES[path]
                return self.send((ROOT / "cockpit" / name).read_bytes(), kind)
            if path == "/state.json" and item:
                with item.lock:
                    state = item.state | dict(shot=item.shot, item=item.desk.seed)
                state |= dict(
                    rules=mixed.DESK_TABLE.read_text(encoding="utf-8"), lanes=lanes(), steps=desk.JOG, turns=desk.TURN
                )
                return self.send(json.dumps(state, ensure_ascii=False).encode(), "application/json")
            if path.startswith("/view/") and item:
                with item.lock:
                    image = item.views.get(path[6:])
                if image:
                    return self.send(image, "image/png")
            self.send_error(404)

        def do_POST(self):
            item = current[0]
            size = int(self.headers.get("Content-Length") or 0)
            if self.path != "/op" or not item or not 0 < size <= 512:
                return self.send_error(400)
            try:
                body = json.loads(self.rfile.read(size))
            except ValueError:
                return self.send_error(400)
            reply = item.click(body) if isinstance(body, dict) else "refused"
            self.send(json.dumps(dict(reply=reply)).encode(), "application/json")

    return Handler


class Unstreamed:
    """Stands in when the stream port is taken (another station already streams); the desk runs without a viewer."""

    def start(self, *args, **fields):
        pass

    frame = result = start


class Recorder:
    """Passes the stream on to `pub` and keeps the item's frames (sim time, float32 qpos, event) for frames.npz."""

    def __init__(self, pub):
        self.pub = pub

    def start(self, build, args, nq):
        self.head, self.t, self.qpos, self.ev = dict(build=build, args=args, nq=nq), [], [], []
        self.pub.start(build, args, nq)

    def frame(self, data, ev):
        self.t.append(data.time)
        self.qpos.append(data.qpos.astype(np.float32))
        self.ev.append(json.dumps(ev, ensure_ascii=False))
        self.pub.frame(data, ev)

    def result(self, **fields):
        self.pub.result(**fields)

    def save(self, path):
        head = json.dumps(self.head, ensure_ascii=False)
        np.savez_compressed(path, head=head, t=np.array(self.t), qpos=np.array(self.qpos), ev=np.array(self.ev))


def main(items, seed, port):
    try:
        pub = Recorder(live.Publisher())
    except OSError:
        print(f"stream port {live.PORT} is taken; running without the live view", flush=True)
        pub = Recorder(Unstreamed())
    current = [None]
    server = ThreadingHTTPServer(("127.0.0.1", port), handler(current))
    threading.Thread(target=server.serve_forever, daemon=True).start()
    print(f"panel http://127.0.0.1:{port}/", flush=True)
    threading.Thread(target=survey, args=(seed,), daemon=True).start()
    for n in range(items):
        item = Item(seed + n, pub)
        current[0] = item
        threading.Thread(target=item.render, daemon=True).start()
        item.run()
        folder, result = item.seal()
        want, got = result.get("expected"), result.get("actual")
        pub.result(
            source="unverified", expected=want, landed=got, correct=result.get("correct"), anomaly=want == "Q",
            isolated=got == "Q", misdelivered=got is not None and got != want, trial=folder.name,
        )  # fmt: skip
        print(folder.name, json.dumps(result), flush=True)
        time.sleep(RENDER * 2)  # the camera thread sees done and closes its renderers
    server.shutdown()


if __name__ == "__main__":
    args = dict(zip(sys.argv[1::2], sys.argv[2::2], strict=True))
    if set(args) - {"--items", "--seed", "--port"}:
        raise SystemExit(__doc__)
    main(int(args.get("--items", 6)), int(args.get("--seed", 1000)), int(args.get("--port", 8790)))
