"""Local web 3D view of the live station stream (sim/live.py), rebuilt from this checkout's MJCF. No native window.

  ssh -N -o ExitOnForwardFailure=yes -L 8781:127.0.0.1:8781 "$SKYARM_REMOTE"
  sim/.venv/bin/python -m sim.live_view        then open http://127.0.0.1:8782/

The server reads the station stream, poses a private copy of the same model with each frame's qpos and serves body
poses over server-sent events at the stream rate; the page (live_view.html, live_view.js) draws them with three.js.
Scores append to sim/out/live/score.txt, one line per item, as each result arrives.
回放: sealed desk items with a frames.npz under runner/out/desk/ (fetched from the station) play on this server's clock;
the page's bar picks the batch and item and sends play, pause, speed and seek to /control.
"""

import collections
import hashlib
import json
import socket
import subprocess
import sys
import threading
import time
import urllib.parse
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import mujoco
import numpy as np

STREAM = 8781
PORT = 8782
HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
OUT = HERE / "out/live"
BUILDS = {"mix": ("sim.live_mix", "mjb"), "j02": ("sim.live_mix", "mjb-j02"), "desk": ("sim.live_mix", "mjb-desk")}
DESK = ROOT / "runner/out/desk"  # sealed desk items; those with frames.npz can be replayed
BATCHES = ROOT / "runner/out/autoloop/batches.jsonl"
SPEEDS = (0.25, 0.5, 1, 2, 4, 8)
PAGES = {"/": ("live_view.html", "text/html"), "/live_view.js": ("live_view.js", "text/javascript")}


def compiled(head):
    """The item's model from this checkout, compiled by sim.live in a child process (a large MJB, kept local)."""
    OUT.mkdir(parents=True, exist_ok=True)
    path = OUT / "item.mjb"
    subprocess.run(
        [sys.executable, "-m", *BUILDS[head["build"]], json.dumps(head["args"]), str(path)],
        cwd=ROOT,
        check=True,
    )
    return mujoco.MjModel.from_binary_path(str(path))


def differs(commit):
    """True when the station's commit is unknown here or its model code differs from this checkout's working tree."""
    diff = ["git", "diff", "--quiet", commit, "--", "sim/*.py", "perception/*.py", "research/nero.sha256"]
    return subprocess.run(diff, cwd=ROOT, capture_output=True).returncode != 0


def scene(model):
    """Static geometry of every visible geom, relative to its body, plus the mesh and texture blobs it needs."""
    geoms, blobs = [], {}
    for g in range(model.ngeom):
        mat = model.geom_matid[g]
        rgba = model.mat_rgba[mat] if mat >= 0 else model.geom_rgba[g]
        if rgba[3] == 0 or model.geom_group[g] >= 3:
            continue
        row = dict(
            name=model.geom(g).name,
            body=model.body(model.geom_bodyid[g]).name,
            b=int(model.geom_bodyid[g]),
            type=int(model.geom_type[g]),
            size=model.geom_size[g].tolist(),
            pos=model.geom_pos[g].tolist(),
            quat=model.geom_quat[g].tolist(),
            rgba=rgba.tolist(),
            mesh=None,
            tex=None,
        )
        tex = model.mat_texid[mat][mujoco.mjtTextureRole.mjTEXROLE_RGB] if mat >= 0 else -1
        if row["type"] == mujoco.mjtGeom.mjGEOM_MESH:
            blob = mesh(model, model.geom_dataid[g], tex >= 0)
            row["mesh"] = hashlib.sha256(blob).hexdigest()[:16]
            blobs[row["mesh"]] = blob
        if tex >= 0:
            row["tex"] = texture(model, tex, blobs)
        geoms.append(row)
    return geoms, blobs


def texture(model, tex, blobs):
    """uint32 width and height, then RGBA8 rows; returns the blob id."""
    w, h, c = model.tex_width[tex], model.tex_height[tex], model.tex_nchannel[tex]
    raw = model.tex_data[model.tex_adr[tex] : model.tex_adr[tex] + w * h * c].reshape(h, w, c)
    rgba8 = np.dstack([raw[..., :3], np.full((h, w), 255, np.uint8)]) if c == 3 else raw
    blob = np.array([w, h], np.uint32).tobytes() + rgba8.astype(np.uint8).tobytes()
    key = hashlib.sha256(blob).hexdigest()[:16]
    blobs[key] = blob
    return key


def soft(model, blobs):
    """Bag surfaces (flex shells on node bodies) and the label skins glued to them: topology for the page, and the
    per-frame recipe for their vertices. Skin vertex = sum of weight x (bone pose x inverse bind pose x rest vertex)."""
    parts, recipes = [], []
    for f in range(model.nflex):
        a, n, dim = model.flex_vertadr[f], model.flex_vertnum[f], model.flex_dim[f]
        shell = model.flex_shell[model.flex_shelldataadr[f] :][: model.flex_shellnum[f] * dim]
        name = model.names[model.name_flexadr[f] :].split(b"\0", 1)[0].decode()
        parts.append(
            dict(name=name, n=int(n), faces=shell.tolist(), uv=None, tex=None, rgba=model.flex_rgba[f].tolist())
        )
        recipes.append(model.flex_vertbodyid[a : a + n].copy())
    for s in range(model.nskin):
        va, nv = model.skin_vertadr[s], model.skin_vertnum[s]
        faces = model.skin_face[model.skin_faceadr[s] :][: model.skin_facenum[s]]
        mat, uv, tex = model.skin_matid[s], None, None
        if model.skin_texcoordadr[s] >= 0:
            uv = model.skin_texcoord[model.skin_texcoordadr[s] :][:nv].ravel().tolist()
        if mat >= 0 and model.mat_texid[mat][mujoco.mjtTextureRole.mjTEXROLE_RGB] >= 0:
            tex = texture(model, model.mat_texid[mat][mujoco.mjtTextureRole.mjTEXROLE_RGB], blobs)
        rgba = model.mat_rgba[mat] if mat >= 0 else model.skin_rgba[s]
        name = model.skin(s).name
        parts.append(dict(name=name, n=int(nv), faces=faces.ravel().tolist(), uv=uv, tex=tex, rgba=rgba.tolist()))
        rest = model.skin_vert[va : va + nv]
        vert, body, weight, local = [], [], [], []
        for j in range(model.skin_boneadr[s], model.skin_boneadr[s] + model.skin_bonenum[s]):
            ids = model.skin_bonevertid[model.skin_bonevertadr[j] :][: model.skin_bonevertnum[j]]
            bind = np.zeros(9)
            mujoco.mju_quat2Mat(bind, model.skin_bonebindquat[j])
            vert.append(ids)
            body.append(np.full(len(ids), model.skin_bonebodyid[j]))
            weight.append(model.skin_bonevertweight[model.skin_bonevertadr[j] :][: model.skin_bonevertnum[j]])
            local.append((rest[ids] - model.skin_bonebindpos[j]) @ bind.reshape(3, 3))
        recipes.append(tuple(np.concatenate(x) for x in (vert, body, weight, local)) + (int(nv),))
    return parts, recipes


def posed(data, recipes):
    """Flat vertex positions of every soft part for the current pose, in the order of soft()."""
    out = []
    for r in recipes:
        if not isinstance(r, tuple):
            out.append(np.round(data.xpos[r], 5).ravel().tolist())
            continue
        vert, body, weight, local, nv = r
        world = np.einsum("nij,nj->ni", data.xmat[body].reshape(-1, 3, 3), local) + data.xpos[body]
        at = np.zeros((nv, 3))
        np.add.at(at, vert, weight[:, None] * world)
        out.append(np.round(at, 5).ravel().tolist())
    return out


def mesh(model, i, textured):
    """uint32 corner count and uv flag; float32 positions, then the stock OBJ normals, then uv; one row per corner."""
    faces = slice(model.mesh_faceadr[i], model.mesh_faceadr[i] + model.mesh_facenum[i])
    v = model.mesh_vert[model.mesh_vertadr[i] :][model.mesh_face[faces].ravel()]
    n = model.mesh_normal[model.mesh_normaladr[i] :][model.mesh_facenormal[faces].ravel()]
    uv = b""
    if textured and model.mesh_texcoordnum[i]:
        uv = model.mesh_texcoord[model.mesh_texcoordadr[i] :][model.mesh_facetexcoord[faces].ravel()]
        uv = uv.astype(np.float32).tobytes()
    head = np.array([len(v), bool(uv)], np.uint32).tobytes()
    return head + v.astype(np.float32).tobytes() + n.astype(np.float32).tobytes() + uv


class Score:
    def __init__(self):
        self.rows = []
        OUT.mkdir(parents=True, exist_ok=True)
        self.path = OUT / "score.txt"

    def add(self, row):
        self.rows.append(row)
        with self.path.open("a", encoding="utf-8") as f:
            f.write(json.dumps(row, ensure_ascii=False) + "\n")

    def board(self):
        graded = [r for r in self.rows if "correct" in r]  # scripted demo items carry no landing grade
        normal = [r for r in graded if not r.get("anomaly")]
        anomaly = [r for r in graded if r.get("anomaly")]
        right = sum(r.get("correct") is True for r in normal)
        return dict(
            items=len(self.rows),
            graded=len(graded),
            batch=len(self.rows) // 6 + 1,
            in_batch=len(self.rows) % 6,
            normal_correct=right,
            normal=len(normal),
            rate=round(100 * right / len(normal)) if normal else None,
            isolated=sum(r.get("isolated") is True for r in anomaly),
            anomalies=len(anomaly),
            misdelivered=sum(r.get("misdelivered") is True for r in self.rows),
            collisions=sum(r.get("collision") is True for r in self.rows),
            skydive_seconds=round(sum(r.get("seconds") or 0 for r in self.rows if r.get("source") == "skydive")),
            receipts=collections.Counter(r["receipt"] for r in self.rows if r.get("receipt")),
            last=self.rows[-6:],
        )


class Live:
    def __init__(self):
        self.lock = threading.Lock()
        self.changed = threading.Condition(self.lock)
        self.score = Score()
        self.head = self.model = self.data = None
        self.geoms, self.soft, self.recipes, self.blobs = [], [], [], {}
        self.frame = {}
        self.seq = 0
        self.link = "connecting"
        self.last = None  # the latest live item message
        self.models = {}
        self.replay = Replay(self)

    def publish(self, **fields):
        with self.changed:
            self.frame = self.frame | fields
            self.seq += 1
            self.changed.notify_all()

    def read(self):
        """Stream thread: rebuild the model per item, pose it per frame, score per result."""
        while True:
            try:
                with socket.create_connection(("127.0.0.1", STREAM), timeout=5) as conn, conn.makefile("rb") as lines:
                    conn.settimeout(None)
                    self.link = "connected"
                    for line in lines:
                        self.handle(json.loads(line))
            except OSError as exc:
                self.link = f"no stream ({exc.__class__.__name__}), retrying"
                self.publish(link=self.link)
            time.sleep(1)

    def handle(self, msg):
        if msg["type"] == "item":
            self.last = msg
        if msg["type"] == "result":
            self.score.add({k: v for k, v in msg.items() if k != "type"})
        if self.replay.run is not None:  # 回放 owns the view; the live item is shown again on 实时
            return
        if msg["type"] == "item":
            self.adopt(msg)
            self.publish(commit=msg["commit"], stale=differs(msg["commit"]), result=None, replay=None)
        elif msg["type"] == "frame" and self.head is not None and msg["item"] == self.head["item"]:
            self.show(msg["qpos"], msg["t"], msg["ev"], lag=round(1000 * (time.time() - msg["wall"])), link=self.link)
        elif msg["type"] == "result":
            self.publish(result=msg)

    def adopt(self, msg):
        key = json.dumps([msg["build"], msg["args"]])
        if key not in self.models:
            self.models.clear()  # one model kept: they run to hundreds of MB
            self.models[key] = compiled(msg)
        model = self.models[key]
        if msg["nq"] is not None and model.nq != msg["nq"]:
            raise ValueError("stream and local model differ; check out the commit the station runs")
        geoms, blobs = scene(model)
        parts, recipes = soft(model, blobs)
        with self.lock:
            self.head, self.model, self.data, self.recipes = msg, model, mujoco.MjData(model), recipes
            self.geoms, self.soft, self.blobs = geoms, parts, self.blobs | blobs
        self.publish(item=msg["item"], ev={}, t=0)

    def show(self, qpos, t, ev, **fields):
        with self.lock:
            model, data, recipes = self.model, self.data, self.recipes
        data.qpos[:] = qpos  # policy: allow B2 private -- viewer-owned copy, posed and never stepped
        mujoco.mj_kinematics(model, data)
        self.publish(
            t=t,
            ev=ev,
            xpos=np.round(data.xpos, 5).ravel().tolist(),
            xquat=np.round(data.xquat, 5).ravel().tolist(),
            soft=posed(data, recipes),
            **fields,
        )


def rounds():
    """Replayable desk items grouped by autoloop batch, in run order; items in no batch go last."""
    have = {f.parent.name for f in DESK.glob("*/frames.npz")}
    batches = [json.loads(line) for line in BATCHES.read_text().splitlines()] if BATCHES.exists() else []
    out, used = [], set()
    for n, b in enumerate(batches, 1):
        runs = [r for r in b["trials"] if r in have]
        used.update(runs)
        if runs:
            out.append(dict(name=f"第 {n} 批 seed {b['seed']} {b['head']}", runs=runs))
    rest = sorted(have - used)
    if rest:
        out.append(dict(name="未成批（重启截断）", runs=rest))
    for r in out:
        r["items"] = [summary(run) for run in r.pop("runs")]
    return out


def summary(run):
    grade = json.loads((DESK / run / "grade.json").read_text())
    seed = json.loads((DESK / run / "report.json").read_text())["fixture"]
    return dict(
        run=run, seed=seed, expected=grade.get("expected"), landed=grade.get("actual"),
        correct=grade.get("correct"), commands=grade.get("commands"),
    )  # fmt: skip


class Replay:
    """回放 of one sealed item's frames.npz, played on this server's clock; the page only sends controls."""

    def __init__(self, live):
        self.live = live
        self.run = None
        self.playing, self.speed, self.at = False, 1.0, 0.0
        self.shown = None

    def control(self, q):
        live = self.live
        if q.get("mode") == "live":
            self.run = None
            if live.last is not None:
                live.adopt(live.last)
            else:  # no live item yet: an empty scene, not the last 回放 frame
                with live.lock:
                    live.head, live.geoms, live.soft = None, [], []
                live.publish(item=None, ev={}, t=0)
            live.publish(replay=None, result=None)
            return
        if "run" in q:
            run = q["run"]
            if "/" in run or run.startswith(".") or not (DESK / run / "frames.npz").is_file():
                raise ValueError(run)
            with np.load(DESK / run / "frames.npz") as f:
                head, self.t, self.qpos, self.ev = json.loads(str(f["head"])), f["t"], f["qpos"], f["ev"]
            self.run, self.at, self.playing, self.shown = None, 0.0, True, None
            live.adopt(head | dict(item=f"回放 {run}"))
            self.info = summary(run)
            self.run = run
            live.publish(result=None, stale=False)
        if self.run is None:
            return
        if "speed" in q and float(q["speed"]) in SPEEDS:
            self.speed = float(q["speed"])
        if "play" in q:
            self.playing = q["play"] == "1"
            if self.playing and self.at >= self.t[-1]:
                self.at = 0.0  # play at the end starts over
        if "seek" in q:
            self.at = float(q["seek"])
        if "skip" in q:
            self.at += float(q["skip"])
        self.at = min(max(self.at, 0.0), float(self.t[-1]))
        self.shown = None

    def loop(self):
        tick, last = 1 / 31, time.monotonic()
        while True:
            time.sleep(tick)
            now, dt = time.monotonic(), time.monotonic() - last
            last = now
            if self.run is None:
                continue
            if self.playing:  # by the wall clock, so posing time does not slow the replay
                self.at = min(self.at + dt * self.speed, float(self.t[-1]))
                self.playing = self.at < float(self.t[-1])
            i = min(int(np.searchsorted(self.t, self.at)), len(self.t) - 1)
            if i == self.shown and not self.playing:
                continue
            self.shown = i
            state = dict(run=self.run, at=round(self.at, 2), end=round(float(self.t[-1]), 2), playing=self.playing,
                         speed=self.speed) | self.info  # fmt: skip
            try:
                self.live.show(self.qpos[i], round(float(self.t[i]), 3), json.loads(self.ev[i]), replay=state, lag=None)
            except ValueError:  # an item switch landed mid-frame; the next tick poses the new one
                self.shown = None


def handler(live):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def send(self, body, kind, cache="no-store"):
            self.send_response(200)
            self.send_header("Content-Type", kind)
            self.send_header("Cache-Control", cache)
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            path = self.path.split("?")[0]
            if path in PAGES:
                name, kind = PAGES[path]
                return self.send((HERE / name).read_bytes(), kind)
            if path == "/scene.json":
                with live.lock:
                    body = dict(head=live.head, geoms=live.geoms, soft=live.soft)
                return self.send(json.dumps(body).encode(), "application/json")
            if path.startswith("/blob/") and path[6:] in live.blobs:
                return self.send(live.blobs[path[6:]], "application/octet-stream", "max-age=86400, immutable")
            if path == "/events":
                return self.events()
            if path == "/rounds.json":
                return self.send(json.dumps(rounds(), ensure_ascii=False).encode(), "application/json")
            if path == "/control":
                q = {k: v[-1] for k, v in urllib.parse.parse_qs(urllib.parse.urlparse(self.path).query).items()}
                try:
                    live.replay.control(q)
                except (ValueError, KeyError, OSError, subprocess.CalledProcessError) as exc:
                    return self.send_error(400, str(exc))
                return self.send(b"{}", "application/json")
            self.send_error(404)

        def events(self):
            self.send_response(200)
            self.send_header("Content-Type", "text/event-stream")
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            seen = -1
            try:
                while True:
                    with live.changed:
                        live.changed.wait_for(lambda last=seen: live.seq != last, timeout=5)
                        seen, frame = live.seq, live.frame | dict(score=live.score.board(), link=live.link)
                    self.wfile.write(b"data: " + json.dumps(frame).encode() + b"\n\n")
                    self.wfile.flush()
                    time.sleep(1 / 40)  # at most 40 Hz per page; the stream itself runs at 31 Hz
            except OSError:
                return

    return Handler


def main(port):
    live = Live()
    threading.Thread(target=live.read, daemon=True).start()
    threading.Thread(target=live.replay.loop, daemon=True).start()
    ThreadingHTTPServer(("127.0.0.1", port), handler(live)).serve_forever()


if __name__ == "__main__":
    main(int(sys.argv[1]) if len(sys.argv) > 1 else PORT)
