"""Local 3D view of the live station stream (sim/live.py), rebuilt from this checkout's MJCF, with a HUD and score file.

  ssh -fN -o ExitOnForwardFailure=yes -L 8781:127.0.0.1:8781 "$SKYARM_REMOTE"
  sim/.venv/bin/mjpython -m sim.live_view [PORT]

Scores append to sim/out/live/score.txt, one line per item, as each result arrives.
"""

import json
import socket
import subprocess
import sys
import threading
import time
from pathlib import Path

import mujoco
import mujoco.viewer

PORT = 8781
ROOT = Path(__file__).resolve().parent.parent
OUT = ROOT / "sim/out/live"


def compiled(head):
    """The item's model from this checkout, compiled by sim.live in a child process (a 117 MB MJB, kept local)."""
    OUT.mkdir(parents=True, exist_ok=True)
    path = OUT / "item.mjb"
    subprocess.run(
        [sys.executable, "-m", "sim.live", "mjb", head["build"], str(head["fixture"]), str(path)], cwd=ROOT, check=True
    )
    return mujoco.MjModel.from_binary_path(str(path))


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
        normal = [r for r in self.rows if not r.get("anomaly")]
        anomaly = [r for r in self.rows if r.get("anomaly")]
        right = sum(r.get("correct") is True for r in normal)
        rate = f"{100 * right / len(normal):.0f}%" if normal else "-"
        return (
            f"items {len(self.rows)}  batch {len(self.rows) // 6 + 1} ({len(self.rows) % 6}/6)\n"
            f"normal correct {right}/{len(normal)} {rate}\n"
            f"isolated {sum(r.get('isolated') is True for r in anomaly)}/{len(anomaly)}\n"
            f"misdelivered {sum(r.get('misdelivered') is True for r in self.rows)}\n"
            f"collisions {sum(r.get('collision') is True for r in self.rows)}\n"
            f"Skydive seconds {sum(r.get('seconds') or 0 for r in self.rows if r.get('source') == 'skydive'):.0f}"
        )


def reader(port, state):
    """Socket thread: keep only the newest frame, queue item headers and results."""
    while True:
        try:
            with socket.create_connection(("127.0.0.1", port), timeout=5) as conn, conn.makefile("rb") as lines:
                conn.settimeout(None)
                state["link"] = "connected"
                for line in lines:
                    msg = json.loads(line)
                    msg["at"] = time.monotonic()
                    with state["lock"]:
                        if msg["type"] == "frame":
                            state["frame"] = msg
                        else:
                            state["queue"].append(msg)
        except OSError as exc:
            state["link"] = f"no stream ({exc.__class__.__name__}), retrying"
        time.sleep(1)


def main(port):
    state = dict(lock=threading.Lock(), queue=[], frame=None, link="connecting")
    threading.Thread(target=reader, args=(port, state), daemon=True).start()
    score = Score()
    head = commit = cam = None
    last = "-"
    while True:
        while head is None:
            with state["lock"]:
                msgs, state["queue"] = state["queue"], []
            for msg in msgs:
                if msg["type"] == "item":
                    head = msg
            time.sleep(0.05)
        model = compiled(head)
        if model.nq != head["nq"]:
            raise ValueError("stream and local model differ; check out the commit the station runs")
        commit = head["commit"]
        here = subprocess.run(["git", "rev-parse", "HEAD"], cwd=ROOT, capture_output=True, text=True).stdout.strip()
        data = mujoco.MjData(model)
        item, head = head, None
        with mujoco.viewer.launch_passive(model, data, show_left_ui=False, show_right_ui=False) as view:
            if cam is None:
                cam = dict(
                    lookat=model.stat.center.copy(), distance=1.6 * model.stat.extent, azimuth=135, elevation=-35
                )
            view.cam.lookat[:] = cam["lookat"]
            view.cam.distance, view.cam.azimuth, view.cam.elevation = cam["distance"], cam["azimuth"], cam["elevation"]
            while view.is_running() and head is None:
                with state["lock"]:
                    msgs, state["queue"] = state["queue"], []
                    frame, state["frame"] = state["frame"], None
                for msg in msgs:
                    if msg["type"] == "item":
                        head = msg
                    elif msg["type"] == "result":
                        score.add(msg)
                        last = " ".join(f"{k}={msg[k]}" for k in msg if k not in ("type", "at"))
                hud = [f"item {item['item']}  {state['link']}"]
                if commit != here:
                    hud.append(f"WARNING station commit {commit[:7]} differs from local checkout")
                if frame is not None and frame["item"] == item["item"]:
                    data.qpos[:] = frame["qpos"]  # policy: allow B2 private -- viewer-owned copy, never stepped
                    mujoco.mj_forward(model, data)
                    hud.append(f"t {frame['t']:.2f}s  lag {1000 * (time.time() - frame['wall']):.0f} ms")
                    hud += [f"{k} {v}" for k, v in frame["ev"].items()]
                hud.append(f"last result: {last}")
                view.set_texts(
                    [
                        (None, mujoco.mjtGridPos.mjGRID_TOPLEFT, "\n".join(hud), None),
                        (None, mujoco.mjtGridPos.mjGRID_TOPRIGHT, score.board(), None),
                    ]
                )
                view.sync()
                time.sleep(1 / 60)
            if not view.is_running():
                return
            cam = dict(
                lookat=view.cam.lookat.copy(),
                distance=view.cam.distance,
                azimuth=view.cam.azimuth,
                elevation=view.cam.elevation,
            )


if __name__ == "__main__":
    main(int(sys.argv[1]) if len(sys.argv) > 1 else PORT)
