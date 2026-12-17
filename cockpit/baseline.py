"""Programmatic baseline operator (policy role): a separate process that uses exactly the browser's HTTP interface.

It reads the session challenge from the page, polls /api/state, fetches top-view JPEGs and posts commands to
/api/cmd. It sees nothing the browser does not: no Station object, no truth, no evaluation files.
Per item: find the parcel in the top image by colour, pick at its pixel centroid, scan, route from the raw decoded
texts and the public table (anything other than one known parcel number goes to Q), place, home, close the item.

Usage: sim/.venv/bin/python cockpit/baseline.py URL [--items N] [--mode route|fixed:A|no_scan]
"""

import argparse
import io
import json
import re
import sys
import time
import urllib.request
import uuid

import numpy as np
from PIL import Image

ID = re.compile(r"SA\d{8}")
FINAL = {"rejected", "done", "failed", "dropped"}


class Client:
    def __init__(self, url):
        self.url = url.rstrip("/")
        html = urllib.request.urlopen(self.url + "/").read().decode()
        self.session = re.search(r'name="cockpit-session" content="([0-9a-f]{32})"', html).group(1)

    def _req(self, path, body=None):
        req = urllib.request.Request(self.url + path, data=body, headers={"X-Cockpit-Session": self.session})
        if body is not None:
            req.add_header("Content-Type", "application/json")
        with urllib.request.urlopen(req) as r:
            return r.read()

    def state(self):
        return json.loads(self._req("/api/state"))

    def frame(self, fid, cam="top"):
        return np.asarray(Image.open(io.BytesIO(self._req(f"/api/frame?id={fid}&cam={cam}"))).convert("RGB"))

    def send(self, skill, args=None, obs=None, wait=True, timeout=120.0):
        obs = obs or self.state()
        cmd = {
            "v": 1,
            "session": self.session,
            "cmd_id": "b-" + uuid.uuid4().hex,
            "item_seq": obs["item_seq"],
            "frame_id": obs["frame_id"],
            "skill": skill,
            "args": args or {},
            "client_ms": int(time.time() * 1000),
        }
        r = json.loads(self._req("/api/cmd", json.dumps(cmd).encode()))
        t0 = time.monotonic()
        while wait and r["status"] not in FINAL and time.monotonic() - t0 < timeout:
            time.sleep(0.1)
            mine = [x for x in self.state()["receipts"] if x["cmd_id"] == cmd["cmd_id"]]
            r = mine[0] if mine else r
        return r


def find_parcel(rgb):
    """Pixel centroid (u, v in 0..1) of the cardboard region nearest the end stop (image top), or None.
    Pixels only. Cardboard renders pale yellow under the top light: bright red/green, blue between the white floor
    and the saturated yellow guides."""
    f = rgb.astype(np.int16)
    r, g, b = f[..., 0], f[..., 1], f[..., 2]
    mask = (r > 200) & (g > 190) & (b > 120) & (b < 240)
    rows = np.nonzero(mask.sum(1) > 20)[0]
    if rows.size == 0:
        return None
    gaps = np.nonzero(np.diff(rows) > 3)[0]
    band = rows[: gaps[0] + 1] if gaps.size else rows  # first contiguous band of rows from the stop side
    ys, xs = np.nonzero(mask[band[0] : band[-1] + 1])
    if ys.size < 300:
        return None
    h, w = mask.shape
    return float(np.median(xs)) / (w - 1), float(np.median(ys) + band[0]) / (h - 1)


def route(scans, table):
    texts = {t for s in scans for t in s["texts"]}
    if len(texts) != 1 or not ID.fullmatch(next(iter(texts))):
        return "Q"
    return table.get(next(iter(texts)), "Q")


def handle_item(c, mode, log):
    obs = c.state()
    seq = obs["item_seq"]
    uv = find_parcel(c.frame(obs["frame_id"]))
    if uv is None:
        log({"item_seq": seq, "step": "find", "ok": False})
        return c.send("item_done")
    r = c.send("pick", {"cam": "top", "u": uv[0], "v": uv[1], "yaw_deg": 0.0})
    log({"item_seq": seq, "step": "pick", "receipt": r})
    if r["status"] != "done":
        return c.send("item_done")
    outlet = "Q"
    if mode != "no_scan":
        r = c.send("scan")
        log({"item_seq": seq, "step": "scan", "receipt": r})
        t0 = time.monotonic()
        while r["status"] == "done" and time.monotonic() - t0 < 15:
            obs = c.state()
            if len(obs["scans"]) >= 2:
                break
            time.sleep(0.2)
        outlet = route(obs["scans"], obs["routes"]["table"])
    if mode.startswith("fixed:"):
        outlet = mode.split(":")[1]
    r = c.send("place", {"arm": "left", "outlet": outlet})
    log({"item_seq": seq, "step": "place", "outlet": outlet, "receipt": r})
    c.send("home", {"arm": "left"})
    return c.send("item_done")


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("url")
    ap.add_argument("--items", type=int, default=1)
    ap.add_argument("--mode", default="route")
    ap.add_argument("--wait", type=float, default=120.0, help="seconds to wait for each item to open")
    a = ap.parse_args(argv)
    c = Client(a.url)
    done = 0
    last = 0
    while done < a.items:
        t0 = time.monotonic()
        while time.monotonic() - t0 < a.wait:
            obs = c.state()
            if obs["item_open"] and obs["item_seq"] > last:
                break
            time.sleep(0.2)
        else:
            print(json.dumps({"timeout_waiting_item": done}), flush=True)
            return 1
        last = obs["item_seq"]
        handle_item(c, a.mode, lambda x: print(json.dumps(x, ensure_ascii=False), flush=True))
        done += 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
