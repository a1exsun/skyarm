"""Programmatic baseline operator (policy role): a separate process that uses exactly the browser's HTTP interface.

It reads the session challenge from the page, polls /api/state, fetches top-view JPEGs and posts commands to
/api/cmd. It sees nothing the browser does not: no Station object, no truth, no evaluation files.
Per item: find the parcel in the top image by colour, pick upstream of its centroid, scan, route from the raw decoded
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
LANE = (0.31, 0.25, 0.69, 1.0)  # u0, v0, u1, v1 of the belt lane in the top view (stop side at the top)


class Client:
    def __init__(self, url):
        self.active_seq = None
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
        obs = json.loads(self._req("/api/state"))
        if self.active_seq is not None and obs["item_seq"] != self.active_seq:
            raise RuntimeError("item changed during operation")
        return obs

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
    """Pick 15 px upstream of the cardboard centroid (~25 mm to clear the fingers on a 210 mm box).
    Fixed top camera, using the warm cardboard colour under the revised station lights."""
    f = rgb.astype(np.int16)
    r, g, b = f[..., 0], f[..., 1], f[..., 2]
    mask = (r > 105) & (r - g > 18) & (g - b > 20) & (b > 45)
    h, w = mask.shape
    roi = np.zeros_like(mask)  # belt lane between the guides, from the fixed top camera's mounting (not truth)
    roi[int(LANE[1] * h) : int(LANE[3] * h), int(LANE[0] * w) : int(LANE[2] * w)] = True
    mask &= roi
    rows = np.nonzero(mask.sum(1) > 20)[0]
    if rows.size == 0:
        return None
    gaps = np.nonzero(np.diff(rows) > 3)[0]
    band = rows[: gaps[0] + 1] if gaps.size else rows  # first contiguous band of rows from the stop side
    ys, xs = np.nonzero(mask[band[0] : band[-1] + 1])
    if ys.size < 300:
        return None
    return float(np.median(xs)) / (w - 1), float(np.median(ys) + band[0] + 0.031 * h) / (h - 1)


def route(scans, table, prior_codes=()):
    if any(s["status"] not in ("ok", "none") for s in scans):
        return "Q"
    texts = {t for s in scans for t in s["texts"]}
    if len(texts) != 1 or not texts.isdisjoint(prior_codes) or not ID.fullmatch(next(iter(texts))):
        return "Q"
    return table.get(next(iter(texts)), "Q")


def handle_item(c, mode, log):
    obs = c.state()
    seq = obs["item_seq"]
    c.active_seq = seq
    after = None
    for attempt in range(2):
        if attempt:
            # The bridge has checked vertical retreat and home. A frame taken
            # during retreat must not authorize the second approach.
            deadline = time.monotonic() + 2.0
            while time.monotonic() < deadline:
                obs = c.state()
                if (
                    obs["item_seq"] != seq
                    or not obs["item_open"]
                    or obs["alarms"]
                    or obs["estop"]
                    or not obs["proximity"]["eye_stop"]
                    or obs["belt"]["state"] != "stopped"
                    or max(obs["vacuum_kpa"]) >= 1.0
                ):
                    return c.send("estop")
                if not obs["busy"] and obs["frame_id"] and obs["frame_t_sim"] > after:
                    break
                time.sleep(0.05)
            else:
                return c.send("estop")
        uv = find_parcel(c.frame(obs["frame_id"]))
        if uv is None:
            log({"item_seq": seq, "step": "find", "ok": False})
            return c.send("estop")
        r = c.send("pick_aligned", {"cam": "top", "u": uv[0], "v": uv[1]}, obs=obs)
        log({"item_seq": seq, "step": "pick_retry" if attempt else "pick", "receipt": r})
        if r["status"] == "done":
            break
        if attempt or r["status"] != "failed" or not r["reason"].startswith("no_seal_retry_ready "):
            return c.send("estop")
        after = r["t_sim"]
    result = r["reason"].split()
    if not result or result[0] not in ("held", "quarantine_required"):
        return c.send("estop")
    quarantine = result[0] == "quarantine_required"
    if obs.get("support", {}).get("enabled"):
        expected = "support=recovered" if quarantine else "support=clear"
        if [part for part in result if part.startswith("support=")] != [expected]:
            return c.send("estop")
    outlet = "Q"

    grip_lost = False

    def scan(yaw):
        nonlocal grip_lost
        before = len(c.state()["scans"])
        receipt = c.send("scan", {"yaw_deg": yaw})
        log({"item_seq": seq, "step": "scan", "yaw": yaw, "receipt": receipt})
        if receipt["reason"] == "scan_pose_unreachable_returned_zero" and yaw != 0:
            receipt = c.send("scan", {"yaw_deg": yaw})
            log({"item_seq": seq, "step": "scan_retry", "yaw": yaw, "receipt": receipt})
        if receipt["status"] != "done":
            grip_lost = receipt["reason"] == "left_not_holding"
            return False
        until = time.monotonic() + 15
        while time.monotonic() < until:
            state = c.state()
            if state["alarms"] or state["estop"]:
                return False
            if len(state["scans"]) >= before + 2:
                return True
            time.sleep(0.15)
        return False

    if mode == "route" and not quarantine:
        # A second label can contradict the first on another side. Never route on a partial scan.
        complete = all(scan(yaw) for yaw in (0, 90, 180, -90))
        obs = c.state()
        if grip_lost or not complete and (obs["estop"] or obs["alarms"] or min(obs["vacuum_kpa"]) < 30):
            return c.send("estop")
        if complete and all(s["status"] == "none" for s in obs["scans"]):
            for skill in ("handover", "flip"):
                r = c.send(skill)
                log({"item_seq": seq, "step": skill, "receipt": r})
                if r["status"] != "done":
                    if skill == "handover" and r["reason"].endswith("left_held"):
                        complete = False
                        break
                    return c.send("estop")
            if complete:
                complete = scan(0)
            obs = c.state()
        if complete:
            outlet = route(obs["scans"], obs["routes"]["table"], obs["prior_codes"])
        if grip_lost or obs["estop"] or obs["alarms"]:
            return c.send("estop")
    if mode.startswith("fixed:") and not quarantine:
        outlet = mode.split(":")[1]
    r = c.send("place", {"arm": "left", "outlet": outlet})
    log({"item_seq": seq, "step": "place", "outlet": outlet, "receipt": r})
    if r["status"] != "done":
        return c.send("estop")
    if c.send("home", {"arm": "left"})["status"] != "done":
        return c.send("estop")
    done = c.send("item_done")
    return done if done["status"] == "done" else c.send("estop")


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("url")
    ap.add_argument("--items", type=int, default=1)
    ap.add_argument("--mode", default="route")
    ap.add_argument("--wait", type=float, default=120.0, help="seconds to wait for each item to open")
    a = ap.parse_args(argv)
    c = Client(a.url)
    if c.state()["standby"] and c.send("start")["status"] != "done":
        return 1
    done = 0
    last = 0
    while done < a.items:
        t0 = time.monotonic()
        while time.monotonic() - t0 < a.wait:
            obs = c.state()
            if obs["estop"] or obs["alarms"]:
                if not obs["estop"]:
                    c.send("estop")
                return 1
            if obs["item_open"] and obs["frame_id"] and obs["item_seq"] > last:
                break
            time.sleep(0.2)
        else:
            print(json.dumps({"timeout_waiting_item": done}), flush=True)
            c.send("estop")
            return 1
        last = obs["item_seq"]
        result = handle_item(c, a.mode, lambda x: print(json.dumps(x, ensure_ascii=False), flush=True))
        c.active_seq = None
        if result["skill"] != "item_done" or result["status"] != "done":
            return 1
        done += 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
