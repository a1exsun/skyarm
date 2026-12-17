"""One script attempt from the two displayed PNGs, over loopback only."""

import hashlib
import http.client
import io
import json
import re
import secrets
import sys
import time

import numpy as np
from PIL import Image


def point(depth):
    with Image.open(io.BytesIO(depth)) as image:
        if image.size != (1280, 800) or image.mode != "L":
            raise ValueError("unexpected depth preview")
        d = np.asarray(image)
    # Displayed height in gray levels. Ignore fixtures outside the belt.
    rows, cols = np.nonzero(d > 1)
    pitch = (1.4 - d[rows, cols] / 510) / (400 / np.tan(np.pi / 8))
    keep = (abs((cols - 639.5) * pitch) <= 0.70) & (abs((rows - 399.5) * pitch) <= 0.36)
    rows, cols = rows[keep], cols[keep]
    if len(rows) < 100:
        raise ValueError("no visible surface")
    i = np.argmin((rows - rows.mean()) ** 2 + (cols - cols.mean()) ** 2)
    return [int(cols[i]), int(rows[i])]


class Client:
    def __init__(self, port):
        self.port = port
        self.headers = {}
        self.session = re.search(rb'name="nero-session" content="([0-9a-f]{32})"', self.get("/"))[1].decode()
        self.headers = {
            "X-Nero-Session": self.session,
            "Origin": f"http://127.0.0.1:{port}",
            "Content-Type": "application/json",
        }

    def get(self, path, body=None):
        c = http.client.HTTPConnection("127.0.0.1", self.port, timeout=2)
        try:
            c.request("GET" if body is None else "POST", path, body, self.headers)
            r = c.getresponse()
            if r.status != 200:
                raise ValueError(f"HTTP {r.status}")
            return r.read()
        finally:
            c.close()

    def state(self):
        state = json.loads(self.get("/state"))
        if state["session"] != self.session or state["source"] != "script":
            raise ValueError("wrong session or source")
        return state

    def send(self, state, action, click=None):
        cmd = dict(
            session=self.session,
            frame=state["frame"],
            ack=state["ack"],
            action=action,
            point=click,
            id=secrets.token_hex(16),
        )
        print(json.dumps(dict(command=cmd, ns=time.monotonic_ns())), flush=True)
        reply = json.loads(self.get("/review", json.dumps(cmd)))
        print(json.dumps(dict(reply=reply, ns=time.monotonic_ns())), flush=True)
        if reply.get("id") != cmd["id"] or reply.get("action") != action:
            raise ValueError("unpaired reply")
        return reply

    def run(self):
        state = self.state()
        frame = state["frame"]
        rgb, depth = (self.get(f"/{frame}/{kind}") for kind in ("rgb", "depth"))
        seen = time.monotonic_ns()
        click = point(depth)
        print(
            json.dumps(
                dict(
                    source="script",
                    seen_ns=seen,
                    frame=frame,
                    point=click,
                    rgb=hashlib.sha256(rgb).hexdigest(),
                    depth=hashlib.sha256(depth).hexdigest(),
                )
            ),
            flush=True,
        )
        while time.monotonic_ns() - seen < 6_000_000_000:
            time.sleep(0.15)
            current = self.state()
            if current["frame"] != frame or current["ack"] != state["ack"] or current["live"]["stopped"]:
                return 1
        if self.send(state, "select", click)["reason"] != "selection":
            return 1
        state = self.state()
        print(json.dumps(dict(selection=state["selection"])), flush=True)
        if state["frame"] != frame or not (state["selection"].get("single") or {}).get("matched"):
            return 1
        if self.send(state, "confirm")["result"] != "done":
            return 1
        state = self.state()
        if state["frame"] != frame or "pick_place" not in state["live"]["enabled"]:
            return 1
        accepted = self.send(state, "pick_place", click)
        if accepted["result"] != "queued":
            return 1
        until = time.monotonic() + 100
        while time.monotonic() < until:
            state = self.state()
            for row in state["recent"]:
                if row["id"] == accepted["id"] and row["result"] in ("done", "rejected", "failed", "dropped"):
                    print(json.dumps(dict(terminal=row)), flush=True)
                    return int((row["result"], row["reason"]) != ("done", "reviewed"))
            time.sleep(0.15)
        return 1


if __name__ == "__main__":
    sys.exit(Client(int(sys.argv[1])).run())
