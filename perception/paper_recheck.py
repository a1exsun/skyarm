"""Read only the independently exported packet set. No reference or archive imports."""

import hashlib
import json
from pathlib import Path

import numpy as np

from perception import decoder, feed_read, paper_coverage

PUBLIC = Path("evaluation/out/p02_public")
OUT = Path("perception/out/paper_pair/p02")


def require(condition):
    if not condition:
        raise ValueError("invalid anonymous packet")


def check_header(row):
    require(type(row) is dict and set(row) == {"step", "receipt", "frames"})
    step = row["step"]
    require(type(step) is int and 0 <= step <= 3600 and step % 10 == 0)
    receipt = row["receipt"]
    require(
        type(receipt) is dict
        and set(receipt) == {"status", "speed", "target", "center", "velocity", "bounds"}
        and receipt["status"] == "stopped"
    )
    frames = row["frames"]
    require(type(frames) is list and len(frames) == 3)
    for shot, info in enumerate(frames, 1):
        require(type(info) is dict and set(info) == {"shot", "camera", "t", "focal", "sha256"})
        digest = info["sha256"]
        require(type(digest) is str and len(digest) == 64 and all(c in "0123456789abcdef" for c in digest))
        require(type(info["shot"]) is int and info["shot"] == shot and abs(info["t"] - (step + 1) * 0.002) < 1e-8)
        focal = (500 if shot == 3 else 400) / np.tan(np.radians((45 if shot == 1 else 11.5) / 2))
        require(abs(info["focal"] - focal) < 1e-6)
    require(
        frames[0]["camera"] == "feed_top"
        and frames[1]["camera"] == frames[2]["camera"] in ("scan_0_0", "scan_0_1", "scan_0_2")
    )


def packet(info):
    path = PUBLIC / (info["sha256"] + ".npz")
    require(path.resolve() == path.absolute() and hashlib.sha256(path.read_bytes()).hexdigest() == info["sha256"])
    h = 1000 if info["shot"] == 3 else 800
    with np.load(path, allow_pickle=False) as data:
        require(sorted(data.files) == ["depth", "focal", "rgb"])
        rgb, depth, focal = data["rgb"], data["depth"], data["focal"]
        require(rgb.dtype == np.uint8 and rgb.shape == (h, h * 8 // 5, 3))
        require(
            depth.dtype == np.float32
            and depth.shape == rgb.shape[:2]
            and np.isfinite(depth).all()
            and (depth > 0).all()
        )
        require(focal.shape == () and focal.dtype == np.float64 and float(focal) == info["focal"])
    return dict(rgb=rgb, depth=depth, focal=float(focal), shot=info["shot"], camera=info["camera"], t=info["t"])


def predict(wide, low, high, receipt, step):
    request = feed_read.locate(wide, receipt, step)
    require(request["lens"] == low["camera"] == high["camera"] and request["wide"]["matched"])
    axis = feed_read.CAMERAS[request["lens"]][1]
    scans = []
    for shot in (low, high):
        read = decoder.decode(shot["rgb"], 0, "top")
        coverage = paper_coverage.inspect(request["pose"], axis, shot["depth"], read, request["wide"]["read"]["texts"])
        scans.append(dict(read=read, coverage=coverage))
    return dict(request=request, scans=scans)


def run():
    path = PUBLIC / "index.json"
    require(path.resolve() == path.absolute())
    raw = path.read_bytes()
    require(hashlib.sha256(raw).hexdigest() == "c1310ab71bddf88ed2ef9544f014e641a60a2a3f6d62ebf6669f593d3db16b86")
    rows = json.loads(raw)
    require(type(rows) is list and len(rows) == 8)
    for row in rows:
        check_header(row)
    require(len({frame["sha256"] for row in rows for frame in row["frames"]}) == 24)
    require(OUT.resolve() == OUT.absolute())
    OUT.mkdir(parents=True)
    output = OUT / "predictions.jsonl"
    with output.open("x") as stream:
        for row in rows:
            wide, low, high = map(packet, row["frames"])
            result = predict(wide, low, high, row["receipt"], row["step"])
            result["frames"] = [info["sha256"] for info in row["frames"]]
            print(json.dumps(result, allow_nan=False), file=stream, flush=True)
    print(hashlib.sha256(output.read_bytes()).hexdigest())


if __name__ == "__main__":
    run()
