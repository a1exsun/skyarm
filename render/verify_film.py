"""Audit one local edit against its shot list, raw frames, manifest and decoded presentation timestamps."""

import argparse
import hashlib
import json
import subprocess
from fractions import Fraction
from pathlib import Path


def digest(path):
    with path.open("rb") as f:
        return hashlib.file_digest(f, "sha256").hexdigest()


def require(ok, message):
    if not ok:
        raise ValueError(message)


def media(movie, count, size=(1920, 1080)):
    probe = json.loads(
        subprocess.check_output(
            [
                "ffprobe",
                "-v",
                "error",
                "-threads",
                "1",
                "-select_streams",
                "v:0",
                "-show_entries",
                "stream=codec_name,width,height,avg_frame_rate,time_base,duration_ts:frame=pts",
                "-of",
                "json",
                str(movie),
            ]
        )
    )
    stream = probe["streams"][0]
    require(stream["codec_name"] == "h264" and (stream["width"], stream["height"]) == size, "codec or size")
    tick = Fraction(stream["time_base"])
    require(
        Fraction(stream["avg_frame_rate"]) == 24 and int(stream["duration_ts"]) * tick == Fraction(count, 24),
        "duration",
    )
    pts = [int(f["pts"]) * tick for f in probe["frames"]]
    require(pts == [Fraction(i, 24) for i in range(count)], "PTS or count")
    args = ["ffmpeg", "-v", "error", "-xerror", "-threads", "1", "-i", str(movie), "-map", "0:v:0", "-threads", "1"]
    hashes = subprocess.check_output([*args, "-fps_mode", "passthrough", "-f", "framemd5", "-"], text=True)
    frames = [s.split(",")[-1].strip() for s in hashes.splitlines() if not s.startswith("#")]
    require(len(frames) == len(set(frames)) == count, "duplicate decoded frame or decode failure")
    return stream


def timeline(spec, report, dt):
    require(spec["manifest"] == report["bundle"]["manifest_sha256"], "source mismatch")
    require(len(spec["shots"]) == len(report["shots"]), "shot count")
    samples = []
    last = Fraction(-1)
    for i, (_, title, start, count, speed, _, _) in enumerate(spec["shots"]):
        name = f"cut{i:02d}"
        shot = report["shots"][name]
        require(shot["caption"] == title and shot["speed"] == speed and len(shot["frames"]) == count, name)
        for k, frame in enumerate(shot["frames"]):
            t = Fraction(str(start)) + Fraction(str(speed)) * k / 24
            require(t > last and abs(float(t) - frame["t"]) <= 1e-6 and frame["step"] == t // dt, f"{name} time {k}")
            require(frame["frame"] == k and Path(frame["file"]).name == f"{name}_{k:05d}.png", f"{name} index {k}")
            samples.append(frame)
            last = t
    return samples


def verify(edit, out):
    spec = json.loads(edit.read_bytes())
    report = json.loads((out / "render.json").read_bytes())
    args = report["args"]
    require(not args["proof"] and args["fps"] == 24 and args["res"] == [1920, 1080], "not a full edit")
    source = Path(args["bundle"]) / "bundle.json"
    require(digest(source) == spec["bundle"] and digest(Path(args["edit"])) == digest(edit), "wrong bundle or edit")
    bundle = json.loads(source.read_bytes())
    require(bundle["source"] == report["bundle"], "source details")
    frames = timeline(spec, report, Fraction(str(bundle["dt"])))
    raw = set()
    for f in frames:
        path = Path(f["file"])
        require(path.resolve().parent == (out / "frames").resolve(), "foreign frame")
        raw.add(digest(path))
    require(len(raw) == len(frames), "duplicate raw PNG")
    movie = out / "film.mp4"
    stream = media(movie, len(frames))
    result = {
        "film_sha256": digest(movie),
        "manifest": spec["manifest"],
        "frames": len(frames),
        "unique_png": len(raw),
        "unique_decoded": len(frames),
        "stream": stream,
        "edit_sha256": digest(edit),
    }
    (out / "verified.json").write_text(json.dumps(result, indent=2) + "\n")
    print(json.dumps(result))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("edit", type=Path)
    parser.add_argument("out", type=Path)
    a = parser.parse_args()
    verify(a.edit, a.out)
