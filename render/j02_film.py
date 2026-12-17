"""Read verified J02 batches. Stream RGB24 to stdout or compare a decoded RGB24 stream from stdin."""

import functools
import hashlib
import io
import json
import sys
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFont

sys.path.insert(0, str(Path(__file__).resolve().parent))
import nero_raw as nr  # noqa: E402

FONT = Path("/System/Library/Fonts/Hiragino Sans GB.ttc")
FONT_HASH = "ca1e9bf621f13ddc4800bfb74d0124571dfc25a1678a28d6e7dbcf39fad2504a"
SIZE = (1920, 1080)
NBYTES = 1920 * 1080 * 3


def bounded(file, pin, limit):
    nr.check(file.resolve() == file and file.is_file() and 0 < file.stat().st_size <= limit, "unsafe file")
    return nr.read(file, pin)


@functools.cache
def font(size):
    return ImageFont.truetype(io.BytesIO(bounded(FONT, FONT_HASH, 23510656)), size)


def optical(segment):
    folder = nr.ROOT / "sim/out/nero_printed/j02" / segment["case"] / "trial"
    images = []
    for i, name in enumerate(("frame1.npz", "frame2.npz")):
        raw = bounded(folder / name, segment["hashes"][name], 16 * 1024**2)
        with np.load(io.BytesIO(raw), allow_pickle=False) as z:
            shot = segment["exposure"][i]
            rgb = z["rgb"]
            nr.check(rgb.shape == (800, 1280, 3) and rgb.dtype == np.uint8, "RGB8")
            nr.check(z["t"] == shot["t"] and int(z["shot"]) == i + 1 and str(z["camera"]) == shot["camera"], "exposure")
            images.append(Image.fromarray(rgb))
    return images


def panel(plan, f, source):
    colors = plan["colors"]
    canvas = Image.new("RGB", SIZE, colors["background"])
    if f["shot"] == "optical":
        x, y, w, h = plan["narrow_crop"]
        wide, narrow = source
        for (left, top, width, height), pic, mode in zip(
            plan["optical_rects"],
            (wide, narrow.crop((x, y, x + w, y + h))),
            (Image.Resampling.LANCZOS, Image.Resampling.NEAREST),
            strict=True,
        ):
            canvas.paste(pic.resize((width, height), mode), (left, top))
    else:
        nr.check(source.size == (1600, 900), "picture dimensions")
        canvas.paste(source, (0, 84))
    draw = ImageDraw.Draw(canvas)
    boxes = []
    for x, y, size, ink, line in f["lines"]:
        face = font(size)
        a, b, c, d = draw.textbbox((x, y), line, font=face, anchor="lt")
        nr.check(
            0 <= a < c <= 1920
            and 0 <= b < d <= 1080
            and (a >= 1600 or d <= 84 or b >= 984 or f["shot"] == "optical" and (d <= 242 or b >= 742)),
            "caption bounds",
        )
        nr.check(
            all(c <= lft or a >= right or d <= top or b >= bottom for lft, top, right, bottom in boxes),
            "caption overlap",
        )
        boxes.append((a, b, c, d))
        draw.text((x, y), line, font=face, fill=colors[ink], anchor="lt")
    for lane, (x, y) in f["lanes"].items():
        y += 84
        draw.ellipse((x - 20, y - 20, x + 20, y + 20), fill=colors["background"])
        draw.text((x, y), lane, font=font(24), fill=colors["accent" if lane == f["command"] else "white"], anchor="mm")
    if f["lanes"]:
        x, y = f["locator"]
        y += 84
        for r, width, color in [(33, 5, "background"), (31, 2, "accent")]:
            draw.ellipse((x - r, y - r, x + r, y + r), outline=colors[color], width=width)
    return canvas


def batch_frames(segment, batch, pin):
    case = segment["case"]
    attempt, digest = pin.split(":")
    nr.check(len(attempt) == 2 and attempt.isascii() and attempt.isdecimal(), "retry")
    folder = nr.ROOT / "render/out" / nr.j02_tag(batch, int(attempt))
    steps = nr.j02_batch(case, batch)
    names = {f"{case}_{k:05d}.png" for k in steps}
    nr.check(
        folder.resolve() == folder and {p.name for p in folder.iterdir()} == names | {"index.json"}, "batch inventory"
    )
    log = json.loads(bounded(folder / "index.json", digest, 2**20))
    nr.check(
        log["report"] == segment["report"]
        and log["hashes"] == segment["hashes"]
        and log["case"] == case
        and log["batch"] == batch
        and log["q_dye"] == list(nr.Q_DYE),
        "batch identity",
    )
    frames = {f["step"]: f for f in segment["frames"] if f["view"]}
    for row, (k, pose, _, _, _, _, z, travel) in zip(log["images"], nr.printed(case, batch=batch), strict=True):
        target, eye, width = frames[k]["view"]
        cam = row["camera"]
        nr.check(row["step"] == k and row["t"] == z["t"][k] and 0 <= row["world_error_m"] < 2e-6, "geometry clock")
        nr.check(
            np.allclose(cam["target"], target, atol=1e-8, rtol=0)
            and np.allclose(cam["eye"], np.array(target) + 3 * np.array(eye), atol=2e-6, rtol=0)
            and abs(cam["width"] - width) < 1e-6,
            "camera",
        )
        nr.check(
            np.asarray(row["bodies"]).shape == pose.shape
            and np.allclose(row["bodies"], pose, atol=1e-9, rtol=0)
            and row["travel"] == {str(g): v for g, v in travel.items()},
            "source pose",
        )
        raw = bounded(folder / f"{case}_{k:05d}.png", row["sha256"], 10 * 1024**2)
        with Image.open(io.BytesIO(raw)) as pic:
            nr.check(
                pic.format == "PNG" and pic.size == (1600, 900) and pic.mode in ("RGB", "RGBA") and pic.n_frames == 1,
                "PNG",
            )
            yield k, pic.convert("RGB"), row["sha256"]


def samples(plan, pins):
    nr.check(len(pins) == 20, "twenty batch pins required")
    for i, seg in enumerate(plan["segments"]):
        batches = (row for b in range(10 * i, 10 * i + 10) for row in batch_frames(seg, b, pins[b]))
        for f in seg["frames"]:
            if f["shot"] == "optical":
                source = optical(seg)
                digest = [seg["hashes"][s] for s in ("frame1.npz", "frame2.npz")]
            else:
                k, source, digest = next(batches)
                nr.check(k == f["step"], "frame order")
            yield seg["start_tick"] + f["tick"], f, source, digest
        nr.check(next(batches, None) is None, "extra frame")


def compare(expected, seen, still):
    raw = sys.stdin.buffer.read(NBYTES)
    nr.check(len(raw) == NBYTES, "short decode")
    digest = hashlib.sha256(raw).hexdigest()
    nr.check(still or digest not in seen, "repeated decoded motion frame")
    seen.add(digest)
    actual = Image.frombytes("RGB", SIZE, raw).convert("L").resize((384, 216))
    delta = np.abs(np.asarray(actual, dtype=np.int16) - expected).mean()
    nr.check(delta < 3, "decoded source mismatch")
    return float(delta)


def check_pts(probe):
    (stream,) = probe["streams"]
    num, den = map(int, stream["time_base"].split("/"))
    nr.check(
        num > 0
        and den > 0
        and stream["codec_name"] == "h264"
        and (stream["width"], stream["height"]) == SIZE
        and stream["avg_frame_rate"] == "24/1",
        "video format",
    )
    nr.check(int(stream["duration_ts"]) * num * 24 == 550 * den, "duration")
    nr.check([int(f["pts"]) * num * 24 for f in probe["frames"]] == [i * den for i in range(550)], "presentation times")


def main(mode, args):
    if mode == "pts":
        nr.check(not args, "arguments")
        check_pts(json.loads(sys.stdin.buffer.read(2**20)))
        print("550 PTS checked")
        return
    plan = nr.j02_plan()
    if mode == "check":
        batch, pin = args
        b = int(batch)
        nr.j02_tag(b, 0)
        print(json.dumps([k for k, _, _ in batch_frames(plan["segments"][b // 10], b, pin)]))
        return
    if mode == "test":
        nr.check(not args, "arguments")
        blank = Image.new("RGB", (1600, 900))
        for seg in plan["segments"]:
            photos = optical(seg)
            for f in seg["frames"]:
                panel(plan, f, photos if f["shot"] == "optical" else blank)
        probe = {
            "streams": [
                dict(
                    time_base="1/12288",
                    codec_name="h264",
                    width=1920,
                    height=1080,
                    avg_frame_rate="24/1",
                    duration_ts=550 * 512,
                )
            ],
            "frames": [dict(pts=i * 512) for i in range(550)],
        }
        check_pts(probe)
        probe["frames"][24]["pts"] -= 1
        try:
            check_pts(probe)
        except ValueError:
            pass
        else:
            raise AssertionError("bad PTS accepted")
        print("480 layouts and PTS controls checked")
        return
    nr.check(mode in ("audit", "rgb", "verify"), "mode")
    seen = set()
    unique = set()
    tick = 0
    for start, f, source, digest in samples(plan, args):
        nr.check(start == tick, "clock")
        pic = panel(plan, f, source)
        pixels = pic.tobytes()
        fingerprint = hashlib.sha256(pixels).hexdigest()
        nr.check(fingerprint not in unique, "repeated panel")
        unique.add(fingerprint)
        expected = np.asarray(pic.convert("L").resize((384, 216)), dtype=np.int16)
        errors = []
        for j in range(f["count"]):
            if mode == "rgb":
                sys.stdout.buffer.write(pixels)
            if mode == "verify":
                errors.append(compare(expected, seen, j > 0))
            tick += 1
        if mode != "rgb":
            print(
                json.dumps(
                    dict(start=start, step=f["step"], count=f["count"], source=digest, rgb=fingerprint, errors=errors)
                )
            )
    nr.check(tick == plan["ticks"] == 550, "length")
    if mode == "verify":
        nr.check(not sys.stdin.buffer.read(1), "extra decoded bytes")


if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2:])
