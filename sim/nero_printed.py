"""Public paired exposures and explicit commands. No fixture, routing table or station state."""

import hashlib
import time

from perception import feed_read, top_read
from sim import nero_integrated as planner


def expose(trigger, receipt, step):
    """Runner invokes this after a curtain sample, without advancing between shots."""
    captured = time.monotonic_ns()
    start = time.perf_counter()
    wide = trigger("feed_top", 1280, 800)
    taken = time.perf_counter()
    result = feed_read.locate(wide, receipt, step)
    located = time.perf_counter()
    narrow = None
    if result["lens"] is not None:
        narrow = trigger(result["lens"], 1280, 800)
        scanned = time.perf_counter()
        result = feed_read.associate(result, narrow)
    else:
        scanned = located
    return dict(
        wide=wide,
        narrow=narrow,
        result=result,
        receipt=receipt,
        step=step,
        captured_ns=captured,
        timing=dict(
            step=step,
            wide=taken - start,
            locate=located - taken,
            narrow=scanned - located,
            associate=time.perf_counter() - scanned,
        ),
    )


def publish(observation):
    """Only the camera contract goes to the gateway."""

    def image(key, reading):
        frame = observation[key]
        rgb = frame["rgb"].tobytes()
        codes = [{k: code[k] for k in ("text", "format", "corners")} for code in reading["read"]["codes"]]
        return dict(
            shot=frame["shot"],
            geometry_step=observation["step"],
            camera=frame["camera"],
            t=frame["t"],
            codes=codes,
            rgb=rgb,
            sha256=hashlib.sha256(rgb).hexdigest(),
            associated=list(reading["associated"]),
            reasons=list(reading["reasons"]),
        )

    result = observation["result"]
    if observation["narrow"] is None:
        raise ValueError("no pair")
    return dict(
        step=observation["step"] + 1,
        captured_ns=observation["captured_ns"],
        receipt=observation["receipt"].copy(),
        wide=image("wide", result["wide"]),
        narrow=image("narrow", result),
    )


def review(observation, shot, point):
    frame = observation["wide"]
    if shot != frame["shot"] or observation["narrow"] is None:
        return False
    try:
        checked = top_read.review(frame, point, observation["receipt"], observation["step"])
    except ValueError:
        return False
    return bool(
        checked["matched"]
        and not set(checked["reasons"]) - {"none"}
        and checked["pose"] == observation["result"]["pose"]
    )


def classify(result, lane):
    if lane not in tuple("ABCDQ"):
        raise ValueError("unknown lane")
    read = result["read"]
    status = read["status"]
    texts = read["texts"]
    if status == "ok" and len(texts) == 1 and result["associated"] == texts and not result["reasons"]:
        return "single"
    if (
        lane == "Q"
        and result["reasons"] == [status]
        and not result["associated"]
        and ((status == "conflict" and len(texts) > 1) or (status == "none" and not texts))
    ):
        return status
    raise ValueError("reading not actionable")


def select(observation, point, lane):
    r = observation["result"]
    wide = observation["wide"]
    narrow = observation["narrow"]
    step = observation["step"]
    if (
        narrow is None
        or narrow["shot"] != wide["shot"] + 1
        or narrow["camera"] != r["lens"]
        or narrow["t"] != wide["t"]
        or r["shot"] != narrow["shot"]
        or r["wide"]["geometry_step"] != step
        or r["wide"]["shot"] != wide["shot"]
        or not review(observation, wide["shot"], point)
    ):
        raise ValueError("invalid pair or point")
    planner.grip([r["wide"]["pose"][k] for k in ("x", "y", "height", "width", "length", "yaw")])
    return dict(
        point=list(point),
        lane=lane,
        kind=classify(r, lane),
        texts=list(r["read"]["texts"]),
        associated=list(r["associated"]),
        view=r["wide"] | dict(click=list(point)),
    )


def confirm(first, second, point, lane):
    """Return the unchanged lane and a fresh normal trajectory only after rechecking the selection."""
    last = select(second, point, lane)
    if last["view"]["shot"] != first["view"]["shot"] + 2 or any(
        first[k] != last[k] for k in ("point", "lane", "kind", "texts", "associated")
    ):
        raise ValueError("changed command or reading")
    return lane, planner.plan(first["view"], last["view"], False)
