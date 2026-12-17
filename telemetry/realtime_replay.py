"""Offline checks for the single 9ebe9e0 script capture. Never issue commands."""

import hashlib
import io
import json

import numpy as np
from PIL import Image

from nero_replay import MANIFEST, ROOT, STOCK, clock, read, require, same
from pick_replay import PLAN, assemble, compact, integrate, ramp, terminal

BASE = ROOT / "runner/out/nero-1x-9ebe9e0"
RUN = BASE / "runner/out/nero-1797502082928871000"
REPORT = "adb4fa729d9beb89fb66c74450cce5c0acae641dc42d15c291b8a9c1bcb4e600"
INPUT = "7c35d87164936b51fc075e542a2bf6ffa9d080adf6f51510ff5d62ab1a2cefc8"
BEATS = "dbcb12024d582db854125e18f7499f19c69bbf2b6495003a3a69882867c8911c"
N = 19876


def provenance(r):
    pins = r["files"]
    require({p.name for p in RUN.iterdir()} == set(pins) | {"report.json"}, "inventory")
    intent = json.loads(read(RUN / "intent.json", pins["intent.json"]))
    require(
        intent["source"] == r["source"] == "script" and intent["review_only"] and intent["clock"] == "monotonic_1x",
        "source",
    )
    require(intent["stock"] == MANIFEST and intent["plan"] == PLAN and intent["dt"] == 0.002, "inputs")
    require(intent["xml"] == pins["scene.xml"] and intent["drive"] == r["drive"], "drive")
    read(BASE / "prereg.txt", "aeb1230a34ef1c53b31afe6640ec5b05d4f9e808fa67ac79af6af6b73293a6a8")
    read(BASE / "console.log", "80cc3354e246c7d1fcfdeb048ee944b921fdb8b5167c5e0b91c3ff2dbc4e8199")
    files = {}
    for line in read(BASE / "input.sha256", INPUT).decode().splitlines():
        pin, name = line.split()
        files[name] = pin
        read(BASE / name, pin)
    require(len(files) == 53, "inputs")
    for name in ("before.log", "after.log"):
        require(
            read(BASE / name, "35971d30ccc1dee08d2519d561f6cfa582b14940f356abb051032ff57f1a9a01").decode().splitlines()
            == [f"{p}: OK" for p in files],
            "source inventory",
        )
    code = read(RUN / "sources.npz", pins["sources.npz"])
    require(len(code) == 17 and set(intent["code"]) == {str(BASE / name) for name in code}, "code")
    for name, data in code.items():
        require(
            data.dtype == np.uint8
            and hashlib.sha256(data.tobytes()).hexdigest() == files[name] == intent["code"][str(BASE / name)],
            name,
        )
    require(r["source_consistent"] and not r["source_changes"], "drift")
    for line in read(ROOT / "research/nero.sha256", MANIFEST).decode().splitlines():
        pin, file = line.split()
        read(STOCK / file, pin)
    return intent


def heartbeat(values):
    require(hashlib.sha256(json.dumps(values).encode()).hexdigest() == BEATS, "heartbeat evidence")
    gaps = np.diff(values)
    require(gaps.min() > 0 and gaps.max() < 2_000_000_000, "disconnect")
    return int(gaps.max())


def times(r, z):
    c = r["clock"]
    wall, end = z["wall_ns"], z["end_ns"]
    require(wall.shape == end.shape == (N,) and (end >= wall).all() and (wall[1:] > end[:-1]).all(), "step order")
    due = c["epoch_ns"] + np.arange(N) * 2_000_000
    lag = wall - due
    require(lag.min() >= 0 and lag.max() <= 250_000_000 and not c["paused"] and not c["lag_tripped"], "pace")
    peak = c["peak_at"]
    k = peak["step"]
    require(k == lag.argmax() and peak["phase"] == z["phase"][k] and end[k - 1] < peak["ns"] <= wall[k], "peak")
    require(peak["ns"] - due[k] == c["peak_lag_ns"] and end[-1] == r["last_step_end_ns"], "epoch")
    for key in ("first_control", "last_control"):
        require(wall[r[key]] == r[key + "_ns"], key)
    require(end[4620] <= r["dequeue_ns"] <= wall[4621], "dequeue")
    prior = 0
    for span in c["spans"]:
        k = span["step"]
        require(prior <= span["start_ns"] <= span["end_ns"], "span order")
        require((not k or end[k - 1] <= span["start_ns"]) and (k == N or span["end_ns"] <= wall[k]), "span")
        prior = span["end_ns"]
    h = r["heartbeat_ns"]
    require(h[0] < wall[4626] < end[-1] < h[-1], "heartbeat coverage")
    return dict(peak_wall_ns=int(lag.max()), peak_end_ns=int((end - due).max()), max_gap_ns=heartbeat(h))


def script(r):
    pins = r["files"]
    log = [json.loads(s) for s in read(RUN / "client.jsonl", pins["client.jsonl"]).splitlines()]
    first = log[0]
    require(first["source"] == "script" and first["frame"] == 1 and first["point"] == [639, 406], "point")
    require(all(first[key] == pins[f"shot1-{key}.png"] for key in ("rgb", "depth")), "preview")
    require(6e9 <= log[1]["ns"] - first["seen_ns"] < 10e9, "thought")
    require(log[3]["selection"]["single"]["matched"] and log[3]["selection"]["point"] == first["point"], "selection")
    require(
        log[6]["command"] == r["request"] and first["point"] == r["review"]["click"] == r["request"]["point"], "click"
    )
    for i, action in enumerate(("select", "confirm", "pick_place")):
        a, b = log[(1, 4, 6)[i] : (1, 4, 6)[i] + 2]
        cmd, ack = a["command"], b["reply"]
        require(
            ack == r["receipts"][i] and cmd["action"] == ack["action"] == action and cmd["id"] == ack["id"], "reply"
        )
        require(cmd["frame"] == ack["observed_frame"] == 1 and cmd["session"] == r["watch"]["session"], "session")
        require(cmd["ack"] == ack["request_ack"] == i + 1 and ack["ack"] == i + 2, "ack")
        require(a["ns"] <= ack["ns"] <= b["ns"] < r["dequeue_ns"], "request time")
    last = r["receipts"][-1]
    require(
        log[-1]["terminal"] == last and last["id"] == r["request"]["id"] and last["observed_frame"] == 3, "terminal"
    )
    require(
        last["result"] == "done" and last["reason"] == r["status"] == "reviewed" and last["arrival"] == "lost", "result"
    )
    require(
        last["motion"]["review"] == "review_only"
        and last["motion"]["ended"]
        and not r["score"]
        and not r["certified"]
        and r["identity"] == "unverified",
        "authority",
    )
    require(not r["return_review"]["confirmed"] and r["return_review"]["reasons"] == ["arrival_unconfirmed"], "latch")


def fresh(events):
    require(len(events) == 3 and len({e["sha256"] for e in events}) == 3, "fresh frames")
    for i, (event, k) in enumerate(zip(events, (1405, 4625, N - 1), strict=True), 1):
        require(
            event["shot"] == i
            and event["geometry_step"] == k
            and event["trigger_step"] == event["delivery_step"] == k + 1,
            "exposure",
        )


def frames(r, z, receipts):
    fresh(r["events"])
    pins = r["files"]
    shots = {}
    renders = [s for s in r["clock"]["spans"] if s["name"] == "render"]
    for event, span in zip(r["events"], renders, strict=True):
        k = event["geometry_step"]
        require(
            span["step"] == k + 1 and z["end_ns"][k] <= round(event["captured"] * 1e9) <= span["start_ns"], "capture"
        )
        stem = "shot" + str(event["shot"])
        header = json.loads(read(RUN / (stem + ".json"), pins[stem + ".json"]))
        require(
            header["shot"] == event["shot"] and header["sha256"] == event["sha256"] == pins[stem + ".npz"], "frame id"
        )
        receipt = header["receipt"]
        same("curtain", receipt["distances"], z["distances"][k // 5], k)
        require(
            receipts[k // 5] == {name: v for name, v in receipt.items() if name != "distances"}
            and event["status"] == receipt["status"],
            "receipt",
        )
        frame = read(RUN / (stem + ".npz"), event["sha256"])
        for key in ("rgb", "depth"):
            name = f"{stem}-{key}.png"
            with Image.open(io.BytesIO(read(RUN / name, pins[name]))) as image:
                pixels = np.asarray(image)
            expected = (
                frame["rgb"]
                if key == "rgb"
                else np.clip(np.nan_to_num((1.4 - frame["depth"]) * 510), 0, 255).astype(np.uint8)
            )
            same(key, pixels, expected, k)
        if k == 1405:
            y, x = np.nonzero(pixels > 1)
            pitch = (1.4 - pixels[y, x] / 510) / (400 / np.tan(np.pi / 8))
            keep = (abs(x - 639.5) * pitch <= 0.70) & (abs(y - 399.5) * pitch <= 0.36)
            points = np.column_stack((x[keep], y[keep]))
            chosen = points[np.argmin(((points - points.mean(axis=0)) ** 2).sum(axis=1))]
            require(len(points) >= 100 and chosen.tolist() == r["request"]["point"], "script pixel")
        shots[k] = (header, frame)
    return shots


def watch(r, z, receipts, m):
    samples = np.arange(0, N, 5)
    same("samples", z["sample_step"], samples, "watch")
    require(
        r["steps"] == r["trajectory_end"] == N
        and r["last_control"] == N - 1
        and r["first_control"] == 4626
        and r["dequeue_step"] == 4621,
        "motion",
    )
    require(not z["ctrl"][:4626].any() and z["ctrl"][4626].any() and not z["ctrl"][:, 8:].any(), "ctrl")
    same("last control", z["final_ctrl"], z["ctrl"][-1], N)
    cruise = r["drive"]["cruise"]
    speed = np.array([cruise * ramp(i) * (1 - ramp(i - 780)) for i in range(N + 1)])
    same("speed", z["speed"], speed[:-1], 0)
    require(r["stop_sample"] == 1030 and r["brake_sample"] == 780, "brake")
    hit = z["distances"] >= 0
    require((hit[:, 0] == hit[:, 1]).all(), "opposed")
    empty = ~hit[:, 0].any(axis=1)
    lost = int(samples[empty][0])
    returned = int(samples[(samples > lost) & ~empty][0])
    require(np.array_equal(empty, (samples >= lost) & (samples < returned)), "loss sequence")
    proof = r["watch"]
    require(
        lost == proof["lost_at"]
        and returned == proof["returned_at"]
        and z["phase"][lost] == "raise"
        and z["phase"][returned] == "lower",
        "return",
    )
    for k, row in zip(samples, receipts, strict=True):
        status = (
            "tracking"
            if k < 780
            else "braking"
            if k < 1030
            else "settling"
            if k < 1110
            else "stopped"
            if k < lost
            else "lost"
        )
        require(row["status"] == status and row["speed"] == speed[k + 1] and row["target"] == 0, f"{k}: gate")
    request = int(samples[z["phase"][samples] == "rest"][0])
    window = samples[samples > request]
    require(
        request == r["request_step"]
        and len(window) == proof["samples"] == 49
        and proof["step"] == N - 1
        and proof["shot"] == 3
        and proof["status"] == "review",
        "new observations",
    )
    positions = []
    for k in window:
        d = z["distances"][k // 5]
        ids = np.flatnonzero(d[0] >= 0)
        require(len(ids) >= 5 and (np.diff(ids) == 1).all() and z["phase"][k] == "rest", "shadow")
        positions.append([((ids[0] + ids[-1]) / 2 - 110) * 0.005, (d[0, ids].min() - d[1, ids].min()) / 2])
    span = float(np.ptp(positions, axis=0).max())
    xy = [r["return_review"]["pose"][key] for key in ("x", "y")]
    require(
        span <= 0.005
        and abs(np.array(positions)[:, 0]).max() <= 0.020
        and np.linalg.norm(np.subtract(positions[-1], xy)) <= 0.010,
        "stability",
    )
    fingers = [m.joint("left_gripper_joint" + str(i)).qposadr[0] for i in (1, 2)]
    q = np.vstack((z["qpos"][1:], z["final_qpos"]))
    gap = q[:, fingers[0]] - q[:, fingers[1]]
    loaded = samples[np.isin(z["phase"][samples], ["raise", "hold", "lower"])]
    width = r["review"]["pose"]["width"]
    require(abs(gap[loaded] - width).max() <= 0.012 and z["actuator_force"][loaded, 7].max() <= -2, "grip")
    require(proof["opened"] and gap[samples[z["phase"][samples] == "release"]].max() >= width + 0.005, "release")
    return dict(lost=lost, returned=returned, span_m=span)


def verify():
    import mujoco as mj

    r = json.loads(read(RUN / "report.json", REPORT))
    intent = provenance(r)
    require(intent["mujoco"] == mj.mj_versionString() == mj.__version__ and intent["numpy"] == np.__version__, "engine")
    pins = r["files"]
    script(r)
    z = read(RUN / "trace.npz", pins["trace.npz"])
    clock(z["t"], N)
    terminal(z, True)
    timing = times(r, z)
    receipts = json.loads(read(RUN / "receipts.json", pins["receipts.json"]))
    shots = frames(r, z, receipts)
    m = assemble(mj, read(RUN / "scene.xml", pins["scene.xml"]).decode(), r)
    observation = watch(r, z, receipts, m)
    evidence, _ = compact(z, N)
    count = integrate(mj, m, evidence, N, shots)
    return dict(steps=N, contacts=count, script=True, authorized=False, **timing, **observation)


if __name__ == "__main__":
    print(json.dumps(verify()))
