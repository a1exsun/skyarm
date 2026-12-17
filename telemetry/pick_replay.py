"""Pinned NERO arrivals, picks and one scripted online session. Offline use only."""

import argparse
import hashlib
import io
import json
import math

import numpy as np

from nero_replay import MANIFEST, ROOT, STOCK, clock, read, require, same
from press_replay import FEED, PLAN, arrival_model, curtain, ramp

PICK = ROOT / "sim/out/nero_pick/p01"
ARRIVE = ROOT / "sim/out/feed_arrival/a03"
LIVE = ROOT / "runner/out/nero-1797501394473930000"
PINS = {
    "p01": "d8767ac9d4b2fafe161158cb2ace1d0d85d072fcc8a188b0e59bd03210488905",
    "p01/cube/report.json": "2629c1f89ccccb53d01202c18922f8c83658a5ee77f70feace1d180269cb4adc",
    "p01/cube/shot1.json": "6853fcd7ad80698c6264c9c8dd1fc3efdf314f944d2dcdcc0673664772a15bcf",
    "p01/cube/shot2.json": "48443ba9763fc8c01e945ebeb67fed98ab03ba91a211556da3f983d54d53e4c6",
    "p01/edge/report.json": "d1756390681285d44fb01fb5877f76d6ecabfd9a02720ff5b291050365b3cc89",
    "p01/edge/shot1.json": "fd889bc97d99575d72a57542ab9cb24607e6992f3addae0ad01fc49fbca59137",
    "p01/fresh/report.json": "e5dd43d7e8cd0eeb7e4d97bc9ef2456ca6e496f8dbf197aae79612ce2c39c277",
    "p01/fresh/shot1.json": "b8e14df45fae33331584cdc8c3cc6fc51a8e8e03ccbeb020d7d8e7feb84dd80e",
    "p01/offset/report.json": "5baa07bc66b9019c91651dfe6817f941708223d50477293238ae893ce8b7dc8f",
    "p01/offset/shot1.json": "ee1462859a1165bf7175b6b8014ccbb6f6fcfa3855c0337b776a8a865ac1c198",
    "a03": "a913f743995cd41c7a3a971c0f031c62285eafdd50a889af026d2697e9fe5cef",
    "a03/cube/receipts.json": "cea835e7897d70e419fae6c6f1dbe4750bbe8c406a337243ed843541be6912c7",
    "a03/cube/report.json": "6a4c479dfc00fcf4abd2bd046da52481197a885722e000c94ffaaaf8658d9ece",
    "a03/edge/receipts.json": "505c12f48740939673d2f4e6f361d85e7e901a8ff1e3481408c757bb828b8c3f",
    "a03/edge/report.json": "68c2516b6a89df40c693edb9638cb378a9a08a92b7a804c6eda979c1e1efb792",
    "a03/large/receipts.json": "350867185c08688c699e7828e1fa81216d86e321e0e97b9c0276bad2225864f2",
    "a03/large/report.json": "181b9cae4d65b2cd64c9aae8530fc12ad866a3d5abdee55209d0f6efa5810660",
    "a03/legacy/receipts.json": "c85b8552e9f30265390bac81c01ca852e7ec6123c534302e8762e30bb2df4bdc",
    "a03/legacy/report.json": "c4a974817061df20c45f5948f6b741d633f9af256037faaaac4aff08e96cbeae",
    "a03/offset/receipts.json": "20062d6cca19380544e53d16cf8a089209c1639a6f8e95a750218b35fec6e0dc",
    "a03/offset/report.json": "b02b619473ce2941c8d177be860379f54f53d48ae4cef56549211264aff61ce2",
    "a03/pair/receipts.json": "4e6a910f1f4f3d6b24542ba21b5a7e9b10d62e82ac95fad5c871e01b5aa3c574",
    "a03/pair/report.json": "86586f86393671dc98db1fe62e20742cf66c1148430a816fe0cde7f34c2bc434",
    "a03/roll/receipts.json": "058def296d97c49d6067e7f465e8eb58e35fcad118a9609a3cb9afd2ab3f14c6",
    "a03/roll/report.json": "506cd38385b369893ac9d35175acc2f0095614f98357988d34b1367baf02bf29",
    "a03/side/receipts.json": "c85b8552e9f30265390bac81c01ca852e7ec6123c534302e8762e30bb2df4bdc",
    "a03/side/report.json": "ee39fa3db71894e53237b1d845f21e2682f1d0c4beb72cd73cc3c1497d18e426",
}
ONLINE = "2a767c2df7490145691c32bfe13c2b96f4a9e15cc6f462b120e065265b616ad4"
STATE = ("t", "qpos", "qvel", "xpos", "xquat", "actuator_force", "niter", "warnings")
CONTACT = (
    "step",
    "index",
    "geom",
    "flex",
    "elem",
    "vert",
    "dist",
    "pos",
    "frame",
    "force",
    "friction",
    "solref",
    "solimp",
)
BLOCK = 500


def segment(start, rows):
    digest = hashlib.sha256(str(start).encode())
    for name in sorted(rows):
        a = rows[name]
        digest.update(repr((name, a.dtype.str, a.shape)).encode())
        digest.update(a.tobytes())
    return digest.digest()


def compact(z, n):
    steps = z["contact_step"]
    require(((steps >= 0) & (steps < n)).all() and (np.diff(steps) >= 0).all(), "contact order")
    hashes = []
    for start in range(0, n, BLOCK):
        end = min(start + BLOCK, n)
        i, j = np.searchsorted(steps, [start, end])
        rows = {key: z[key][start:end] for key in STATE}
        rows.update({"contact_" + key: z["contact_" + key][i:j] for key in CONTACT})
        hashes.append(segment(start, rows))
    keep = {k: v for k, v in z.items() if k not in STATE and not k.startswith("contact_")}
    with io.BytesIO() as buf:
        np.savez_compressed(buf, **keep, hashes=np.frombuffer(b"".join(hashes), np.uint8).reshape(-1, 32))
        size = buf.tell()
        buf.seek(0)
        with np.load(buf, allow_pickle=False) as archive:
            copy = dict(archive)
    for key, value in keep.items():
        same(key, copy[key], value, "retained")
    return copy, size


def terminal(z, arrival):
    required = {"final_qpos", "final_qvel", "final_t"}
    if arrival:
        required.add("final_ctrl")
    require(required <= z.keys(), "missing terminal")


def timeline(z, r, drive, receipts):
    n = r["steps"]
    samples = np.arange(0, n, 5)
    same("sample_step", z["sample_step"], samples, "gate")
    require(z["distances"].shape == (len(samples), 2, 231), "curtain length")
    brake = r["brake_sample"]
    boost = r.get("boost_sample")
    require(brake % 5 == 0 and r["stop_sample"] == brake + 250, "brake")
    speed = []
    for k in range(n + 1):
        v = drive["cruise"]
        if boost is not None and k >= boost:
            v = min(0.35, v + (0.35 - v) * ramp(k - boost))
        else:
            v *= ramp(k)
        speed.append(v * (1 - ramp(k - brake)))
    same("speed", z["speed"], speed[:-1], "drive")
    require(z["ctrl"].shape == (n, 16) and np.isfinite(z["ctrl"]).all(), "ctrl")
    first = r.get("first_control")
    require(not z["ctrl"][:first].any(), "early control")
    if first is not None:
        require(z["ctrl"][first].any() and not z["ctrl"][:, 8:].any() and r["side"] == "left", "first control")
    if receipts is not None:
        for i, (k, row) in enumerate(zip(samples, receipts, strict=True)):
            require(row["speed"] == speed[k + 1] and row["target"] == drive["target"], f"{k}: receipt")
            if "status" in z:
                require(row["status"] == z["status"][i], f"{k}: status")
    if "status" in z:
        require(n == brake + 626 and z["status"][-1] == r["status"] == "stopped", "stop length")
    else:
        require(z["phase"].shape == (n,) and (z["phase"][: brake + 626] == "feed").all(), "feed")
        require(r["events"][0]["geometry_step"] == brake + 625, "first image")
        if first is None:
            require(n == brake + 626 and len(r["events"]) == 1, "rejected motion")
            reasons = r["events"][0]["selection"]["reasons"]
            if reasons:
                require(r["status"] == "rejected" and {"near_edge", "grip_size", "thin"} <= set(reasons), "edge")
            else:
                require(
                    r["status"] == "unreachable" and all("reject" in r["reach"][s] for s in ("left", "right")), "reach"
                )
        else:
            require(
                r["events"][-2]["delivery_step"] == first and n == first + 15250 and r["status"] == "review_rejected",
                "motion",
            )


def client(folder, r):
    pins = r["files"]
    log = [json.loads(line) for line in read(folder / "client.jsonl", pins["client.jsonl"]).splitlines()]
    for key in ("rgb", "depth"):
        require(log[0][key] == pins[f"shot1-{key}.png"], key)
    commands = [row["command"] for row in log if "command" in row]
    require(commands[-1] == r["request"] and commands[-1]["point"] == log[0]["point"] == r["review"]["click"], "click")
    require([row["reply"] for row in log if "reply" in row] + [log[-1]["terminal"]] == r["receipts"], "acks")
    for cmd, ack in zip(commands, r["receipts"][:-1], strict=True):
        require(
            cmd["id"] == ack["id"] and cmd["ack"] == ack["request_ack"] and cmd["action"] == ack["action"], "request"
        )
    last = r["receipts"][-1]
    require(
        last["id"] == commands[-1]["id"] and last["result"] == "failed" and last["reason"] == r["status"], "failure"
    )
    require(r["dequeue_step"] + 5 == r["first_control"] and r["trajectory_end"] == r["steps"], "queue")


def assemble(mj, scene, r):
    if "priority" in r:
        return arrival_model(mj, scene, r)
    spec = mj.MjSpec.from_string(scene)
    for side, sign in (("left", 1), ("right", -1)):
        arm = mj.MjSpec.from_file(str(STOCK / "nero_arm.xml"))
        spec.option.integrator = arm.option.integrator
        spec.option.cone = arm.option.cone
        spec.option.impratio = arm.option.impratio
        frame = spec.worldbody.add_frame(
            pos=[0, sign * 0.45, 0.15], quat=[math.cos(math.pi / 4), 0, 0, sign * math.sin(math.pi / 4)]
        )
        spec.attach(arm, prefix=side + "_", frame=frame)
    spec.visual.global_.offwidth = 1280
    spec.visual.global_.offheight = 800
    m = spec.compile()
    if "bodies" in r:
        require(r["bodies"] == [m.body(i).name for i in range(m.nbody)], "body order")
        require(r["geoms"] == {str(i): m.body(m.geom_bodyid[i]).name for i in range(m.ngeom)}, "geom order")
    return m


def exposure(mj, m, d, frame, k):
    with mj.Renderer(m, 800, 1280) as view:
        view.update_scene(d, camera="feed_top")
        same("rgb", frame["rgb"], view.render(), k)
        view.enable_depth_rendering()
        same("depth", frame["depth"], view.render(), k)
    same("focal", frame["focal"], 400 / math.tan(math.radians(float(m.camera("feed_top").fovy[0])) / 2), k)


def integrate(mj, m, z, n, shots):
    d = mj.MjData(m)
    belt = m.geom("feed_belt").id
    require(m.flg_surfacevel and m.opt.timestep == 0.002, "drive options")
    require(z["hashes"].shape == ((n + BLOCK - 1) // BLOCK, 32), "segments")
    total = 0
    for start in range(0, n, BLOCK):
        rows = {key: [] for key in STATE}
        hits = {key: [] for key in CONTACT}
        for k in range(start, min(start + BLOCK, n)):
            rows["t"].append(d.time)
            for key in ("qpos", "qvel"):
                rows[key].append(getattr(d, key).copy())
            d.ctrl[:] = z["ctrl"][k]
            m.geom_surfacevel[belt, 0] = z["speed"][k]
            mj.mj_step(m, d)
            require(not d.warning.number.any(), f"{k}: warning")
            for key in ("xpos", "xquat", "actuator_force"):
                rows[key].append(getattr(d, key).copy())
            rows["warnings"].append(d.warning.number.copy())
            rows["niter"].append(d.solver_niter.max())
            if k % 5 == 0:
                same("curtain", z["distances"][k // 5], curtain(mj, m, d), k)
            if k in shots:
                header, frame = shots[k]
                require(header["t"] == d.time and header["geometry_t"] == d.time - 0.002, "exposure time")
                exposure(mj, m, d, frame, k)
            if d.ncon:
                total += d.ncon
                forces = np.empty((d.ncon, 6))
                for i in range(d.ncon):
                    mj.mj_contactForce(m, d, i, forces[i])
                hits["step"].append(np.full(d.ncon, k))
                hits["index"].append(np.arange(d.ncon))
                hits["force"].append(forces)
                for key in CONTACT:
                    if key not in ("step", "index", "force"):
                        hits[key].append(getattr(d.contact, key).copy())
        data = {key: np.asarray(v) for key, v in rows.items()}
        require(hits["step"], "empty contact block")
        data.update({"contact_" + key: np.concatenate(v) for key, v in hits.items()})
        require(segment(start, data) == z["hashes"][start // BLOCK].tobytes(), f"{start}: state/contact digest")
    for key in ("qpos", "qvel", "ctrl"):
        if "final_" + key in z:
            same(key, z["final_" + key], getattr(d, key), n)
    same("final_t", z["final_t"], d.time, n)
    return total


def verify(case):
    import mujoco as mj

    for row in read(ROOT / "research/nero.sha256", MANIFEST).decode().splitlines():
        pin, file = row.split()
        read(STOCK / file, pin)
    live = case == "online"
    arrival = case.startswith("a03/")
    if live:
        folder = LIVE
        r = json.loads(read(folder / "report.json", ONLINE))
        pins = r["files"]
        intent = json.loads(read(folder / "intent.json", pins["intent.json"]))
        plan = json.loads(read(FEED / "plan.json", PLAN))
        name = intent["case"]
        require(intent["plan"] == PLAN and intent["stock"] == MANIFEST and intent["xml"] == pins["scene.xml"], "intent")
        for file, pin in pins.items():
            if file.endswith(".png"):
                read(folder / file, pin)
        client(folder, r)
    else:
        tag, name = case.split("/")
        root = ARRIVE if arrival else PICK
        folder = root / name
        plan = json.loads(read(root / "plan.json", PINS[tag]))
        r = json.loads(read(folder / "report.json", PINS[case + "/report.json"]))
        pins = {"scene.xml": r["xml"], "trace.npz": r["trace"]}
        if arrival:
            pins["receipts.json"] = PINS[case + "/receipts.json"]
    require(plan["stock"] == MANIFEST and plan["mujoco"] == mj.__version__ == mj.mj_versionString(), "engine")
    require(plan["scenes"][name] == pins["scene.xml"], "scene")
    scene = read(folder / "scene.xml", pins["scene.xml"]).decode()
    m = assemble(mj, scene, r)
    n = r["steps"]
    raw = read(folder / "trace.npz", pins["trace.npz"])
    terminal(raw, arrival)
    clock(raw["t"], n)
    z, size = compact(raw, n)
    del raw
    receipts = json.loads(read(folder / "receipts.json", pins["receipts.json"])) if arrival or live else None
    timeline(z, r, plan["drives"][name], receipts)
    shots = {}
    lost = None
    if not arrival:
        stop = r["stop_sample"]
        for j, k in enumerate(z["sample_step"]):
            if k >= stop and (z["distances"][j, 0] >= 0).sum() < 5:
                lost = int(k)
                break
        for i, event in enumerate(r["events"], 1):
            k = event["geometry_step"]
            require(k % 5 == 0 and 0 <= k < n and k + 1 == event["trigger_step"] == event["delivery_step"], "trigger")
            file = f"shot{i}.json"
            header = json.loads(read(folder / file, pins[file] if live else PINS[case + "/" + file]))
            require(header["shot"] == event["shot"] == i and event["sha256"] == header["sha256"], "shot")
            receipt = header["receipt"]
            same("shot curtain", receipt["distances"], z["distances"][k // 5], k)
            require(receipt["status"] == ("lost" if lost is not None and k >= lost else "stopped"), "lost")
            if live:
                require(
                    receipts[k // 5] == {key: v for key, v in receipt.items() if key != "distances"}, "shot receipt"
                )
            shots[k] = (header, read(folder / f"shot{i}.npz", event["sha256"]))
        require(len(shots) == len(r["events"]) and max(shots) == n - 1, "last shot")
    contacts = integrate(mj, m, z, n, shots)
    total = sum(p.stat().st_size for p in folder.iterdir() if p.is_file())
    return dict(
        case=case,
        steps=n,
        contacts=contacts,
        shots=len(shots),
        lost=lost,
        status=r["status"],
        original=total,
        retained=total - (folder / "trace.npz").stat().st_size + size,
        root=hashlib.sha256(z["hashes"].tobytes()).hexdigest(),
    )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "case", choices=["online", *(key.removesuffix("/report.json") for key in PINS if key.endswith("/report.json"))]
    )
    case = parser.parse_args().case
    try:
        print(json.dumps(verify(case)))
    except (ValueError, KeyError, OSError, RuntimeError, ImportError) as exc:
        print(json.dumps({"case": case, "unverified": str(exc)}))
        raise SystemExit(1) from exc
