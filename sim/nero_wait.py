"""w01 development only. A stationary rack, one printed arrival and repeated public observations."""

import json
import time
from pathlib import Path

import numpy as np

from sim import feed_transfer, feed_transfer_trial, feed_trial
from sim import nero_index as idx
from sim import nero_integrated as planner
from sim import nero_integrated_trial as prior
from sim import nero_operator as operator
from sim import nero_printed as printed
from sim import nero_printed_trial as trial
from sim import nero_transfer as tr

OUT = Path(__file__).resolve().parent / "out/nero_wait/w01/turn/trial"
OFFSETS = (0, 2500, 15000, 45000, 89500)
MIB = 2**20


def room(size):
    return size + 40 * MIB < 200 * MIB


def drift(ref, reading, d0, d):
    if not operator.unchanged(d0, d):
        fault = "curtain"
    else:
        fault = None
    delta = float(np.max(abs(d - d0))) if d0.shape == d.shape and np.isfinite(d).all() else None
    bounds = np.asarray(reading.get("bounds"))
    if bounds.shape != (4,) or bounds.dtype.kind not in "fi" or not np.isfinite(bounds).all():
        return delta, None, "missing bounds"
    error = float(np.max(abs(bounds - ref["bounds"])))
    if error > 1e-9 or ref.keys() != reading.keys() or any(ref[key] != reading[key] for key in ref if key != "bounds"):
        fault = fault or "receipt"
    return delta, error, fault


def pixels(a, b):
    if a is None or b is None:
        return dict(same=False, reason="missing image")
    rgb = int(np.count_nonzero(np.any(a["rgb"] != b["rgb"], axis=2)))
    depth = int(np.count_nonzero(a["depth"] != b["depth"]))
    finite = bool(np.isfinite(a["depth"]).all() and np.isfinite(b["depth"]).all())
    calibration = a["camera"] == b["camera"] and a["focal"] == b["focal"]
    return dict(
        same=bool(finite and calibration and not rgb and not depth),
        rgb_pixels=rgb,
        depth_pixels=depth,
        calibration=calibration,
        max_depth_m=float(np.max(abs(a["depth"] - b["depth"]))) if finite else None,
    )


def match(first, obs):
    ref = first["result"]
    now = obs["result"]
    checks = {key: pixels(first[key], obs[key]) for key in ("wide", "narrow")}
    checks["pose"] = bool(ref["pose"] is not None and ref["pose"] == now["pose"])
    checks["associated"] = all(ref.get(key) == now.get(key) for key in ("lens", "associated", "reasons", "inside"))
    for field in ("read", "wide"):
        a, b = ref.get(field, {}), now.get(field, {})
        if field == "wide":
            a, b = a.get("read", {}), b.get("read", {})
        checks[field + "_codes"] = bool(a and b and all(a[k] == b[k] for k in ("codes", "errors", "texts", "status")))
    checks["same"] = all(value["same"] if isinstance(value, dict) else value for value in checks.values())
    return checks


def block(folder, trace, end):
    before = time.perf_counter()
    trace.flush(end)
    elapsed = time.perf_counter() - before
    start, stop, blob = trace.blocks.pop()
    name = f"trace_{start:06d}.npz"
    tr.write(folder, name, blob)
    return dict(start=start, end=stop, file=name, size=len(blob), compress_s=elapsed)


def run():
    folder = OUT
    folder.mkdir(parents=True)
    initial, model = trial.build(1)
    station = prior.Cell(model)
    data = station.data
    command = np.r_[planner.home(planner.press.Arm()), 0.0]
    gate = feed_transfer.Gate()
    trace = operator.Trace()
    tr.write(folder, "initial.xml", initial.encode())
    tr.write(folder, "rack.xml", idx.scene().encode())
    tr.save(
        folder,
        "model.npz",
        tr.nero_trial.compiled(model)
        | dict(qpos0=model.qpos0, sensor_type=model.sensor_type, sensor_objid=model.sensor_objid),
    )
    receipts = []
    shots = []
    blocks = []
    first = None
    fault = None
    problem = None
    anchor = None
    ranges = None
    max_d = max_b = 0.0
    tick = time.perf_counter()
    for k in range(3581 + OFFSETS[-1]):
        log = trace.log
        data.ctrl[:] = command
        for key, value in (
            ("t", data.time),
            ("ns", time.monotonic_ns()),
            ("feed", gate.speed),
            ("speed", np.zeros(5)),
            ("goal", np.zeros(16)),
            ("carry", 0.0),
        ):
            log[key].append(value)
        for key in ("qpos", "qvel", "ctrl", "qacc_warmstart"):
            log[key].append(getattr(data, key).copy())
        receipt = feed_transfer_trial.advance(station, gate)
        feed_trial.capture(model, data, k, log, trace.hit)
        log["sensordata"].append(data.sensordata.copy())
        if k % 25 == 0:
            ranges = idx.curtain(model, data, data.sensordata[0])
            trace.ranges.append(ranges)
        try:
            parked, occupied = idx.observation(data.sensordata, ranges)
            if not parked or occupied.any() or not idx.aligned("C", data.sensordata):
                problem = "station moved or occupied"
        except ValueError as exc:
            problem = str(exc)
        if data.warning.number.any():
            problem = "solver warning"
        if k % 10 == 0:
            trace.distances.append(gate.distances)
            receipts.append(receipt)
            if gate.zero is not None and k >= gate.zero + 380:
                offset = k - gate.zero - 380
                if offset == 0:
                    anchor = gate.distances.copy()
                    if receipt["status"] != "stopped":
                        problem = "arrival not stopped"
                if not problem:
                    d, b, reason = drift(first["receipt"] if first else receipt, receipt, anchor, gate.distances)
                    max_d = max(max_d, d or 0.0)
                    max_b = max(max_b, b or 0.0)
                    if reason:
                        fault = fault or [k, reason]
                    if offset in OFFSETS:
                        obs = printed.expose(station.trigger, receipt, k)
                        if first is None:
                            first = obs
                        comparison = match(first, obs)
                        if not comparison["same"]:
                            fault = fault or [k, "optical change"]
                        for key in ("wide", "narrow"):
                            frame = obs[key]
                            if frame is not None:
                                tr.save(folder, f"frame{frame['shot']}.npz", frame)
                        shots.append(
                            dict(
                                step=k,
                                offset=offset,
                                result=obs["result"],
                                timing=obs["timing"],
                                comparison=comparison,
                                peak_m=max_d,
                                bounds_m=max_b,
                                elapsed_s=time.perf_counter() - tick,
                            )
                        )
                        print(k, offset, comparison, max_d, max_b, flush=True)
        end = k + 1
        if end % 500 == 0:
            blocks.append(block(folder, trace, end))
            if sum(p.stat().st_size for p in folder.iterdir()) >= 155 * MIB:
                problem = "storage reserve"
        if problem or (first and k - first["step"] == OFFSETS[-1]):
            break
    else:
        problem = "arrival timeout"
    if trace.start != end:
        blocks.append(block(folder, trace, end))
    tr.write(folder, "receipts.json", json.dumps(receipts, allow_nan=False).encode())
    tr.save(
        folder,
        "final.npz",
        dict(
            t=data.time,
            qpos=data.qpos,
            qvel=data.qvel,
            ctrl=data.ctrl,
            qacc_warmstart=data.qacc_warmstart,
            surfacevel=model.geom_surfacevel,
            warnings=data.warning.number,
        ),
    )
    sources = [
        Path(__file__),
        *(
            Path(module.__file__)
            for module in (
                operator,
                trial,
                prior,
                idx,
                planner,
                printed,
                printed.feed_read,
                printed.top_read,
                feed_transfer,
                feed_transfer_trial,
                feed_trial,
                tr,
            )
        ),
    ]
    report = dict(
        development=True,
        fixture=1,
        steps=end,
        problem=problem,
        first_fault=fault,
        shots=shots,
        blocks=blocks,
        mujoco=trial.m.__version__,
        elapsed_s=time.perf_counter() - tick,
        sha256={p.name: tr.digest(p) for p in [*sources, *folder.iterdir()]},
    )
    tr.write(folder, "report.json", json.dumps(report, allow_nan=False, indent=1).encode())
    size = sum(p.stat().st_size for p in folder.iterdir())
    print(end, problem, fault, size, room(size))


if __name__ == "__main__":
    run()
