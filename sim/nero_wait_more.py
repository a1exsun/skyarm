"""w01 fixed continuation after the sealed turn trial. No gateway or operator requests."""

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
from sim import nero_wait as wait

ROOT = wait.OUT.parent.parent
OFFSETS = wait.OFFSETS
MIB = wait.MIB
ORDER = (("single", 0), ("conflict", 2), ("blank", 3))
TURN = "45036dafd9444c6d0790994f1f9ace5d78213335ad31acefef0a7d5c3d974036"


def check(report, fixture, size):
    if not wait.room(size):
        raise ValueError("insufficient storage reserve")
    shots = report["shots"]
    if (
        report["fixture"] != fixture
        or report["problem"] is not None
        or tuple(shot["offset"] for shot in shots) != OFFSETS
        or any(shot["step"] != shots[0]["step"] + shot["offset"] for shot in shots)
        or report["steps"] != shots[-1]["step"] + 1
    ):
        raise ValueError("incomplete wait")


def verify(folder, fixture):
    path = folder / "report.json"
    if fixture == 1 and tr.digest(path) != TURN:
        raise ValueError("changed first report")
    report = json.loads(path.read_text())
    recorded = {k: v for k, v in report["sha256"].items() if not k.endswith(".py")}
    if {p.name for p in folder.iterdir()} != set(recorded) | {"report.json"}:
        raise ValueError("unexpected evidence set")
    for name, digest in recorded.items():
        if tr.digest(folder / name) != digest:
            raise ValueError("changed evidence")
    size = sum(p.stat().st_size for p in folder.iterdir())
    check(report, fixture, size)
    return size


def next_case(index, existing):
    if (
        type(index) is not int
        or index not in range(len(ORDER))
        or set(existing) != {"turn", *(name for name, _ in ORDER[:index])}
    ):
        raise ValueError("unexpected order or occupied output")
    return ORDER[index]


def run(index):
    name, fixture = next_case(index, [p.name for p in ROOT.iterdir() if p.is_dir()])
    previous, expected = ("turn", 1) if index == 0 else ORDER[index - 1]
    verify(ROOT / previous / "trial", expected)
    folder = ROOT / name / "trial"
    folder.mkdir(parents=True)
    initial, model = trial.build(fixture)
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
                    d, b, reason = wait.drift(first["receipt"] if first else receipt, receipt, anchor, gate.distances)
                    max_d = max(max_d, d or 0.0)
                    max_b = max(max_b, b or 0.0)
                    if reason:
                        fault = fault or [k, reason]
                    if offset in OFFSETS:
                        obs = printed.expose(station.trigger, receipt, k)
                        if first is None:
                            first = obs
                        comparison = wait.match(first, obs)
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
            blocks.append(wait.block(folder, trace, end))
            if sum(p.stat().st_size for p in folder.iterdir()) >= 155 * MIB:
                problem = "storage reserve"
        if problem or (first and k - first["step"] == OFFSETS[-1]):
            break
    else:
        problem = "arrival timeout"
    if trace.start != end:
        blocks.append(wait.block(folder, trace, end))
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
        Path(wait.__file__),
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
        fixture=fixture,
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
    size = verify(folder, fixture)
    print(name, end, problem, fault, size, wait.room(size), flush=True)


if __name__ == "__main__":
    for index in range(len(ORDER)):
        run(index)
