"""Serial p03 acquisition. Only the private recorder handles scene provenance and parcel states."""

import io
import json
from pathlib import Path

import mujoco as m
import numpy as np

from sim import feed_sense, feed_trial, nero, nero_pick, nero_pick_layers, nero_trial

OUT = Path(__file__).resolve().parent / "out/nero_pick/p03"
PIN = "e892c6fe865d75ea8c821638f3983ea378a7cdb7f4f4fada1ccfc0860a38293a"


def save(path, raw):
    if sum(p.stat().st_size for p in OUT.rglob("*") if p.is_file()) + len(raw) > 149 * 2**20:
        raise ValueError("p03 capacity")
    with path.open("xb") as f:
        f.write(raw)


def record(path, obj):
    save(path, (json.dumps(obj, allow_nan=False, indent=1) + "\n").encode())


def observe(folder, station, gate, events):
    frame = station.trigger("feed_top", 1280, 800)
    k = gate.step - 1
    if k % gate.every:
        raise ValueError("unsynchronized curtain")
    receipt = gate.receipt() | dict(distances=gate.distances.tolist())
    path = folder / f"shot{frame['shot']}.npz"
    with io.BytesIO() as buf:
        np.savez_compressed(buf, rgb=frame["rgb"], depth=frame["depth"], focal=frame["focal"])
        save(path, buf.getbuffer())
    header = dict(
        shot=frame["shot"],
        sha256=feed_trial.digest(path),
        t=frame["t"],
        geometry_t=frame["t"] - gate.dt,
        receipt=receipt,
    )
    record(path.with_suffix(".json"), header)
    selection = nero_pick.review(frame["rgb"], frame["depth"], frame["focal"], receipt)
    events.append(
        dict(
            geometry_step=k,
            trigger_step=k + 1,
            delivery_step=k + 1,
            shot=frame["shot"],
            t=header["t"],
            geometry_t=header["geometry_t"],
            sha256=header["sha256"],
            selection=selection,
        )
    )
    return selection


def ranges(model, data):
    layers = nero_pick_layers
    d = np.full((2, len(layers.Z), len(layers.X)), -1.0)
    for i, sign in enumerate((-1, 1)):
        ray = np.array([0.0, -sign, 0.0])
        start = np.array([0.0, sign * layers.Y, 0.0])
        for j, z in enumerate(layers.Z):
            start[2] = z
            for lcol, x in enumerate(layers.X):
                start[0] = x
                r = m.mj_ray(model, data, start, ray, None, True, -1, None)
                if 0 <= r <= 2 * layers.Y:
                    d[i, j, lcol] = r
    return d


def sequence(park, stroke):
    extended = False
    for phase, q, opening, loaded in nero_pick.commands(park, stroke):
        if phase == "lower" and not extended:
            extended = True
            for _ in range(250):
                yield "observe", stroke[9], 0.0, True
        yield phase, q, opening, loaded


def run(folder, drive, withdraw):
    scene = folder / "scene.xml"
    station = nero.Station(scene.read_text())
    model, data = station.model, station.data
    gate = feed_sense.AdaptiveGate(**drive)
    log = {
        k: []
        for k in (
            "t",
            "layer_step",
            "ranges",
            "goal",
            "status",
            "speed",
            "phase",
            "ctrl",
            "qpos",
            "qvel",
            "xpos",
            "xquat",
            "actuator_force",
            "warnings",
            "niter",
            "sample_step",
            "distances",
        )
    }
    hit = {
        k: []
        for k in (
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
    }
    events = []
    report = dict(
        xml=feed_trial.digest(scene),
        drive=drive,
        events=events,
        first_control=None,
        bodies=[model.body(i).name for i in range(model.nbody)],
        geoms={str(i): model.body(model.geom_bodyid[i]).name for i in range(model.ngeom)},
        belt=model.geom("feed_belt").id,
    )

    with io.BytesIO() as buf:
        np.savez_compressed(
            buf,
            **{"option_" + key: getattr(model.opt, key) for key in dir(model.opt) if not key.startswith("_")},
            **{"dual_" + key: value for key, value in nero_trial.compiled(model).items()},
            **{"stock_" + key: value for key, value in nero_trial.compiled(station.arm).items()},
        )
        save(folder / "model.npz", buf.getbuffer())
    report.update(model=feed_trial.digest(folder / "model.npz"), lost_step=None)
    goal = np.zeros(model.nu)

    def step(phase):
        k = gate.step
        log["t"].append(data.time)
        log["goal"].append(goal.copy())
        log["phase"].append(phase)
        log["speed"].append(gate.speed)
        log["ctrl"].append(data.ctrl.copy())
        log["qpos"].append(data.qpos.copy())
        log["qvel"].append(data.qvel.copy())
        feed_trial.advance(station, gate)
        feed_trial.capture(model, data, k, log, hit)
        if k % gate.every == 0:
            log["status"].append(gate.status)
            if gate.status == "lost" and report["lost_step"] is None:
                report["lost_step"] = k
            log["sample_step"].append(k)
            log["distances"].append(gate.distances.copy())
        if data.warning.number.any():
            raise ValueError("solver warning")

    def side_sample():
        d = ranges(model, data)
        log["ranges"].append(d)
        log["layer_step"].append(gate.step - 1)
        return d

    def attempt():
        for k in range(3746):
            step("feed")
            if gate.zero is not None and k - gate.zero >= 375:
                break
        report.update(stop_sample=gate.zero, brake_sample=gate.brake)
        selected = observe(folder, station, gate, events)
        initial = side_sample()
        checks, solution = nero_pick.plan_extended(selected)
        report["reach"] = checks
        if solution is None:
            return "rejected" if selected["reasons"] else "unreachable"
        side, park, stroke = solution
        report.update(side=side, first_control=gate.step)
        p = selected["pose"]
        watch = nero_pick_layers.Watch((p["x"], p["y"]), p["width"])
        last_point = watch.sample(gate.step - 1, "feed", gate.speed, gate.status, gate.distances, initial, 0.0)
        report.update(events_side=watch.events, signal=None, withdraw_step=None, withdraw=withdraw)
        for phase, q, opening, loaded in sequence(park, stroke):
            if phase == "lower" and report["signal"]:
                return "stopped"
            goal[station.drives[side]] = np.append(q, opening)
            if withdraw and phase == "observe":
                if report["withdraw_step"] is None:
                    report["withdraw_step"] = gate.step
                finger = data.joint(f"{side}_gripper_joint1")
                opening = float(finger.qpos[0] + 0.01 * finger.qvel[0])
            station.command(side, q, opening)
            step(phase)
            fingers = [data.joint(f"{side}_gripper_joint{i}").qpos[0] for i in (1, 2)]
            force = float(data.actuator(f"{side}_gripper").force[0])
            issue = nero_pick.alarm(station.encoders(side), fingers, force, q, p["width"], loaded)
            k = gate.step - 1
            if issue and report["signal"] is None:
                report["signal"] = dict(
                    step=k,
                    delivery=k + 1,
                    reason=issue,
                    last_point=last_point,
                    point_step=watch.last,
                    gap=float(fingers[0] - fingers[1]),
                    force=force,
                )
            if k % gate.every == 0:
                last_point = watch.sample(
                    k, phase, gate.speed, gate.status, gate.distances, side_sample(), float(fingers[0] - fingers[1])
                )
                report.update(
                    latch=watch.latch,
                    empty=watch.empty,
                    back=watch.back,
                    opened=watch.opened,
                    high=watch.high,
                    rest_samples=len(watch.rest),
                )
            if issue and phase != "observe":
                return "stopped"
        final = observe(folder, station, gate, events)
        return "review" if watch.review(nero_pick.return_centers(selected, final)) else "manual"

    try:
        report["status"] = attempt()
    except Exception as exc:
        report.update(status="interrupted", error=repr(exc))
        raise
    finally:
        arrays = {k: np.array(v) for k, v in log.items()} | {"contact_" + k: np.array(v) for k, v in hit.items()}
        arrays.update(final_qpos=data.qpos, final_qvel=data.qvel, final_t=data.time)
        with io.BytesIO() as buf:
            np.savez_compressed(buf, **arrays)
            save(folder / "trace.npz", buf.getbuffer())
        report.update(
            trace=feed_trial.digest(folder / "trace.npz"), steps=gate.step, warnings=data.warning.number.tolist()
        )
        record(folder / "report.json", report)
        print(folder.name, report["status"], gate.step, flush=True)


def main():
    source = OUT.parent / "p02"
    if feed_trial.digest(source / "plan.json") != PIN:
        raise ValueError("p02 manifest")
    prior = json.loads((source / "plan.json").read_text())
    if prior["mujoco"] != m.__version__ or prior["stock"] != nero.MANIFEST:
        raise ValueError("stock mismatch")
    OUT.mkdir(parents=True)
    trials = {}
    for name in ("cube", "offset", "edge", "fresh", "pair", "withdraw"):
        original = "cube" if name == "withdraw" else name
        scene = source / original / "scene.xml"
        if feed_trial.digest(scene) != prior["scenes"][original]:
            raise ValueError("changed scene")
        (OUT / name).mkdir()
        save(OUT / name / "scene.xml", scene.read_bytes())
        trials[name] = dict(drive=prior["drives"][original], withdraw=name == "withdraw")
    files = (
        __file__,
        nero_pick_layers.__file__,
        nero_pick.__file__,
        nero_trial.__file__,
        nero.__file__,
        feed_trial.__file__,
        feed_sense.__file__,
    )
    record(
        OUT / "plan.json",
        dict(
            p02=PIN,
            trials=trials,
            source={p.name: feed_trial.digest(p) for p in map(Path, files)},
            x=nero_pick_layers.X.tolist(),
            y=nero_pick_layers.Y,
            z=nero_pick_layers.Z.tolist(),
        ),
    )
    for name, trial in trials.items():
        run(OUT / name, **trial)


if __name__ == "__main__":
    main()
