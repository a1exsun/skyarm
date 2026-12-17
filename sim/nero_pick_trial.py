"""Serial p02 acquisition. Only the private recorder handles scene provenance and parcel states."""

import io
import json
from pathlib import Path

import mujoco as m
import numpy as np

from sim import feed_cell, feed_sense, feed_trial, nero, nero_pick, nero_trial

OUT = Path(__file__).resolve().parent / "out/nero_pick/p02"
PIN = "a913f743995cd41c7a3a971c0f031c62285eafdd50a889af026d2697e9fe5cef"


def save(path, raw):
    if sum(p.stat().st_size for p in OUT.rglob("*") if p.is_file()) + len(raw) > 299 * 2**20:
        raise ValueError("p02 capacity")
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


def run(folder, drive):
    scene = folder / "scene.xml"
    station = nero.Station(scene.read_text())
    model, data = station.model, station.data
    gate = feed_sense.AdaptiveGate(**drive)
    log = {
        k: []
        for k in (
            "t",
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

    def attempt():
        for k in range(3746):
            step("feed")
            if gate.zero is not None and k - gate.zero >= 375:
                break
        report.update(stop_sample=gate.zero, brake_sample=gate.brake)
        selected = observe(folder, station, gate, events)
        checks, solution = nero_pick.plan_extended(selected)
        report["reach"] = checks
        if solution is None:
            return "rejected" if selected["reasons"] else "unreachable"
        side, park, stroke = solution
        report.update(side=side, first_control=gate.step)
        session = events[0]["sha256"]
        watch = feed_sense.ReturnWatch(
            session, gate.step - 1, events[0]["shot"], selected["pose"]["width"], gate.receipt(), gate.distances
        )
        if watch.reason:
            report["watch_reason"] = watch.reason
            report["first_control"] = None
            return "manual"
        for phase, q, opening, loaded in nero_pick.commands(park, stroke):
            goal[station.drives[side]] = np.append(q, opening)
            station.command(side, q, opening)
            step(phase)
            fingers = [data.joint(f"{side}_gripper_joint{i}").qpos[0] for i in (1, 2)]
            force = data.actuator(f"{side}_gripper").force[0]
            fault = nero_pick.alarm(station.encoders(side), fingers, force, q, selected["pose"]["width"], loaded)
            k = gate.step - 1
            if k % gate.every == 0:
                watch.observe(
                    session,
                    k,
                    phase,
                    gate.receipt(),
                    gate.distances,
                    float(fingers[0] - fingers[1]),
                    float(force),
                    fault is None,
                )
                if phase == "rest" and watch.status == "watching":
                    watch.request()
                report.update(
                    watch_reason=watch.reason,
                    returned_step=watch.returned_at,
                    watch_lost_step=watch.lost_at,
                    opened=watch.opened,
                )
            if fault:
                return fault
        final = observe(folder, station, gate, events)
        event = events[-1]
        state = watch.review(
            session,
            event["geometry_step"],
            event["shot"],
            event["t"],
            event["geometry_t"],
            nero_pick.return_centers(selected, final),
        )
        report.update(watch_reason=watch.reason, watch_status=state, samples=len(watch.samples))
        return "reviewed" if state == "review" else "review_rejected"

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
    source = feed_trial.OUT / "a03"
    if feed_trial.digest(source / "plan.json") != PIN:
        raise ValueError("a03 manifest")
    plan = json.loads((source / "plan.json").read_text())
    OUT.mkdir(parents=True)
    drives = {}
    for name in ("cube", "offset", "edge"):
        scene = source / name / "scene.xml"
        if feed_trial.digest(scene) != plan["scenes"][name]:
            raise ValueError("a03 scene")
        (OUT / name).mkdir()
        save(OUT / name / "scene.xml", scene.read_bytes())
        drives[name] = plan["drives"][name]
    (OUT / "fresh").mkdir()
    seed = 27182819
    kinds = ("probe",)
    save(OUT / "fresh/scene.xml", feed_cell.build(seed, kinds, material="parcel_v2").encode())
    drives["fresh"] = dict(target=0.0, cruise=feed_cell.layout(seed, kinds)[0])
    prior = OUT.parent / "p01/plan.json"
    if feed_trial.digest(prior) != "d8767ac9d4b2fafe161158cb2ace1d0d85d072fcc8a188b0e59bd03210488905":
        raise ValueError("p01 manifest")
    old = json.loads(prior.read_text())
    for name, drive in drives.items():
        if drive != old["drives"][name] or feed_trial.digest(OUT / name / "scene.xml") != old["scenes"][name]:
            raise ValueError("changed p01 input")
    (OUT / "pair").mkdir()
    save(OUT / "pair/scene.xml", (source / "pair/scene.xml").read_bytes())
    if feed_trial.digest(OUT / "pair/scene.xml") != plan["scenes"]["pair"]:
        raise ValueError("changed neighbor input")
    drives["pair"] = plan["drives"]["pair"]
    record(
        OUT / "plan.json",
        dict(
            stock=nero.MANIFEST,
            mujoco=m.__version__,
            a03=PIN,
            seed=seed,
            drives=drives,
            scenes={name: feed_trial.digest(OUT / name / "scene.xml") for name in drives},
            source={
                p.name: feed_trial.digest(p)
                for p in map(
                    Path,
                    (
                        __file__,
                        nero_pick.__file__,
                        nero_trial.__file__,
                        nero.__file__,
                        feed_trial.__file__,
                        feed_cell.__file__,
                        feed_sense.__file__,
                    ),
                )
            },
        ),
    )
    for name, drive in drives.items():
        run(OUT / name, drive)


if __name__ == "__main__":
    main()
