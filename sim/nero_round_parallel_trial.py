"""r02 one-shot acquisition. The motion module receives public samples only."""

import json
from pathlib import Path

import numpy as np

from perception import decoder
from sim import feed_cell, feed_sense, feed_trial, nero
from sim import nero_round_motion as motion
from sim import nero_round_parallel as parallel
from sim import nero_round_trial as original
from sim import nero_transfer as tr

OUT = Path(__file__).resolve().parent / "out/nero_round/r02/trial"


def run():
    folder = OUT
    folder.mkdir(parents=True)
    initial, xml, station, cruise = original.build()
    model, data = station.model, station.data
    gate = feed_sense.AdaptiveGate(cruise=cruise)
    receiver = model.geom("receive_C").id
    tr.write(folder, "initial.xml", initial.encode())
    tr.write(folder, "scene.xml", xml.encode())
    tr.save(folder, "model.npz", tr.nero_trial.compiled(model) | dict(qpos0=model.qpos0))
    log = {
        k: []
        for k in (
            "t feed speed goal carry qpos qvel ctrl qacc_warmstart xpos xquat actuator_force niter warnings"
        ).split()
    }
    hit = {k: [] for k in "step index geom flex elem vert dist pos frame force friction solref solimp".split()}
    receipts = []
    distances = []
    phases = {}
    certificate = None
    error = scan = pose = path = base = None
    rest = motion.home(motion.press.Arm())
    for k in range(21000):
        try:
            if path is None:
                goal, command, carry, speed = np.zeros(16), rest, 0.0, 0.0
            else:
                row = path[k - base]
                goal, command, carry, speed = row[:16], row[16:32], row[32], row[33]
            data.ctrl[:] = command
            model.geom_surfacevel[receiver, 0] = speed
            log["t"].append(data.time)
            log["speed"].append(speed)
            log["feed"].append(gate.speed)
            log["goal"].append(goal)
            log["carry"].append(carry)
            for key in ("qpos", "qvel", "ctrl", "qacc_warmstart"):
                log[key].append(getattr(data, key).copy())
            if path is None:
                receipt = feed_trial.advance(station, gate)
                if k % 5 == 0:
                    receipts.append(receipt)
                    distances.append(gate.distances)
            else:
                station.step()
            feed_trial.capture(model, data, k, log, hit)
            if data.warning.number.any():
                raise ValueError("solver warning")
            if path is not None:
                if k + 1 == phases["stop"][1]:
                    break
                continue
            if gate.zero is None or k - gate.zero != 375:
                continue
            base = k + 1
            phases["feed"] = [0, base]
            frame = station.trigger("feed_top", 1280, 800)
            tr.save(folder, "frame.npz", frame | dict(geometry_step=k))
            scan = decoder.decode(frame["rgb"], frame["shot"], frame["camera"])
            pose = motion.observe(frame, k, receipt, distances[-26:]).tolist()
            stages, path, certificate = parallel.checked(pose)
            phases.update({name: [base + a, base + b] for name, (a, b) in stages.items()})
        except (ValueError, RuntimeError) as exc:
            error = [k, str(exc)]
            break
    else:
        error = [k, "timeout"]
    arrays = {key: np.asarray(value) for key, value in log.items()}
    arrays.update({"contact_" + key: np.asarray(value) for key, value in hit.items()})
    arrays.update(
        distances=np.asarray(distances),
        final_t=data.time,
        final_ctrl=data.ctrl,
        final_qpos=data.qpos,
        final_qvel=data.qvel,
        final_qacc_warmstart=data.qacc_warmstart,
    )
    tr.save(folder, "trace.npz", arrays)
    tr.write(folder, "receipts.json", json.dumps(receipts, allow_nan=False).encode())
    sources = [
        Path(__file__),
        Path(__file__).with_name("nero_integrated.py"),
        Path(tr.nero_trial.__file__),
        nero.stock(),
        *(
            Path(module.__file__)
            for module in (
                parallel,
                parallel.yaw,
                original,
                motion,
                motion.drum,
                motion.press,
                feed_cell,
                feed_sense,
                feed_trial,
                nero,
                tr,
                decoder,
            )
        ),
    ]
    report = dict(
        certificate=certificate,
        steps=len(log["t"]),
        error=error,
        phases=phases,
        pose=pose,
        scan=scan,
        receiver=receiver,
        cruise=cruise,
        geoms=[model.geom(i).name or model.body(b).name for i, b in enumerate(model.geom_bodyid)],
        sha256={p.name: tr.digest(p) for p in [*sources, *folder.iterdir()]},
    )
    tr.write(folder, "report.json", json.dumps(report, allow_nan=False, indent=1).encode())
    print(report["steps"], error)


if __name__ == "__main__":
    run()
