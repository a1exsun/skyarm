"""Reintegrate the original seven scenes. No replay or intervention in object state."""

import hashlib
import json
from pathlib import Path

import numpy as np

from sim import feed_sense, feed_trial, nero

SOURCE = Path("sim/out/feed_arrival/a01")
ROOT = Path("perception/out/arrival")
PLAN = "c7bce02ea4b170eaa384a91e0e53b0eb4b8f3973e181ace801381cb64fbe6cd1"


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def integrate(xml):
    station = nero.Station(xml)
    gate = feed_sense.StopGate()
    stop = None
    for step in range(3500):
        station.step()
        if station.data.warning.number.any():
            raise RuntimeError("physics warning")
        if step % 5 == 0:
            distances = feed_trial.sample(station.model, station.data)
            status = gate.update(distances)
            if stop is None and status not in feed_sense.MOVING:
                station.belt(0.0)
                stop = step
        if stop is not None and step - stop >= 375:
            break
    return station, stop, step, dict(status=gate.status, distances=distances.tolist())


def reference(station):
    data, model = station.data, station.model
    return [
        dict(
            center=data.xpos[i].tolist(),
            rotation=data.xmat[i].tolist(),
            size=model.geom(model.body(i).name).size.tolist(),
        )
        for i in range(model.nbody)
        if model.body(i).name.startswith("feed_")
    ]


def main():
    if digest(SOURCE / "plan.json") != PLAN:
        raise ValueError("unregistered plan")
    public = ROOT / "public"
    public.mkdir(parents=True)
    private = []
    for i, (name, expected) in enumerate(json.loads((SOURCE / "plan.json").read_text())["scenes"].items()):
        scene = SOURCE / name / "scene.xml"
        if digest(scene) != expected:
            raise ValueError("changed scene")
        station, stop, step, receipt = integrate(scene.read_text())
        frame = station.trigger("feed_top", 1280, 800)
        packet = public / f"{i:02}.npz"
        np.savez_compressed(packet, rgb=frame["rgb"], depth=frame["depth"], focal=frame["focal"])
        meta = packet.with_suffix(".json")
        meta.write_text(
            json.dumps(
                dict(sha256=digest(packet), shot=frame["shot"], t=frame["t"], geometry_t=step * 0.002, receipt=receipt),
                allow_nan=False,
            )
        )
        private.append(dict(name=name, xml=expected, stop=stop, step=step, meta=digest(meta), items=reference(station)))
        del station
    (ROOT / "sealed.json").write_text(json.dumps(private, allow_nan=False))


if __name__ == "__main__":
    main()
