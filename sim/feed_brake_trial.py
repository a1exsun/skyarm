"""K05 isolated one-way braking trial. Requires separate dynamic authorization."""

import hashlib
import io
import json
from pathlib import Path

import numpy as np

from sim import feed_brake as brake
from sim import feed_isolated_trial as base

ROOT = Path(__file__).resolve().parent / "out/feed_pair/k05"


def save(name, arrays):
    with io.BytesIO() as buf:
        np.savez_compressed(buf, **arrays)
        if sum(f.stat().st_size for f in ROOT.iterdir()) + buf.tell() > 508 * 2**20:
            raise ValueError("evidence budget")
        with (ROOT / name).open("xb") as stream:
            stream.write(buf.getbuffer())


class World(base.World):
    def __init__(self):
        model, groups = base.build()
        self.cell = base.joint.Cell(model)
        self.grid = base.plant.origins()
        self.ids = np.array([model.geom(g).id for group in groups for g in group])
        self.channels = np.array([lane for lane, group in zip(base.tail.LANES, groups, strict=True) for _ in group])
        self.k = 0
        self.events = []
        self.latched = False
        self.reset_log()
        ROOT.mkdir(parents=True)
        save(
            "model.npz",
            base.tr.nero_trial.compiled(model)
            | dict(
                qpos0=model.qpos0,
                name_geom=np.array([model.geom(i).name or model.body(b).name for i, b in enumerate(model.geom_bodyid)]),
                site_pos=model.site_pos,
                site_size=model.site_size,
                site_bodyid=model.site_bodyid,
                sensor_objid=model.sensor_objid,
                sensor_type=model.sensor_type,
                grid=self.grid,
                ids=self.ids,
                channels=self.channels,
                iterations=model.opt.iterations,
            ),
        )

    def flush(self):
        if not self.log["t"]:
            return
        save(
            f"steps_{self.k:06d}.npz",
            {key: np.asarray(value) for key, value in self.log.items()}
            | {"contact_" + key: np.asarray(value) for key, value in self.hit.items()},
        )
        self.reset_log()

    def photo(self, receipt, click):
        frame = self.cell.trigger("feed_top", 1280, 800)
        save(f"frame{self.cell.shots}.npz", frame)
        view = base.planner.observe(frame, receipt, self.k - 1, click)
        self.events.append(dict(k=self.k - 1, view=view))
        return view

    def finish(self, error):
        data = self.cell.data
        save(
            "final.npz",
            dict(t=data.time, qpos=data.qpos, qvel=data.qvel, ctrl=data.ctrl, qacc_warmstart=data.qacc_warmstart),
        )
        self.flush()
        files = [*ROOT.iterdir(), Path(__file__), Path(__file__).with_name("FEED_BRAKE.md")]
        files.extend(
            Path(module.__file__)
            for module in (
                base,
                brake,
                base.p,
                base.plant,
                base.dock,
                base.tail,
                base.upstream,
                base.inlet,
                base.feed_trial,
                base.idx,
                base.planner,
                base.joint,
                base.tr,
                base.joint.nero,
                base.planner.press,
                base.planner.feed_read,
                base.planner.top_read,
            )
        )
        report = dict(
            steps=self.k,
            error=error,
            events=self.events,
            mujoco=base.m.__version__,
            sha256={path.name: hashlib.sha256(path.read_bytes()).hexdigest() for path in files},
        )
        with (ROOT / "report.json").open("x") as f:
            json.dump(report, f, allow_nan=False)

    def tick(self, arm, position, lane, feed=0.0, speed=0.0):
        enc = super().tick(arm, position, lane, feed, speed)
        self.enc = enc
        self.command = (arm.copy(), position, lane, feed, speed)
        if lane == "B" and speed > 0 and not self.latched and brake.unsupported(enc[35], enc[38]):
            self.events.append(dict(k=self.k - 1, alarm="low deck load"))
            raise ValueError("low deck load")
        return enc

    def stop(self, reason):
        self.latched = True
        base.dock.parked(self.enc[:30])
        if not base.idx.aligned("B", self.enc):
            raise ValueError("moving lock")
        phase = next((e["phase"] for e in reversed(self.events) if "phase" in e), None)
        arm, position, lane, feed, speed = self.command
        curve = brake.schedule(reason, phase, lane, feed, speed)
        self.events.append(dict(k=self.k, phase="brake", lane=lane))
        if (self.k - 1) % 10 == 0:
            self.monitor()
        for j, value in enumerate(curve):
            if j == brake.DURATION:
                self.events.append(dict(k=self.k, phase="hold", lane=lane))
            enc = self.tick(arm, position, lane, speed=value)
            base.dock.parked(enc[:30])
            if not base.idx.aligned(lane, enc):
                raise ValueError("moving lock")
            if (self.k - 1) % 10 == 0:
                self.monitor()
            if brake.unsupported(enc[35], enc[38]):
                self.events.append(dict(k=self.k - 1, alarm="low deck load"))

    def monitor(self):
        force, hits = base.p.readings(self.enc, self.ranges)
        base.p.inventory(force, hits, ("C",), "B")
        line = hits[1]
        cols = np.flatnonzero(line.any(axis=1))
        matched = bool(len(cols) and line[cols].all() and (np.diff(cols) == 1).all())
        self.events.append(dict(k=self.k - 1, matched=matched))


def run():
    world = World()
    error = None
    try:
        rest = base.planner.home(base.planner.press.Arm())
        base.deliver(world, "C", base.arrive(world, rest, "C"))
        base.meter(world, rest)
        base.deliver(world, "B", base.arrive(world, rest, "B"))
    except Exception as exc:
        error = [world.k, type(exc).__name__, str(exc)]
        if type(exc) is ValueError and str(exc) in brake.REASONS and world.command[2] == "B":
            try:
                world.stop(str(exc))
            except Exception as secondary:
                world.events.append(dict(k=world.k, secondary=[type(secondary).__name__, str(secondary)]))
        raise
    finally:
        world.finish(error)
