"""k04 single-world development sequence. Run only in an assigned exclusive slot."""

import hashlib
import io
import json
from pathlib import Path
from xml.etree import ElementTree as ET

import mujoco as m
import numpy as np

from sim import feed_dock as dock
from sim import feed_dock_trial as plant
from sim import feed_pair as p
from sim import feed_tail as tail
from sim import feed_transfer as inlet
from sim import feed_transfer_trial as upstream
from sim import feed_trial
from sim import nero_index as idx
from sim import nero_integrated as planner
from sim import nero_integrated_trial as joint
from sim import nero_transfer as tr

ROOT = Path(__file__).resolve().parent / "out/feed_pair/k04"
BLOCK = 1000


def build():
    source = ET.fromstring(upstream.scene(*upstream.CASES[0])).find("worldbody/body")
    pos = np.fromstring(source.get("pos"), sep=" ")
    quat = np.fromstring(source.get("quat"), sep=" ")
    spec = idx.spec()
    parcel = spec.body("feed_000")
    parcel.pos = pos
    parcel.quat = quat
    follower = spec.worldbody.add_body(name="feed_001", pos=pos - [1.60, 0, 0], quat=quat)
    follower.add_freejoint(name="feed_001_free")
    follower.add_geom(
        name="feed_001",
        type=m.mjtGeom.mjGEOM_BOX,
        size=[0.03] * 3,
        mass=0.18,
        friction=[0.52, 0.003, 0.0001],
        priority=1,
        solref=[0.004, 1],
    )
    spec.worldbody.add_camera(name="feed_top", pos=[0, 0, 1.4], fovy=45)
    rack = spec.body("receiver_rack")
    groups = []
    for lane, y in zip(idx.LANES, idx.OFFSETS, strict=True):
        parts = list(dock.spans(lane))
        length = sum(part[2] for part in parts)
        group = ["receive_" + lane]
        for i, (x, z, w, a) in enumerate(parts):
            name = f"grade_{lane}_{i}"
            plant.plate(rack, name, x, y, z, w, a, 132 * w / length)
            group.append(name)
        end = tail.outlet(lane)
        h = tail.level(lane)
        support = spec.worldbody.add_body(name="stand_" + lane)
        plant.plate(support, "fixed_" + lane, (dock.ENTRY + end) / 2, 0, h, end - dock.ENTRY, 0, 0)
        groups.append(group + ["fixed_" + lane])
        for zone, body, start, stop, cy, cz, half in (
            ("deck", rack, 0.11, tail.DOCK, y, h / 2, abs(h) / 2 + 0.02),
            ("exit", rack, tail.DOCK - 0.1, tail.DOCK, y, h, 0.02),
            ("entry", support, dock.ENTRY, dock.ENTRY + 0.1, 0, h, 0.02),
            ("slot", support, dock.ENTRY, dock.ENTRY + 0.86, 0, h, 0.02),
            ("full", support, dock.ENTRY, end, 0, h, 0.02),
        ):
            key = zone + "_" + lane
            body.add_site(
                name=key,
                type=m.mjtGeom.mjGEOM_BOX,
                pos=[(start + stop) / 2, cy, cz],
                size=[(stop - start) / 2 + 0.0001, 0.2701, half],
                rgba=[0, 0, 0, 0],
            )
            spec.add_sensor(name=key, type=m.mjtSensor.mjSENS_TOUCH, objtype=m.mjtObj.mjOBJ_SITE, objname=key)
    model = spec.compile()
    ref = idx.spec().compile()
    idx.validate(ref)
    if (model.njnt, model.neq, model.nsensordata, model.opt.timestep) != (21, 2, 55, 0.002):
        raise ValueError("paired assembly")
    for attr in (
        "actuator_gainprm",
        "actuator_biasprm",
        "actuator_gear",
        "actuator_ctrlrange",
        "actuator_forcerange",
        "actuator_trntype",
        "actuator_forcelimited",
        "actuator_ctrllimited",
    ):
        np.testing.assert_array_equal(getattr(model, attr), getattr(ref, attr))
    for motor in range(model.nu):
        if model.joint(model.actuator_trnid[motor, 0]).name != ref.joint(ref.actuator_trnid[motor, 0]).name:
            raise ValueError("transmission")
    for actual, expected in zip(model.sensor_objid[:30], ref.sensor_objid, strict=True):
        if model.joint(actual).name != ref.joint(expected).name:
            raise ValueError("encoder mapping")
    for j in range(25):
        if (
            model.sensor_type[30 + j] != m.mjtSensor.mjSENS_TOUCH
            or model.sensor(30 + j).name != model.site(model.sensor_objid[30 + j]).name
        ):
            raise ValueError("pressure strip mapping")
    np.testing.assert_array_equal(model.sensor_type[:30], ref.sensor_type)
    np.testing.assert_allclose(model.body("receiver_rack").mass, 760)
    for field in ("size", "friction", "priority", "solref", "solimp"):
        np.testing.assert_array_equal(getattr(model.geom("feed_000"), field), getattr(model.geom("feed_001"), field))
    model.flg_surfacevel = 1
    return model, groups


def sample(model, data):
    raw = np.full((5, 2, len(p.UP)), -1.0)
    raw[:, :, len(p.EXTRA) :] = upstream.sample(model, data)
    for i, z in enumerate(inlet.Z):
        for j, sign in enumerate((-1, 1)):
            ray = np.array([0.0, -sign, 0.0])
            for k, x in enumerate(p.EXTRA):
                r = m.mj_ray(model, data, np.array([x, sign * inlet.Y, z]), ray, None, True, -1, None)
                if 0 <= r <= 2 * inlet.Y:
                    raw[i, j, k] = r
    return raw


def save(name, arrays):
    with io.BytesIO() as buf:
        np.savez_compressed(buf, **arrays)
        if sum(f.stat().st_size for f in ROOT.iterdir()) + buf.tell() > 508 * 2**20:
            raise ValueError("evidence budget")
        with (ROOT / name).open("xb") as stream:
            stream.write(buf.getbuffer())


class World:
    def __init__(self):
        model, groups = build()
        self.cell = joint.Cell(model)
        self.grid = plant.origins()
        self.ids = np.array([model.geom(g).id for group in groups for g in group])
        self.channels = np.array([lane for lane, group in zip(tail.LANES, groups, strict=True) for _ in group])
        self.k = 0
        self.events = []
        self.reset_log()
        ROOT.mkdir(parents=True)
        save(
            "model.npz",
            tr.nero_trial.compiled(model)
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

    def reset_log(self):
        self.log = {
            key: []
            for key in (
                "t qpos qvel ctrl qacc_warmstart xpos xquat actuator_force niter warnings "
                "sensordata feed speed sample_step raw ranges"
            ).split()
        }
        self.hit = {
            key: [] for key in "step index geom flex elem vert dist pos frame force friction solref solimp".split()
        }

    def flush(self):
        if not self.log["t"]:
            return
        save(
            f"steps_{self.k:06d}.npz",
            {key: np.asarray(value) for key, value in self.log.items()}
            | {"contact_" + key: np.asarray(value) for key, value in self.hit.items()},
        )
        self.reset_log()

    def tick(self, arm, position, lane, feed=0.0, speed=0.0):
        if self.k >= 100000:
            raise ValueError("timeout")
        if self.k and self.k % BLOCK == 0:
            self.flush()
        model, data = self.cell.model, self.cell.data
        speeds = np.where(self.channels == lane, speed, 0.0)
        data.ctrl[:] = np.r_[arm, position]
        model.geom_surfacevel[self.ids, 0] = speeds
        self.cell.belt(feed)
        self.log["t"].append(data.time)
        self.log["feed"].append(feed)
        self.log["speed"].append(model.geom_surfacevel[self.ids, 0].copy())
        for key in ("qpos", "qvel", "ctrl", "qacc_warmstart"):
            self.log[key].append(getattr(data, key).copy())
        self.cell.step()
        k = self.k
        self.k += 1
        feed_trial.capture(model, data, k, self.log, self.hit)
        enc = data.sensordata.copy()
        self.log["sensordata"].append(enc)
        if k % 10 == 0:
            self.raw = sample(model, data)
            self.ranges = plant.sample(model, data, self.grid, enc[0])
            self.log["sample_step"].append(k)
            self.log["raw"].append(self.raw)
            self.log["ranges"].append(self.ranges)
        if data.warning.number.any() or data.solver_niter.max() >= model.opt.iterations:
            raise ValueError("solver")
        if not np.isfinite(enc).all() or (enc[30:] < 0).any():
            raise ValueError("sensor")
        if lane == "B" and (min(enc[43:45]) < p.LOAD or enc[42] > p.EMPTY):
            raise ValueError("C not held")
        return enc

    def photo(self, receipt, click):
        frame = self.cell.trigger("feed_top", 1280, 800)
        save(f"frame{self.cell.shots}.npz", frame)
        view = planner.observe(frame, receipt, self.k - 1, click)
        self.events.append(dict(k=self.k - 1, view=view))
        return view

    def finish(self, error):
        data = self.cell.data
        save(
            "final.npz",
            dict(t=data.time, qpos=data.qpos, qvel=data.qvel, ctrl=data.ctrl, qacc_warmstart=data.qacc_warmstart),
        )
        self.flush()
        files = [*ROOT.iterdir(), Path(__file__), Path(__file__).with_name("FEED_ISOLATED.md")]
        files.extend(
            Path(module.__file__)
            for module in (
                p,
                plant,
                dock,
                tail,
                upstream,
                inlet,
                feed_trial,
                idx,
                planner,
                joint,
                tr,
                joint.nero,
                planner.press,
                planner.feed_read,
                planner.top_read,
            )
        )
        report = dict(
            steps=self.k,
            error=error,
            events=self.events,
            mujoco=m.__version__,
            sha256={path.name: hashlib.sha256(path.read_bytes()).hexdigest() for path in files},
        )
        with (ROOT / "report.json").open("x") as f:
            json.dump(report, f, allow_nan=False)


def quiet(world, lane, enc):
    dock.parked(enc[:30])
    forces, hits = p.readings(enc, world.ranges)
    p.inventory(forces, hits, p.Sweep(lane).stock)


def meter(world, rest):
    watch = p.Meter()
    world.events.append(dict(k=world.k, phase="meter"))
    for j in range(5510):
        enc = world.tick(rest, 0.0, "B", watch.speed(j))
        quiet(world, "B", enc)
        if j % 10 == 0 and watch.update(j, world.raw):
            for _ in range(9):
                quiet(world, "B", world.tick(rest, 0.0, "B"))
            return
    raise ValueError("pre-feed timeout")


def arrive(world, rest, lane):
    gate = inlet.Gate()
    watch = p.Sweep(lane)
    views = []
    stable = 0
    base = None
    world.events.append(dict(k=world.k, lane=lane, phase="feed"))
    for j in range(7000):
        elapsed = j - base if base is not None else 0
        position = idx.target(lane) * dock.ramp((elapsed - 500) / 2000)
        enc = world.tick(rest, position, lane, gate.speed)
        dock.parked(enc[:30])
        if (enc[30:].reshape(5, 5)[:, :2] > p.EMPTY).any():
            raise ValueError("occupied sweep")
        stable = stable + 1 if idx.aligned(lane, enc) else 0
        if j % 10 == 0:
            outlines = p.approach(world.raw, lane == "C")
            receipt = gate.update(world.raw[:, :, len(p.EXTRA) :])
            world.events.append(dict(k=world.k - 1, receipt=receipt, boxes=outlines))
            if gate.reason:
                raise ValueError(gate.reason)
            if base is None:
                quiet(world, lane, enc)
            else:
                watch.check(elapsed, enc, world.ranges, gate.speed == 0, elapsed > 500)
            if base is None and gate.zero is not None and j - gate.zero >= 380:
                views.append(world.photo(receipt, None))
                base = j
                world.events.append(dict(k=world.k, phase="index", lane=lane))
                watch.check(0, enc, world.ranges, gate.speed == 0, False)
            elif base is not None and elapsed == 3000:
                if stable < 125:
                    raise ValueError("unlocked")
                views.append(world.photo(receipt, views[0]["click"]))
                return planner.plan(*views, False)
        gate.step += 1
    raise ValueError("arrival timeout")


def deliver(world, lane, plan):
    side, phases, path = plan
    stock = p.Sweep(lane).stock
    destination = idx.target(lane)
    world.events.append(
        dict(
            k=world.k,
            lane=lane,
            phase="arm",
            side=side,
            phases={name: bounds for name, bounds in phases.items() if name not in ("convey", "stop")},
        )
    )
    for row in path[: phases["convey"][0]]:
        enc = world.tick(row[16:32], destination, lane)
        if not idx.aligned(lane, enc):
            raise ValueError("unlock during handling")
        if (world.k - 1) % 10 == 0:
            force, hits = p.readings(enc, world.ranges)
            p.inventory(force, hits, stock, lane)
            if force[tail.LANES.index(lane), 4] > p.EMPTY:
                raise ValueError("occupied tail")
    # Return finger command to zero smoothly after the retreat; no command jump on the next feed.
    last = path[phases["convey"][0] - 1, 16:32]
    rest = planner.home(planner.press.Arm())
    start = world.k
    while world.k - start < 500 or world.k % 10:
        arm = last + (rest - last) * dock.ramp((world.k - start + 1) / 500)
        enc = world.tick(arm, destination, lane)
        dock.parked(enc[:30])
        if not idx.aligned(lane, enc):
            raise ValueError("unlock after retreat")
        p.inventory(*p.readings(enc, world.ranges), stock, lane)
    watch = p.Unload(lane)
    world.events.append(dict(k=world.k, lane=lane, phase="unload"))
    for j in range(27001):
        enc = world.tick(rest, destination, lane, speed=watch.speed(j))
        dock.parked(enc[:30])
        if not idx.aligned(lane, enc):
            raise ValueError("moving lock")
        if j % 10 == 0:
            state = watch.check(j, enc, world.ranges)
            world.events.append(dict(k=world.k - 1, state=state, lane=lane))
            if state == "clear":
                for _ in range(9):
                    enc = world.tick(rest, destination, lane)
                    dock.parked(enc[:30])
                    p.inventory(*p.readings(enc, world.ranges), (*stock, lane))
                return
    raise ValueError("failed to clear")


def run():
    world = World()
    error = None
    try:
        rest = planner.home(planner.press.Arm())
        deliver(world, "C", arrive(world, rest, "C"))
        meter(world, rest)
        deliver(world, "B", arrive(world, rest, "B"))
    except Exception as exc:
        error = [world.k, type(exc).__name__, str(exc)]
        raise
    finally:
        world.finish(error)
