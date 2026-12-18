"""One continuous printed cell. The runner owns the clock, listener and shutdown."""

import io
import json
import time
from pathlib import Path

import numpy as np

from cockpit import j02_gateway
from sim import feed_transfer, feed_transfer_trial, feed_trial
from sim import nero_index as idx
from sim import nero_integrated as planner
from sim import nero_integrated_trial as prior
from sim import nero_mixed as mixed
from sim import nero_printed as printed
from sim import nero_transfer as tr

OUT = Path(__file__).resolve().parent / "out/nero_operator"
UNREACHABLE = ("ungraspable", "no joint solution", "outside the reach envelope")  # reported, never retried
FIELDS = "t ns feed speed goal carry qpos qvel ctrl qacc_warmstart xpos xquat actuator_force sensordata niter warnings"
CONTACT = "step index geom flex elem vert dist pos frame force friction solref solimp"


def unchanged(first, current):
    """Always compare with the original curtain sample, including the missing-ray pattern."""
    return bool(
        type(first) is np.ndarray
        and type(current) is np.ndarray
        and first.shape == current.shape == (5, 2, len(feed_transfer.X))
        and np.isfinite(current).all()
        and (current >= 0).any()
        and np.array_equal(first == -1, current == -1)
        and np.all((current == -1) | ((current >= 0) & (current <= 2 * feed_transfer.Y)))
        and np.all(abs(first - current) <= j02_gateway.CREEP)
    )


def same_pair(old, new):
    if (
        not j02_gateway.same_stop(old["receipt"], new["receipt"])
        or old["result"]["pose"] != new["result"]["pose"]
        or new["step"] <= old["step"]
    ):
        return False
    for key in ("wide", "narrow"):
        a, b = old[key], new[key]
        if (
            a is None
            or b is None
            or b["shot"] != a["shot"] + 2
            or a["camera"] != b["camera"]
            or a["focal"] != b["focal"]
            or not np.array_equal(a["rgb"], b["rgb"])
            or not np.allclose(a["depth"], b["depth"], rtol=0, atol=10 * j02_gateway.CREEP)
        ):
            return False
    return True


def snapshot(step, scan_step, enc, ranges):
    parked, occupied = idx.observation(enc, ranges)
    return dict(
        step=step,
        geometry_step=scan_step,
        parked=parked,
        rack_m=float(enc[0]),
        occupied=[lane for lane, busy in zip(idx.LANES, occupied, strict=True) if busy],
        actual_lane=None,
        verified=False,
    )


class Trace:
    """Keep compressed blocks in memory. No disk I/O while waiting for a person."""

    def __init__(self):
        self.blocks = []
        self.start = 0
        self.clear()

    def clear(self):
        self.log = {k: [] for k in FIELDS.split()}
        self.hit = {k: [] for k in CONTACT.split()}
        self.distances = []
        self.ranges = []

    def flush(self, end):
        if self.start == end:
            return
        arrays = {k: np.asarray(v) for k, v in self.log.items()}
        arrays.update({"contact_" + k: np.asarray(v) for k, v in self.hit.items()})
        arrays.update(distances=np.asarray(self.distances), ranges=np.asarray(self.ranges))
        with io.BytesIO() as buf:
            np.savez_compressed(buf, **arrays)
            self.blocks.append((self.start, end, buf.getvalue()))
        self.start = end
        self.clear()


class Operator:
    def __init__(self, fixture, rules, rules_sha256, prior_reads):
        if type(fixture) is not int or not 0 <= fixture < 256:
            raise ValueError("unknown fixture")
        self.gateway = j02_gateway.Station(
            rules, rules_sha256, prior_reads=prior_reads, review=self.review, execute=True, refresh=False
        )
        self.fixture = fixture
        self.item = mixed.seeded(fixture)  # the fixture number seeds one mixed parcel; it never names a lane
        model = mixed.build(self.item)
        self.station = mixed.Cell(model)
        self.receivers = np.array([model.geom("receive_" + s).id for s in idx.LANES])
        self.gate = feed_transfer.Gate(settle=600)  # an L tube across the belt rolls ~8 cm for 0.8 s after the stop
        self.rest = planner.home(planner.press.Arm())
        self.trace = Trace()
        self.receipts = []
        self.images = []
        self.step = self.stable = 0
        self.phases = {}
        self.cmd = self.first = self.base = self.anchor = self.ranges = self.plan = self.side = None
        self.error = self.folder = None
        self.occupancy = None
        self.start_ns = None

    def review(self, shot, point):
        return bool(self.images and printed.review(self.images[0], shot, point))

    def public(self):
        occupied = None if self.occupancy is None else self.occupancy | dict(occupied=list(self.occupancy["occupied"]))
        return dict(step=self.step, occupancy=occupied, verified=False, actual_lane=None)

    def halt(self):
        self.gateway.halt()

    def _fail(self, reason, detail):
        self.error = [self.step, detail]
        if self.cmd is None or not self.gateway.finish(
            self.cmd["id"], "rejected" if reason == "review_rejected" else "failed", reason
        ):
            self.gateway.halt()
        return False

    def _capture(self, receipt):
        obs = printed.expose(self.station.trigger, receipt, self.step - 1)
        self.images.append(obs)
        payload = printed.publish(obs)
        if self.cmd is None:
            self.anchor = self.gate.distances.copy()
            self.phases["feed"] = [0, self.step]
            return self.gateway.publish(**payload)
        point, lane, key = self.cmd["point"], self.cmd["lane"], self.cmd["id"]
        if self.base is None:
            if not same_pair(self.images[0], obs):
                raise ValueError("changed observation")
            first = printed.select(obs, point, lane)
            if not self.gateway.renew(key, point, lane, confirmed=True, **payload):
                return False
            self.first = first
            self.base = self.step
            self.phases.update(
                wait=[self.phases["feed"][1], self.base],
                check=[self.base, self.base + 500],
                index=[self.base + 500, self.base + 2500],
                lock=[self.base + 2500, self.base + 3000],
            )
            return True
        idx.controls(lane, False, 3000, self.station.data.sensordata, self.ranges, self.stable)
        selected, (side, stages, plan) = printed.confirm(self.first, obs, point, lane)
        if selected != lane or not self.gateway.recheck(key, point, lane, confirmed=True, **payload):
            return False
        self.side = side
        self.plan = plan
        self.phases.update({k: [self.step + a, self.step + b] for k, (a, b) in stages.items()})
        return True

    def _after(self, receipt):
        s = self.gateway
        k = self.step - 1
        data = self.station.data
        if k % 25 == 0:
            self.ranges = idx.curtain(self.station.model, data, data.sensordata[0])
            self.trace.ranges.append(self.ranges)
        self.occupancy = snapshot(self.step, k - k % 25, data.sensordata, self.ranges)
        continuous = True
        if self.plan is None and self.images:
            continuous = bool(
                self.occupancy["parked"]
                and not self.occupancy["occupied"]
                and (self.base is not None or idx.aligned("C", data.sensordata))
                and j02_gateway.same_stop(self.images[0]["receipt"], receipt)
                and (k % 10 != 0 or unchanged(self.anchor, self.gate.distances))
            )
        if not s.tick(self.step, continuous=continuous):
            return False
        if self.plan is not None:
            if self.step >= self.phases["stop"][0] and self.occupancy["occupied"] != [self.cmd["lane"]]:
                return self._fail("empty_or_lost", "final target curtain not exclusive")
            if self.step == self.phases["stop"][1]:
                if not s.finish(self.cmd["id"], "done", "completed"):
                    self.halt()
                return False
            return True
        if k % 10:
            return True
        if not self.images:
            if self.gate.zero is None or k - self.gate.zero < self.gate.settle + 280:
                return True
            if (
                receipt["status"] != "stopped"
                or not self.occupancy["parked"]
                or self.occupancy["occupied"]
                or not idx.aligned("C", data.sensordata)
                or not unchanged(self.gate.distances, self.gate.distances)
            ):
                return self._fail("interlock", "arrival not clear")
        elif not self.cmd or (self.base is not None and self.step != self.base + 3000):
            return True
        try:
            if not self._capture(receipt):
                return self._fail("review_rejected", "gateway rejected exposure")
        except ValueError as exc:
            # A parcel the stock gripper cannot span or hold is reported, never moved: Skydive decides next.
            return self._fail("unreachable" if str(exc).startswith(UNREACHABLE) else "review_rejected", str(exc))
        return True

    def _targets(self, enc):
        command = np.r_[self.rest, 0.0]
        goal = np.zeros(16)
        carry = 0.0
        speeds = np.zeros(5)
        if self.base is not None:
            j = self.step - self.base
            lane = self.cmd["lane"]
            if j < 3000:
                self.stable, _ = idx.controls(lane, False, j, enc, self.ranges, self.stable)
                command[-1] = idx.target(lane) * planner.smooth(np.clip((j + 1 - 500) / 2000, 0, 1))
            else:
                if self.plan is None or not idx.aligned(lane, enc):
                    raise ValueError("no plan or lost lock")
                row = self.plan[j - 3000]
                command = np.r_[row[16:32], idx.target(lane)]
                goal = row[:16]
                carry = row[32]
                speeds = prior.delivery(lane, enc, self.ranges, row[33])
                if row[33] > 0 and not speeds.any():
                    raise ValueError("delivery inhibited")
        return command, goal, carry, speeds

    def advance(self):
        """One integration or a latched stop. No generated clicks, HTTP polling or wall-clock jumps."""
        s = self.gateway
        k = self.step
        if self.folder is not None or not s.tick(k, continuous=True):
            return False
        now = time.monotonic_ns()
        if self.start_ns is None:
            self.start_ns = now
        elapsed = now - self.start_ns
        if k >= 115000 or elapsed >= 260_000_000_000 or (s.beat is None and elapsed >= 15_000_000_000):
            return self._fail("timeout", "clock limit")
        station = self.station
        model, data = station.model, station.data
        receivers = self.receivers
        try:
            if self.images and self.cmd is None:
                self.cmd = s.take()
                if self.cmd is not None:
                    printed.select(self.images[0], self.cmd["point"], self.cmd["lane"])
            command, goal, carry, speeds = self._targets(data.sensordata.copy())
            if self.base is not None:
                permit = s.allowed if self.plan is not None else s.index_allowed
                if not permit(self.cmd["id"]):
                    return self._fail("interlock", "no permission")
            if s.stop.is_set():
                return False
            data.ctrl[: len(command)] = command  # a bag plate, if any, follows the belt command instead
            model.geom_surfacevel[receivers, 0] = speeds
            log = self.trace.log
            for key, value in (
                ("t", data.time),
                ("ns", now),
                ("feed", self.gate.speed),
                ("speed", speeds),
                ("goal", goal),
                ("carry", carry),
            ):
                log[key].append(value)
            for key in ("qpos", "qvel", "ctrl", "qacc_warmstart"):
                log[key].append(getattr(data, key).copy())
            receipt = None
            if self.plan is None:
                receipt = feed_transfer_trial.advance(station, self.gate)
                if k % 10 == 0:
                    self.receipts.append(receipt)
                    self.trace.distances.append(self.gate.distances)
            else:
                station.step()
            self.step += 1
            feed_trial.capture(model, data, k, log, self.trace.hit)
            log["sensordata"].append(data.sensordata.copy())
            if data.warning.number.any():
                return self._fail("execution", "solver warning")
            active = self._after(receipt)
            if self.step % 500 == 0:
                self.trace.flush(self.step)
            return active and not s.stop.is_set()
        except ValueError as exc:
            return self._fail("unreachable" if str(exc).startswith(UNREACHABLE) else "interlock", str(exc))
        except Exception:
            self.halt()
            raise

    def seal(self):
        """After the runner has closed the transport. Never promote delivery based on curtain occupancy."""
        if self.folder is not None:
            raise ValueError("already sealed")
        s = self.gateway
        if s.terminal is None:
            self.halt()
        folder = OUT / s.session / "trial"
        folder.mkdir(parents=True)
        self.folder = folder
        self.trace.flush(self.step)
        model, data = self.station.model, self.station.data
        tr.write(folder, "events.json", json.dumps(s.events, allow_nan=False).encode())
        tr.write(folder, "receipts.json", json.dumps(self.receipts, allow_nan=False).encode())
        tr.write(folder, "item.json", json.dumps(self.item, allow_nan=False).encode())
        tr.write(folder, "rack.xml", idx.scene().encode())
        tr.save(
            folder,
            "model.npz",
            tr.nero_trial.compiled(model)
            | dict(qpos0=model.qpos0, sensor_type=model.sensor_type, sensor_objid=model.sensor_objid),
        )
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
        blocks = []
        for start, end, blob in self.trace.blocks:
            file = f"trace_{start:06d}.npz"
            tr.write(folder, file, blob)
            blocks.append([start, end, file])
        exposures = []
        for obs in self.images:
            for key in ("wide", "narrow"):
                frame = obs[key]
                if frame is not None:
                    tr.save(folder, f"frame{frame['shot']}.npz", frame)
            exposures.append({k: v for k, v in obs.items() if k not in ("wide", "narrow")})
        sources = [
            Path(__file__),
            *(
                Path(module.__file__)
                for module in (
                    j02_gateway,
                    mixed,
                    printed,
                    prior,
                    planner,
                    idx,
                    feed_transfer,
                    feed_transfer_trial,
                    feed_trial,
                    tr,
                    printed.feed_read,
                    printed.top_read,
                )
            ),
        ]
        report = dict(
            session=s.session,
            source="unverified",
            terminal=s.terminal,
            error=self.error,
            steps=self.step,
            command=self.cmd,
            exposures=exposures,
            phases=self.phases,
            fixture=self.fixture,
            side=self.side,
            blocks=blocks,
            receivers=self.receivers.tolist(),
            rules_sha256=s.rules_sha256,
            public_reads=sorted(s.public_reads),
            mujoco=mixed.mujoco.__version__,
            geoms=[model.geom(i).name or model.body(b).name for i, b in enumerate(model.geom_bodyid)],
            sha256={p.name: tr.digest(p) for p in [*sources, *folder.iterdir()]},
        )
        tr.write(folder, "report.json", json.dumps(report, allow_nan=False, indent=1).encode())
        return folder
