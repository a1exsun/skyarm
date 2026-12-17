"""SkyArm G1 runtime: fixed-step physics with belt PLC, per-cup vacuum plant, force-limited gripper and joint
trajectories. Grasping is only through contacts: no weld, no mocap, no writes to parcel qpos/qvel, no xfrc_applied.

Order inside Sim.step(): controller writes ctrl and geom_surfacevel -> mj_step -> step callbacks fn(m, d).
"""

import dataclasses
import pathlib
import time

import interlocks
import line as conveyor
import mujoco
import numpy as np
import scene
import support as forks

BELT_SPEED = 0.25  # m/s nominal
BELT_ACCEL = 2.0  # m/s^2 ramp for start and stop
P_SUPPLY = scene.VACUUM_KPA
TAU_BUILD = 0.15  # s, vacuum build-up time constant with the valve open
TAU_BLOW = 0.04  # s, blow-off when the valve closes
LEAK_SEALED = 0.05  # 1/s, natural decay of a sealed cup when supply is cut
LEAK_OPEN = 25.0  # 1/s, base leak when the lip is not fully in contact
SEAL_COS = np.cos(np.deg2rad(10.0))  # rim contact normal must be within 10 deg of the cup axis
P_LIP_MIN = 0.5 * P_SUPPLY  # kPa below which the lip loses preload and the cup stops pulling [assumed]
VAC_ALARM = 0.8  # vacuum switch alarm threshold as a fraction of supply


@dataclasses.dataclass
class Traj:
    t0: float
    knots_t: np.ndarray  # relative times
    knots_q: np.ndarray  # (k, 6)

    def __call__(self, t: float) -> tuple[np.ndarray, bool]:
        s = t - self.t0
        kt, kq = self.knots_t, self.knots_q
        if s >= kt[-1]:
            return kq[-1], True
        i = int(np.searchsorted(kt, s, side="right") - 1)
        u = (s - kt[i]) / (kt[i + 1] - kt[i])
        u = u * u * u * (10 - 15 * u + 6 * u * u) if len(kt) == 2 else u  # min-jerk for single segments
        return kq[i] + (kq[i + 1] - kq[i]) * u, False


class Sim:
    def __init__(
        self,
        parcels: list[scene.Parcel],
        dt: float = scene.DT,
        seed_sha256: str | None = None,
        clock: str = "continuous",
        grip_force: float = scene.GRIP_FORCE,
        leak_extra: float = 0.0,
        support: bool = False,
        line: str | None = None,
    ):
        if type(support) is not bool:
            raise ValueError("support must be boolean")
        self.parcels = parcels
        self.line = line
        if line is not None:
            scene.check_line_layout(parcels, line)
        self.spec = scene.build(parcels, dt, line=line)
        if support:
            forks.attach(self.spec, scene.BELT_Z)
        self.model = m = self.spec.compile()
        self.data = d = mujoco.MjData(m)
        self.seed_sha256, self.clock = seed_sha256, clock
        m.flg_surfacevel = 1  # finding from platform_probe: required to edit surfacevel at runtime
        m.actuator_forcerange[m.actuator("right_grip").id] = [-grip_force, grip_force]
        self.leak_extra = leak_extra  # extra leak (1/s) for porous-parcel negatives
        self.arm_adr = {s: scene.arm_qpos_adr(m, s) for s in ("left", "right")}
        self.arm_act = {s: np.array([m.actuator(f"{s}/{j}").id for j in _ACT]) for s in ("left", "right")}
        for s in ("left", "right"):
            d.qpos[self.arm_adr[s]] = scene.HOME[s]  # policy: allow B2 init -- arm home pose before step 0
            d.ctrl[self.arm_act[s]] = scene.HOME[s]
        fa, fb = (m.jnt_qposadr[m.joint(f"right_finger_{j}").id] for j in "ab")
        d.qpos[fa] = scene.FINGER_STROKE  # policy: allow B2 init -- gripper starts open
        d.qpos[fb] = scene.FINGER_STROKE  # policy: allow B2 init -- gripper starts open
        self.grip_axis = m.actuator("right_grip").id
        self.grip_target = scene.FINGER_STROKE
        d.ctrl[self.grip_axis] = self.grip_target
        mujoco.mj_forward(m, d)
        self.belt_ids = [m.geom(f"belt_{z[0]}").id for z in scene.ZONES]
        self.outlet_ids = {k: m.geom(f"outlet_{k}").id for k in scene.OUTLETS}
        self.indexers = {k: conveyor.Indexer() for k in scene.OUTLETS} if line else {}
        self.lanes = {k: [m.geom(name).id for name in conveyor.drives(k)] for k in self.indexers}
        self.outlet_hold: set[str] = set()  # outlets whose take-away is paused while an arm places
        self.belt_cmd = np.zeros(len(self.belt_ids))  # PLC target speeds
        self.belt_travel = np.zeros(len(self.belt_ids))
        self.belt_state = ["stopped"] * len(self.belt_ids)  # run, stopping, stopped
        self.plc_auto = True
        eye = scene.EYES["eye_z2"]
        self.meter = interlocks.Meter(scene.GAUGE_UPSTREAM, scene.ZONES[2][1] - eye, scene.STOP_X - eye)
        self.pick_lock = False
        self.last_gauge = self.vertical_pick = None
        self.pick_watch = None
        self.forks = forks.Forks(self) if support else None
        self.lengths: list[tuple[float, float]] = []  # FIFO of (length, height) measured at eye_z2
        self.cup_act = [m.actuator(f"left_cup{c}_vacuum").id for c in range(len(scene.CUP_XY))]
        self.cup_body = [m.body(f"left_cup{c}").id for c in range(len(scene.CUP_XY))]
        self.cup_axis_site = [m.site(f"left_cup{c}").id for c in range(len(scene.CUP_XY))]
        self.rim_geoms = {
            m.geom(f"left_cup{c}_rim{k}").id: (c, k) for c in range(len(scene.CUP_XY)) for k in range(scene.CUP_RIM_N)
        }
        self.valve = np.zeros(len(self.cup_act), bool)
        self.supply = True  # pneumatic supply present
        self.p = np.zeros(len(self.cup_act))  # kPa vacuum per cup
        self.seal = np.zeros(len(self.cup_act))  # fraction of rim points in a valid contact
        self.traj: dict[str, Traj | None] = {"left": None, "right": None}
        # set by skills when a grasp is confirmed; the drop watch then compares sensors against it
        self.holding = {"left": False, "right": False}
        self.grasp_opening = 0.0
        self._load_ref = {"left": (0.0, 0.0), "right": (0.0, 0.0)}  # (empty, held) wrist load
        self._low_since: dict[str, float | None] = {"left": None, "right": None}
        self._raw_ref = 0.0
        self._alarm = False
        self.estop = False
        self.step_count = 0
        self._callbacks: list[tuple[int, object]] = []
        self._sinks: list[object] = []
        self.events: list[dict] = []
        self.wall0 = time.monotonic_ns()
        self.sensor_adr = {m.sensor(i).name: (m.sensor_adr[i], m.sensor_dim[i]) for i in range(m.nsensor)}

    # --- interfaces for recorder / telemetry -------------------------------------------------------------
    def add_step_callback(self, fn, every: int = 1) -> None:
        """fn(m, d) right after each mj_step, before the next controller write. Treat d as read-only."""
        self._callbacks.append((every, fn))

    def add_event_sink(self, fn) -> None:
        self._sinks.append(fn)

    def log_vacuum(self):
        """Diagnostic snapshot. Seal geometry stays on the plant side."""
        self.event("vacuum", arm="left", data={"kpa": self.p.round(1).tolist(), "seal": self.seal.tolist()})

    def event(self, kind: str, arm=None, plan_id=None, phase_id=None, frame_id=None, data=None) -> None:
        f = {"arm": arm, "plan_id": plan_id, "phase_id": phase_id, "frame_id": frame_id, "data": _plain(data or {})}
        self.events.append({"step": self.step_count, "t_sim": self.t, "kind": kind, **f})
        for fn in self._sinks:
            fn(self.step_count, self.t, kind, f)

    def meta(self) -> dict:
        m = self.model
        files = sorted(str(p) for p in (scene.UR5E_XML.parent / "assets").glob("*.obj"))
        files += [str(scene.UR5E_XML)] + [
            str(pathlib.Path(lab.png).resolve()) for p in self.parcels for lab in p.labels
        ]
        return {
            # every geom with a runtime surfacevel: infeed zones then powered outlets
            "belts": [m.geom(i).name for i in self.belt_ids]
            + [m.geom(g).name for g in self.outlet_ids.values()]
            + [m.geom(g).name for ids in self.lanes.values() for g in ids],
            "cameras": {m.camera(i).name: list(scene.CAMERA_RES[m.camera(i).name]) for i in range(m.ncam)},
            "model_xml": self.spec.to_xml(),
            "asset_files": files,
            "dt": m.opt.timestep,
            "seed_sha256": self.seed_sha256,
            "clock": self.clock,
            "mujoco": mujoco.__version__,
        }

    @property
    def t(self) -> float:
        return self.step_count * self.model.opt.timestep

    # --- controller-visible sensors (no parcel ground truth) ------------------------------------------------
    def sensor(self, name: str) -> np.ndarray:
        a, n = self.sensor_adr[name]
        return self.data.sensordata[a : a + n].copy()

    def arm_q(self, side: str) -> np.ndarray:
        return np.array([self.sensor(f"{side}/{j}_pos")[0] for j in _ACT])

    def sensors(self) -> dict:
        s = {k: float(self.sensor(k)[0]) for k in (*scene.EYES, "eye_stop", "gap_l", "gap_r")}
        s["gauge_fault"] = self.meter.fault
        s["vacuum_kpa"] = self.p.tolist()
        s["finger_opening"] = float(self.sensor("right_finger_a_pos")[0] + self.sensor("right_finger_b_pos")[0])
        s["grip_force"] = float(self.sensor("right_grip_force")[0])
        s["belt_speed"] = self.model.geom_surfacevel[self.belt_ids, 0].tolist()
        if self.indexers:
            s["outlet_travel"] = {k: float(index.travel) for k, index in self.indexers.items()}
            s["outlet_stopped"] = {
                k: bool(
                    not index.armed and index.target is None and self.model.geom_surfacevel[self.outlet_ids[k], 0] == 0
                )
                for k, index in self.indexers.items()
            }
        s["belt_travel"] = self.belt_travel.tolist()
        return s

    # --- actuators ---------------------------------------------------------------------------------------
    def set_traj(self, side: str, knots_t, knots_q) -> None:
        q0 = self.data.ctrl[self.arm_act[side]].copy()
        kt = np.concatenate([[0.0], np.asarray(knots_t, float)])
        kq = np.vstack([q0, np.asarray(knots_q, float)])
        self.traj[side] = Traj(self.t, kt, kq)

    def moving(self, side: str) -> bool:
        tr = self.traj[side]
        return tr is not None and not tr(self.t)[1]

    def grip(self, opening: float) -> None:
        """Commanded opening in metres (0 = close fully, force-limited)."""
        self.grip_target = np.clip(opening / 2, 0.0, scene.FINGER_STROKE)

    def trigger_estop(self, cut_air: bool = False) -> None:
        self.estop = True
        for s in ("left", "right"):
            q = self.arm_q(s)
            self.traj[s] = Traj(self.t, np.array([0.0, 1e-9]), np.vstack([q, q]))
        self.belt_cmd[:] = 0.0
        self.plc_auto = False
        if cut_air:
            self.supply = False
        self.event("safe_stop", data={"cut_air": cut_air})

    # --- plant models -------------------------------------------------------------------------------------
    def _plc(self) -> None:
        """Zero-pressure accumulation: a zone runs unless its exit is blocked and the next zone is occupied."""
        if not self.plc_auto:
            return

        def across(key):
            return 0 <= self.sensor(key)[0] < 2 * scene.BEAM_Y

        stop = self.sensor("eye_stop")[0]
        hr = float(self.sensor("height")[0])
        height = scene.HEIGHT_GAUGE_Z - hr if 0 <= hr < scene.HEIGHT_GAUGE_Z else 0.0
        previous = self.meter.fault
        feed, run, measurement = self.meter.update(
            float(self.belt_travel[1]),
            float(self.belt_travel[2]),
            height,
            across("eye_z2"),
            0 <= stop < scene.EYE_STOP_IN + 0.004,
            not (across("gap_l") or across("gap_r")),
            self.pick_lock,
            self.model.opt.timestep,
        )
        if self.meter.arrival is None or self.meter.fault:
            self.last_gauge = None
        if self.meter.fault and not previous:
            self.lengths.clear()
            self.event("belt", data={"gauge_fault": self.meter.fault})
        if measurement:
            self.last_gauge = measurement
            self.lengths[:] = [measurement]
            self.event("belt", data={"measured_length": measurement[0], "measured_height": measurement[1]})
        self.belt_cmd[:2] = BELT_SPEED if feed else 0.0
        # Decelerate after the tail clears the transfer, before contacting the fixed stop.
        approach = (
            not feed
            and self.meter.measurement is not None
            and self.meter.measurement[1] < 0.026
            and 0 <= stop < scene.EYE_STOP_IN + 0.05
        )
        self.belt_cmd[2] = (0.12 if approach else BELT_SPEED) if run else 0.0

    def _belts(self) -> None:
        dt = self.model.opt.timestep
        for i, g in enumerate(self.belt_ids):
            v = self.model.geom_surfacevel[g, 0]
            v += np.clip(self.belt_cmd[i] - v, -BELT_ACCEL * dt, BELT_ACCEL * dt)
            self.model.geom_surfacevel[g, 0] = v
            # ADR 0001 belt states; a ramp towards a non-zero speed counts as run
            state = "stopped" if v == 0 and self.belt_cmd[i] == 0 else "stopping" if self.belt_cmd[i] == 0 else "run"
            if state != self.belt_state[i]:
                self.belt_state[i] = state
                self.event("belt", data={"belt": self.model.geom(g).name, "state": state, "speed": float(v)})
        for k, g in self.outlet_ids.items():
            run = 0.0 if (k in self.outlet_hold or self.estop) else scene.OUTLET_SPEED
            v = self.model.geom_surfacevel[g, 0]
            if self.indexers and not self.estop:
                index = self.indexers[k]
                near, far, end = (0 <= self.sensor(f"take_{k}_{key}")[0] < 0.332 for key in ("near", "far", "end"))
                request = index.request(near or far, k in self.outlet_hold, end, v == 0)
                if index.stop_reason:
                    self.event("belt", data={"outlet": k, "stop_reason": index.stop_reason})
                    self.trigger_estop()
                run = scene.OUTLET_SPEED if request else 0.0
            v += np.clip(run - v, -BELT_ACCEL * dt, BELT_ACCEL * dt)
            self.model.geom_surfacevel[g, 0] = v
            if self.indexers:
                self.model.geom_surfacevel[self.lanes[k], 0] = v
                self.indexers[k].travel += v * dt

    def _vacuum(self) -> None:
        d, dt = self.data, self.model.opt.timestep
        n = len(self.cup_act)
        hits = [dict() for _ in range(n)]  # cup -> {other geom: set(rim k)}
        for i in range(d.ncon):
            c = d.contact[i]
            for g, other, sgn in ((c.geom1, c.geom2, -1.0), (c.geom2, c.geom1, 1.0)):
                if g in self.rim_geoms:
                    cup, k = self.rim_geoms[g]
                    axis = d.site_xmat[self.cup_axis_site[cup]].reshape(3, 3)[:, 2]
                    # normal points geom1 -> geom2; sgn makes it "surface into cup", which must oppose the cup axis
                    if -sgn * float(np.dot(c.frame[:3], axis)) >= SEAL_COS and c.dist < 0.001:
                        hits[cup].setdefault(other, set()).add(k)
        for cup in range(n):
            best = max((len(v) for v in hits[cup].values()), default=0)
            self.seal[cup] = best / scene.CUP_RIM_N
            sealed = best == scene.CUP_RIM_N
            leak = (LEAK_SEALED + self.leak_extra) if sealed else LEAK_OPEN * (1 + (1 - self.seal[cup]) * 4)
            p = self.p[cup]
            if self.valve[cup] and self.supply:
                dp = (P_SUPPLY - p) / TAU_BUILD - leak * p
            elif self.valve[cup]:
                dp = -leak * p
            else:
                dp = -p / TAU_BLOW
            self.p[cup] = max(0.0, p + dp * dt)
            # a cup pulls only while its lip is sealed and the pressure difference keeps the lip preloaded; a leaking
            # cup (ADR 0001 5.4) loses its force even though the pressure sensor still shows a residual vacuum
            holds = sealed and self.p[cup] >= P_LIP_MIN
            d.ctrl[self.cup_act[cup]] = self.p[cup] * 1e3 * np.pi * scene.CUP_R**2 if holds else 0.0

    def tool_load(self, side: str) -> float:
        """Wrist load in N, with nominal pressure reaction removed on the left."""
        if side == "left":
            return interlocks.wrist_load(self.sensor("left_force"), self.p, scene.CUP_R, P_LIP_MIN)
        return float(np.linalg.norm(self.sensor(f"{side}_force")))

    def set_holding(self, side: str, on: bool, empty_load: float | None = None) -> None:
        """Skills call this when a grasp is confirmed (with the tool load measured before contact) or released."""
        self.holding[side] = on
        if on:
            if side == "left":
                self._raw_ref = float(np.linalg.norm(self.sensor("left_force")))
            self._load_ref[side] = (empty_load if empty_load is not None else 0.0, self.tool_load(side))
            self._low_since[side] = None

    def _drop_watch(self) -> None:
        """Sensor-only checks. Left: low-vacuum alarm from the vacuum switch, and a drop when the wrist load falls
        below 40 % of the held payload for 40 ms. Right: a drop when the finger opening jumps or closes."""
        if self.holding["left"]:
            low = min(self.p) < VAC_ALARM * P_SUPPLY
            if low and not self._alarm:
                self.event("vacuum", arm="left", data={"alarm": "low_vacuum", "kpa": self.p.round(2).tolist()})
            self._alarm = low
            e, h = self._load_ref["left"]
            # A supported parcel also unloads the wrist. Require loss of vacuum as
            # corroboration, but a total loss cannot be masked by residual acceleration.
            raw = float(np.linalg.norm(self.sensor("left_force")))
            lost_reaction = raw < e + 0.4 * (self._raw_ref - e)
            light = lost_reaction or max(self.p) < P_LIP_MIN or (low and self.tool_load("left") < e + 0.4 * (h - e))
            if not light:
                self._low_since["left"] = None
            elif self._low_since["left"] is None:
                self._low_since["left"] = self.t
            elif self.t - self._low_since["left"] >= 0.04:
                self.holding["left"] = False
                data = {
                    "load_n": self.tool_load("left"),
                    "held_load_n": h,
                    "empty_load_n": e,
                    "kpa": self.p.round(2).tolist(),
                }
                self.event("drop", arm="left", data={**data, "seal": self.seal.tolist()})
        if self.holding["right"]:
            o = float(self.sensor("right_finger_a_pos")[0] + self.sensor("right_finger_b_pos")[0])
            if o < 0.005 or abs(o - self.grasp_opening) > 0.01:
                self.holding["right"] = False
                self.event("drop", arm="right", data={"opening": o, "grasp_opening": self.grasp_opening})

    def _arms(self) -> None:
        # A concurrent request during mj_step or recording belongs to the next step.
        self.data.ctrl[self.grip_axis] = self.grip_target
        for s in ("left", "right"):
            tr = self.traj[s]
            if tr is not None:
                self.data.ctrl[self.arm_act[s]] = tr(self.t)[0]

    def step(self, n: int = 1) -> None:
        m, d = self.model, self.data
        for _ in range(n):
            self._plc()
            self._belts()
            self._drop_watch()  # sensor and pressure from the same completed step
            self._vacuum()
            watch = self.pick_watch
            if watch is not None:
                prior = watch.reason
                watch.update(self.t, self.p)
                if watch.reason and prior != watch.reason:
                    self.traj["left"] = None  # hold last command, no state change
                    self.event(
                        "vacuum",
                        arm="left",
                        data={"alarm": watch.reason, "rate_kpa_s": watch.slope, "kpa": self.p.round(2).tolist()},
                    )
            if self.forks is not None:
                self.forks.tick()
            self._arms()
            mujoco.mj_step(m, d)
            guard = self.vertical_pick
            if guard is not None and not self.estop:
                # Plant clearance switch on the rim array above the flat, calibrated stop belt.
                distance = min(d.geom_xpos[g, 2] for g in self.rim_geoms) - scene.CUP_RIM_SPHERE - scene.BELT_Z
                if not guard.sample(float(distance), self.pick_lock, m.geom_surfacevel[self.belt_ids[2], 0] == 0):
                    self.trigger_estop()
            self.belt_travel += m.geom_surfacevel[self.belt_ids, 0] * m.opt.timestep
            self.step_count += 1
            for every, fn in self._callbacks:
                if self.step_count % every == 0:
                    fn(m, d)

    def run_until(self, cond, timeout: float) -> bool:
        t_end = self.t + timeout
        while self.t < t_end:
            if cond():
                return True
            self.step()
        return bool(cond())

    def wait(self, seconds: float) -> None:
        self.step(int(round(seconds / self.model.opt.timestep)))


_ACT = scene._JOINTS


def _plain(x):
    """JSON-ready copy of event data (numpy arrays and scalars become lists and floats)."""
    if isinstance(x, dict):
        return {k: _plain(v) for k, v in x.items()}
    if isinstance(x, list | tuple):
        return [_plain(v) for v in x]
    if isinstance(x, np.ndarray | np.generic):
        return x.tolist()
    return x
