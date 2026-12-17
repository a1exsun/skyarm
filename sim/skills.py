"""Scripted skills over the runtime. The controller sees only sensors (rangefinders, belt encoder, joint positions,
vacuum, finger opening, grip force); parcel poses come from sensor estimates, never from MjData truth.
Each skill returns (ok, reason) and logs events on the Sim.
"""

import dataclasses

import ik
import interlocks
import numpy as np
import scene
import support
from runtime import Sim
from sweep import Sweep, tilt_ok

H_CENTRE = np.array([0.30, 0.08, 1.12])  # handover parcel centre
HUB = {"left": (-0.30, 0.15), "right": (0.55, -0.40)}  # xy of a transit hub near each base
PARK_RIGHT = [0.55, -0.55, 1.15]  # right TCP park beside its base, clear of outlet Q and the left arm
V_JOINT = 1.2  # rad/s peak joint speed for free moves
V_LIN = 0.20  # m/s for Cartesian approach / retreat
W_LIN = 0.8  # rad/s peak-average tool rotation rate in Cartesian moves


@dataclasses.dataclass
class Estimate:
    centre: np.ndarray  # world xyz
    size: np.ndarray  # x, y, z extents
    source: str = "sensors"


def _minjerk_times(n: int, T: float) -> np.ndarray:
    """Times at which a min-jerk profile s(t) on [0, T] reaches s = i/n, i = 1..n."""
    u = np.linspace(0, 1, 2001)
    s = u**3 * (10 - 15 * u + 6 * u**2)
    return np.interp(np.arange(1, n + 1) / n, s, u) * T


class Cell:
    def __init__(self, sim: Sim):
        self.sim = sim
        self.ik = {s: ik.ArmIK(sim.model, s) for s in ("left", "right")}
        self.sweep = Sweep(getattr(sim, "forks", None))
        self.allow: list[tuple[str, str]] = []  # name-prefix pairs the sweep check ignores for the current step
        self.held = {"left": False, "right": False}

    def hold(self, side: str, size_tool=None, centre_tool=None) -> None:
        """Declare (or clear) the estimated parcel envelope carried by `side`, in its TCP frame."""
        self.sweep.hold(side, size_tool, centre_tool)
        self.held[side] = size_tool is not None

    def _sweep_ok(self, side: str, qs: np.ndarray, kind: str, q0: np.ndarray) -> bool:
        other = "right" if side == "left" else "left"
        guard = getattr(self.sim, "vertical_pick", None)
        if guard is not None:
            if side != "left" or kind != "move_l":
                return False
            for q in [self.sim.data.ctrl[self.sim.arm_act[side]], *qs]:
                xyz, rot = self.ik[side].fk(q)
                if not guard.vertical(xyz[:2], np.linalg.norm(rot - ik.down()) < 0.003):
                    return False
        bad = self.sweep.check(side, qs, self.sim.arm_q(other), self.allow, vertical_pick=guard is not None)
        if bad is None and kind == "move_j" and self.held[side]:
            axes = np.array([self.ik[side].fk(q)[1][:, 2] for q in qs])
            z0, z1 = self.ik[side].fk(q0)[1][:, 2], axes[-1]
            if not tilt_ok(axes, z0, z1):
                bad = {"wrist_flip": True, "max_tilt_deg": 20}
        if bad is not None:
            self.sim.event("command", arm=side, data={kind: "rejected_by_sweep", **bad})
            return False
        return True

    # --- perception from sensors -------------------------------------------------------------------------
    def estimate_at_stop(self, length: float, height: float) -> Estimate:
        """Parcel resting against the end stop: x from the stop rangefinder, y/width from the side gaps. Length and
        height come from the infeed gauge (zone-2 encoder and overhead rangefinder while eye_z2 is blocked)."""
        s = self.sim.sensors()
        x_lead = scene.STOP_X - (s["eye_stop"] - scene.EYE_STOP_IN)
        yl = scene.BEAM_Y - s["gap_l"]
        yr = -scene.BEAM_Y + s["gap_r"]
        c = np.array([x_lead - length / 2, (yl + yr) / 2, scene.BELT_Z + height / 2])
        return Estimate(c, np.array([length, yl - yr, height]))

    # --- motion --------------------------------------------------------------------------------------------
    def tcp(self, side: str) -> tuple[np.ndarray, np.ndarray]:
        return self.ik[side].fk(self.sim.arm_q(side))

    def tcp_cmd(self, side: str) -> tuple[np.ndarray, np.ndarray]:
        """TCP pose of the commanded joint targets (no servo sag)."""
        return self.ik[side].fk(self.sim.data.ctrl[self.sim.arm_act[side]].copy())

    def move_via(self, side: str, pos, R, z_transit: float) -> bool:
        """Rise to z_transit, cross over at that height, then descend straight to pos. When the joint move across is
        rejected (sweep or wrist flip), cross with a Cartesian move instead, which keeps the tool axis on the slerp."""
        p0, R0 = self.tcp_cmd(side)
        pos = np.asarray(pos, float)
        top = [pos[0], pos[1], z_transit]
        if not self.move_l(side, [p0[0], p0[1], max(z_transit, p0[2])], R0):
            return False
        if not (self.move_j(side, top, R) or self._via_hub(side, top, R, R0, z_transit) or self.move_l(side, top, R)):
            return False
        return self.move_l(side, pos, R)

    def _via_hub(self, side: str, top, R, R0, z_transit: float) -> bool:
        """Two shorter joint moves through the arm's hub above its own work area, keeping the current tool
        orientation to the hub; short moves keep the tool axis near the slerp (no wrist flip)."""
        hub = [*HUB[side], z_transit]
        if self.move_j(side, hub, R0) and self.move_j(side, top, R):
            return True
        # keep the current IK branch: straight lines to the hub, then to the target (rotating on the second leg)
        return self.move_l(side, hub, R0) and self.move_l(side, top, R)

    def plan_j(self, side: str, pos, R, q_from=None, seed=None) -> tuple[np.ndarray, float] | None:
        q0 = self.sim.data.ctrl[self.sim.arm_act[side]].copy() if q_from is None else q_from
        seeds = (ik.seed_for(self.ik[side], pos, q0), q0) if seed is None else (seed,)
        if seed is None and abs(q0[5]) > np.pi:
            # Near the wrist limit, solve again from the equivalent turn inside [-pi, pi].
            # Only the seed changes. The actual move starts at q0 and sweeps the full unwind.
            alternate = q0.copy()
            alternate[5] -= np.copysign(2 * np.pi, q0[5])
            seeds += (alternate, ik.seed_for(self.ik[side], pos, alternate))
        for seed in seeds:  # canonical elbow-up/wrist-down branch first
            q, ok, ep, er = self.ik[side].solve(pos, R, seed)
            if ok:
                break
        if not ok:
            return None
        T = max(0.4, 1.875 * np.max(np.abs(q - q0)) / V_JOINT)
        return q, T

    def move_j(self, side: str, pos, R, wait: bool = True, seed=None) -> bool:
        plan = self.plan_j(side, pos, R, seed=seed)
        if plan is None:
            self.sim.event("command", arm=side, data={"move_j": "ik_fail", "pos": list(map(float, pos))})
            return False
        q, T = plan
        q0 = self.sim.data.ctrl[self.sim.arm_act[side]].copy()
        # try the IK branch first, then the same pose reached by turning the base (and wrist 3) the other way round
        cands = [q]
        for k in (2 * np.pi, -2 * np.pi):
            alt = q.copy()
            alt[0] += k
            if abs(alt[0]) <= 2 * np.pi:
                cands.append(alt)
        for qc in sorted(cands, key=lambda c: np.max(np.abs(c - q0))):
            count = max(20, int(np.ceil(abs(qc[5] - q0[5]) / 0.1)))
            if self._sweep_ok(side, q0 + np.outer(np.linspace(1 / count, 1, count), qc - q0), "move_j", q0):
                q = qc
                break
        else:
            return False
        T = max(0.4, 1.875 * np.max(np.abs(q - q0)) / V_JOINT)
        self.sim.set_traj(side, [T], [q])
        return self.wait_arms() if wait else True

    def linear_ik(self, side, pos, R):
        """Solve every waypoint before changing any commands."""
        q = self.sim.data.ctrl[self.sim.arm_act[side]].copy()
        p0, R0 = self.ik[side].fk(q)
        pos = np.asarray(pos, float)
        dist = float(np.linalg.norm(pos - p0))
        n = max(2, int(np.ceil(dist / 0.01)), int(np.ceil(_log(R0.T @ np.asarray(R, float))[0] / 0.05)))
        qs = []
        for i in range(1, n + 1):
            a = i / n
            Ri = _slerp(R0, np.asarray(R, float), a)
            q, ok, ep, er = self.ik[side].solve(p0 + (pos - p0) * a, Ri, q, iters=100)
            if not ok:
                self.sim.event("command", arm=side, data={"move_l": "ik_fail", "at": a})
                return None
            qs.append(q)
        return np.array(qs), dist, _log(R0.T @ np.asarray(R, float))[0]

    def move_l(self, side: str, pos, R, speed: float = V_LIN, wait: bool = True) -> bool:
        plan = self.linear_ik(side, pos, R)
        if plan is None:
            return False
        qs, dist, angle = plan
        if not self._sweep_ok(side, qs, "move_l", qs[0]):
            return False
        n = len(qs)
        T = max(0.3, 1.875 * dist / speed, 1.875 * angle / W_LIN)
        self.sim.set_traj(side, _minjerk_times(n, T), np.array(qs))
        return self.wait_arms() if wait else True

    def wait_arms(self, timeout: float = 20.0) -> bool:
        """Run until both arms finish. A drop event during the move stops both arms where they are and fails."""
        sim = self.sim
        n0 = sum(e["kind"] == "drop" for e in sim.events)

        def dropped():
            return sum(e["kind"] == "drop" for e in sim.events) > n0

        ok = sim.run_until(lambda: dropped() or not (sim.moving("left") or sim.moving("right")), timeout)
        if dropped():
            for s in ("left", "right"):
                q = sim.arm_q(s)
                sim.set_traj(s, [1e-3], [q])
            sim.wait(0.1)
            return False
        sim.wait(0.1)  # settle servo
        return ok and not sim.estop and not dropped()

    # --- suction -------------------------------------------------------------------------------------------
    def suction_pick(self, est: Estimate, offset_x: float = 0.0, yaw: float = 0.0) -> tuple[bool, str]:
        sim = self.sim
        if sim.forks is not None and support.spacing(est.size, offset_x, yaw) is None:
            return False, "pick_interlock fork_clearance"
        R = ik.down(yaw)
        top = est.centre[2] + est.size[2] / 2
        xy = est.centre[:2] + np.array([np.cos(yaw), np.sin(yaw)]) * offset_x
        if not self.move_j("left", [*xy, top + 0.08], R):
            return False, "approach_unreachable"
        sim.wait(0.2)
        empty = sim.tool_load("left")
        sim.pick_lock = True
        try:
            for retry in (False, True):
                ok, reason = self._pick_attempt(est, offset_x, xy, top, R, empty, retry)
                if reason != "returned":
                    if ok or reason.startswith("no_seal"):
                        sim.pick_lock = False
                    elif not sim.estop:
                        sim.trigger_estop()
                    return ok, reason
            return False, "pick_interlock exhausted"
        finally:
            sim.pick_watch = None
            self._end_vertical()
            self.allow = []

    def _end_vertical(self):
        sim = self.sim
        guard = sim.vertical_pick
        sim.vertical_pick = None
        if guard is not None and np.isfinite(guard.minimum):
            sim.event("recheck", data={"minimum_rim_belt_m": guard.minimum, "failed": bool(guard.failed)})

    def _supported(self):
        s = self.sim.sensors()
        return (
            not self.sim.estop
            and not s["gauge_fault"]
            and s["belt_speed"][2] == 0
            and 0 <= s["eye_stop"] < scene.EYE_STOP_IN + 0.004
            and all(0 <= s[k] < 2 * scene.BEAM_Y for k in ("gap_l", "gap_r"))
        )

    def _pick_attempt(self, est, offset_x, xy, top, R, empty, retry):
        sim = self.sim
        high = [*xy, top + 0.08]
        compression = 0.005
        if est.size[2] < 0.026:
            ref = self.estimate_at_stop(*sim.last_gauge) if sim.last_gauge else None
            if ref is None or abs(ref.size[1] - est.size[1]) > 0.002:
                return False, "pick_interlock thin_gauge"
            sim.vertical_pick = interlocks.VerticalPick.confirm(
                sim.pick_lock,
                sim.sensors()["belt_speed"][2] == 0,
                self._supported(),
                sim.last_gauge,
                est.size,
                est.centre,
                ref.centre,
                xy,
                np.linalg.norm(R - ik.down()) < 1e-6,
            )
            if sim.vertical_pick is None:
                return False, "pick_interlock thin_column"
            compression = min(0.005, est.size[2] - 0.009)
        contact = [*xy, top - compression]
        if not self._supported() or not self.move_l("left", contact, R, speed=0.10):
            return False, "pick_interlock descent"
        if not self._supported():
            return False, "pick_interlock support"
        sim.valve[:] = True
        sim.event("vacuum", arm="left", data={"valve": "on"})
        watch = interlocks.VacuumWatch()
        ready = sim.run_until(lambda: watch.update(sim.t, sim.p) or watch.reason is not None, 0.9)
        kpa = sim.p.round(1).tolist()
        sim.log_vacuum()
        if not ready or watch.reason or not self._supported():
            sim.valve[:] = False
            sim.wait(0.2)
            partial = min(kpa) < 27.5 and max(kpa) >= 44
            if (
                not retry
                and not watch.reason
                and partial
                and self._supported()
                and self.move_l("left", high, R)
                and self._supported()
            ):
                return False, f"no_seal kPa={kpa}"
            return False, "pick_interlock seal"
        size = est.size if est.size[0] > 0 else np.array([0.12, 0.10, est.size[2]])
        self.hold("left", size, [-offset_x, 0.0, est.size[2] / 2])
        self.allow = [("phantom_left", "belt_"), ("phantom_left", "end_stop"), ("phantom_left", "guide_")]
        sim.pick_watch = watch
        if not self.move_l("left", [*xy, top + 0.02], R, speed=0.08) or watch.reason:
            return False, "pick_interlock proof_lift"
        sim.wait(0.15)
        payload = sim.tool_load("left") - empty
        sim.event("vacuum", arm="left", data={"proof_load_n": payload, "empty_load_n": empty})
        if watch.reason or not 0.15 <= payload <= 30:
            return False, "pick_interlock wrist"
        self._end_vertical()
        sim.set_holding("left", True, empty)
        if sim.forks is not None:
            return self._assisted_pick(est, offset_x, xy, top, R, empty, float(payload), watch)
        lifted = self.move_l("left", [*xy, top + 0.15], R, speed=0.15)
        sim.wait(0.2)
        if not lifted or sim.estop or not sim.holding["left"]:
            return False, "vacuum_lost_on_lift"
        if not watch.reason:
            return True, "quarantine_required" if retry else "held"
        if retry or not watch.can_return(sim.p):
            return False, "vacuum_lost_on_lift unsafe_return"
        # The reserved stop is still clear of following items. Descend vertically
        # with vacuum and the original drop watch active until support is confirmed.
        # Clear the 60 mm stop before descending. Re-seat at belt height, under suction.
        back = [xy[0] - 0.008, xy[1]]
        if not self.move_l("left", [*back, self.tcp_cmd("left")[0][2]], R, speed=0.05):
            return False, "vacuum_lost_on_lift backoff"
        if not self.move_l("left", [*back, top - 0.002], R, speed=0.13) or not watch.can_return(sim.p):
            return False, "vacuum_lost_on_lift descent"
        if not self.move_l("left", contact, R, speed=0.02):
            return False, "vacuum_lost_on_lift descent"
        if not (
            sim.holding["left"]
            and watch.can_return(sim.p)
            and self._supported()
            and max(sim.sensor(f"left_cup{i}_stroke")[0] for i in range(4)) < 0
        ):
            return False, "vacuum_lost_on_lift support"
        sim.pick_watch = None
        sim.event("recheck", arm="left", data={"supported_return": True, "kpa": sim.p.round(2).tolist()})
        self.suction_release()
        self.allow = []
        if not self.move_l("left", high, R) or not self._supported():
            return False, "pick_interlock retract"
        sim.wait(0.2)
        if not self._supported():
            return False, "pick_interlock shifted"
        return False, "returned"

    def _assisted_pick(self, est, offset_x, xy, top, R, empty, payload, watch):
        sim = self.sim
        forks = sim.forks
        # Clear the blade by 12 mm before horizontal insertion.
        if not self.move_l("left", [*xy, top + support.BASE + 0.012], R, speed=0.10) or watch.reason:
            return False, "pick_interlock clearance"
        if not forks.insert(float(est.centre[0]), payload, support.spacing(est.size, offset_x, 0.0)):
            return False, "pick_interlock preload"
        self.allow.append(("phantom_left", "support_fork_"))
        if not self.move_l("left", [*xy, top + 0.15], R, speed=0.01):
            return False, "pick_interlock transfer"
        recovered = forks.mode == "support"
        if recovered:
            if not forks.ready or sim.estop:
                return False, "vacuum_lost_on_lift support"
            sim.pick_watch = None
            self.suction_release()
            z = scene.BELT_Z + support.BASE + forks.position()[2] + est.size[2]
            if not self.move_l("left", [*xy, z + 0.004], R, speed=0.004):
                return False, "pick_interlock unload"
            if not self.move_l("left", [*xy, z + 0.05], R, speed=0.08):
                return False, "pick_interlock separation"
            sim.wait(0.8)
            if sim.estop or not forks.ready or max(sim.p) >= 1:
                return False, "pick_interlock vent"
            if not self.move_l("left", [*xy, z - 0.005], R, speed=0.06):
                return False, "pick_interlock reacquire"
            sim.valve[:] = True
            sim.event("vacuum", arm="left", data={"valve": "on"})
            watch = interlocks.VacuumWatch()
            sealed = sim.run_until(lambda: watch.update(sim.t, sim.p) or watch.reason or sim.estop, 0.9)
            sim.log_vacuum()
            if not sealed or watch.reason or sim.estop or not forks.ready:
                return False, "pick_interlock reseal"
            sim.pick_watch = watch
            self.hold("left", est.size, [-offset_x, 0.0, est.size[2] / 2])
            sim.set_holding("left", True, empty)
            forks.mode = "lower"
            # Keep the wrist still while the support takes the bellows out of compression.
            if not forks.move(2, max(0.0, forks.position()[2] - 0.01)) or sum(forks.loads()) > 0.1 or watch.reason:
                return False, "pick_interlock unload"
            if not self.move_l("left", [*xy, z + 0.025], R, speed=0.06) or watch.reason:
                return False, "vacuum_lost_on_lift regrasp"
            if not 0.15 <= sim.tool_load("left") - empty <= 30:
                return False, "pick_interlock regrasp_load"
        if watch.reason or not sim.holding["left"] or not forks.withdraw():
            return False, "pick_interlock withdrawal"
        if recovered and not self.move_l("left", [*xy, top + 0.15], R, speed=0.08):
            return False, "pick_interlock relift"
        if watch.reason or sim.estop or not sim.holding["left"]:
            return False, "vacuum_lost_on_lift"
        return True, "quarantine_required" if recovered else "held"

    def suction_release(self) -> None:
        self.sim.set_holding("left", False)
        self.hold("left", None)
        self.sim.valve[:] = False
        self.sim.event("vacuum", arm="left", data={"valve": "off"})
        self.sim.run_until(lambda: max(self.sim.p) < 1.0, 0.5)

    # --- gripper -------------------------------------------------------------------------------------------
    def grip_close(self, timeout: float = 1.0) -> tuple[bool, float]:
        """Close force-limited; success when the fingers stall with an opening > 5 mm and force near the limit."""
        sim = self.sim
        start = sim.sensors()["finger_opening"]
        steps = round(1.2 / sim.model.opt.timestep)
        for i in range(1, steps + 1):
            u = i / steps
            sim.grip(start * (1 - u**3 * (10 - 15 * u + 6 * u * u)))
            sim.step()
        fmax = float(sim.model.actuator_forcerange[sim.model.actuator("right_grip").id][1])
        prev = [sim.sensors()["finger_opening"]]

        def stalled():
            o = sim.sensors()["finger_opening"]
            v = abs(o - prev[0])
            prev[0] = o
            return v < 2e-6 and abs(sim.sensors()["grip_force"]) > 0.9 * fmax

        sim.wait(0.05)
        sim.run_until(stalled, timeout)
        o = sim.sensors()["finger_opening"]
        sim.event("grip", arm="right", data={"opening": o, "force": sim.sensors()["grip_force"]})
        sim.holding["right"], sim.grasp_opening = o > 0.005, o
        return o > 0.005, o


def phase(sim: Sim, name: str, *allow: str) -> None:
    """Announce a motion phase and the tool geoms (name prefixes) that may touch a parcel during it."""
    sim.event("mode", data={"phase": name, "allow": list(allow)})


CUPS, GRIP = "left_cup", ("right_pad_", "right_finger_")
HELD = ("carry", "handover", "regrasp", "place", "scan")  # phases in which the parcel is off the belt


def infeed(sim: Sim, cell: Cell, timeout: float = 20.0) -> Estimate | None:
    """Wait until a parcel rests against the end stop with zone 3 stopped, then estimate it from sensors."""

    def ready():
        return (
            sim.belt_cmd[2] == 0
            and sim.model.geom_surfacevel[sim.belt_ids[2], 0] == 0
            and 0 <= sim.sensors()["eye_stop"] < scene.EYE_STOP_IN + 0.004
            and len(sim.lengths) > 0
        )

    phase(sim, "infeed")
    if not sim.run_until(ready, timeout):
        return None
    sim.wait(0.2)
    est = cell.estimate_at_stop(*sim.lengths.pop(0))
    sim.event("mode", data={"item_estimate": {"centre": est.centre.tolist(), "size": est.size.tolist()}})
    return est


def left_target(est: Estimate, offset_x: float, centre, yaw: float) -> tuple[np.ndarray, np.ndarray]:
    """Left TCP pose that puts the held parcel centre at `centre` (tool down, tool x rotated by yaw)."""
    R = ik.down(yaw)
    off_tool = np.array([-offset_x, 0.0, est.size[2] / 2])  # parcel centre in the TCP frame (down() flips y, z)
    return np.asarray(centre, float) - R @ off_tool, R


def scan_bottom(sim: Sim, cell: Cell, mon, est, offset_x, standoff=0.40, yaw=0.0) -> bool:
    """Hold the parcel bottom `standoff` above the upward scanner, turned by `yaw` about the vertical (call again with
    another yaw to show scan_side a different side face). `mon` is anything with frame(tag, cam, size), or None; it
    is called once per scanner as the trigger."""
    c = [scene.SCAN[0], scene.SCAN[1], scene.BELT_Z + standoff + est.size[2] / 2]
    pos, R = left_target(est, offset_x, c, yaw)
    ok = cell.move_j("left", pos, R) or cell.move_via("left", pos, R, max(pos[2], 1.15))
    sim.event("command", arm="left", data={"skill": "scan_bottom", "ok": ok})
    if ok:
        sim.wait(0.3)
        if mon:
            for cam in ("scan_bottom", "scan_side"):
                w, h = scene.CAMERA_RES[cam]
                mon.frame(cam, cam, (h, w))
    return ok


def place_left(sim: Sim, cell: Cell, est, offset_x: float, outlet: str) -> bool:
    x, y, yaw = scene.OUTLETS[outlet]
    # Preserve the full 20 mm outlet clearance even when carrying a thin mailer.
    gap = max(0.006, 0.0205 - est.size[2])
    if gap > 0.009:
        return False
    zc = scene.BELT_Z + gap + est.size[2] / 2
    above, R = left_target(est, offset_x, [x, y, zc + 0.12], yaw)
    down_, _ = left_target(est, offset_x, [x, y, zc], yaw)
    sim.outlet_hold.add(outlet)
    try:  # an e-stop exception from a step callback must not leave the outlet paused
        phase(sim, "place_left", CUPS)
        ztr = scene.BELT_Z + 0.27 + est.size[2] + 0.005  # parcel bottom >= 0.27 m above the belt while crossing
        ok = cell.move_via("left", above, R, ztr)
        cell.allow = [("phantom_left", f"outlet_{outlet}")]  # the target plate is meant to be touched
        ok = ok and cell.move_l("left", down_, R, speed=0.12) and sim.holding["left"]
        if ok:
            cell.suction_release()
            sim.event("command", arm="left", data={"skill": "place", "outlet": outlet})
            phase(sim, "retreat")
            ok = cell.move_l("left", above, R)
    finally:
        cell.allow = []
        sim.outlet_hold.discard(outlet)
    return ok


def handover(sim: Sim, cell: Cell, est, offset_x: float, centre=H_CENTRE) -> tuple[bool, np.ndarray]:
    """Left presents the parcel, right grips across its height from the +x end, left releases and retreats.
    Returns (ok, parcel centre in the right TCP frame)."""
    L, h = est.size[0], est.size[2]
    if h > 0.13:
        sim.event("command", arm="right", data={"skill": "handover", "rejected": "height exceeds stroke"})
        return False, np.zeros(3)
    insert = 0.055
    finger_tip = centre[0] + L / 2 - insert
    cup_edge = centre[0] + offset_x + 0.04 + scene.CUP_R
    if finger_tip - cup_edge < 0.010:
        sim.event("command", arm="right", data={"skill": "handover", "rejected": "finger-cup clearance < 10 mm"})
        return False, np.zeros(3)
    pos, R = left_target(est, offset_x, centre, 0.0)
    if not cell.move_j("left", pos, R):
        return False, np.zeros(3)
    phase(sim, "handover", CUPS, *GRIP)
    Rg = grip_frame((-1, 0, 0), (0, 0, 1))
    gx = centre[0] + L / 2 - insert + 0.03  # pad centre 30 mm behind its tip
    sim.grip(min(0.14, h + 0.05))
    stand = np.array([gx + 0.14, centre[1], centre[2]])
    ok = cell.move_j("right", stand + [0.10, 0, 0.12], Rg)  # orient away from the parcel, then come in straight
    ok = ok and cell.move_l("right", stand, Rg)
    cell.allow = [("right_", "phantom_left"), ("right_", "left_cup")]  # gripper meets the presented parcel
    ok = ok and cell.move_l("right", [gx, centre[1], centre[2]], Rg, speed=0.10)
    if not ok:
        cell.allow = []
        return False, np.zeros(3)
    ok, opening = cell.grip_close()
    if not ok:
        cell.allow = []
        return False, np.zeros(3)
    off = Rg.T @ (np.asarray(centre, float) - np.array([gx, centre[1], centre[2]]))
    cell.hold("right", (est.size[1], h, L), off)  # tool x ~ world -y, tool y = world z, tool z = approach
    cell.suction_release()
    cell.allow = [("left_", "phantom_right"), ("left_", "right_")]
    p, Rl = cell.tcp("left")
    cell.move_l("left", p + [0, 0, 0.06], Rl)
    cell.allow = []
    phase(sim, "carry_right", *GRIP)
    cell.move_j("left", [0.0, 0.25, 1.25], ik.down(0))
    sim.event("command", arm="right", data={"skill": "handover", "opening": opening, "offset_tool": off})
    return True, off


def place_right(sim: Sim, cell: Cell, est, off_tool: np.ndarray, outlet: str, overhang=0.065) -> bool:
    """Right holds a parcel across its height from its +x end (approach -x). The parcel is set down with the gripped
    end overhanging the far end of the outlet plate so the lower finger never goes under the parcel on the plate;
    the outlet take-away is paused until the gripper has backed out."""
    x, y, yaw = scene.OUTLETS[outlet]
    if outlet not in scene.RIGHT_OUTLETS:
        sim.event("command", arm="right", data={"skill": "place", "rejected": f"outlet {outlet} not reachable"})
        return False
    h = est.size[2]
    Rg = grip_frame((-1, 0, 0), (0, 0, 1))
    end_x = x + scene.OUTLET_HALF[0] + overhang
    centre = np.array([end_x - est.size[0] / 2, y, scene.BELT_Z + 0.003 + h / 2])
    tcp = centre - Rg @ off_tool
    sim.outlet_hold.add(outlet)
    try:
        phase(sim, "place_right", *GRIP)
        ok = cell.move_j("right", tcp + [0, 0, 0.12], Rg)
        cell.allow = [
            ("phantom_right", f"outlet_{outlet}"),
            ("right_", f"outlet_{outlet}"),
            ("right_", f"bin_{outlet}"),
        ]
        ok = ok and cell.move_l("right", tcp, Rg, speed=0.10) and sim.holding["right"]
        if ok:
            sim.holding["right"] = False
            sim.grip(h + 0.012)
            cell.hold("right", None)
            sim.event("command", arm="right", data={"skill": "place", "outlet": outlet})
            sim.wait(0.4)
            phase(sim, "retreat")
            ok = cell.move_l("right", tcp + [0.12, 0, 0.0], Rg, speed=0.12) and cell.move_l(
                "right", tcp + [0.12, 0, 0.20], Rg
            )
            sim.grip(0.14)
    finally:
        cell.allow = []
        sim.outlet_hold.discard(outlet)
    return ok


def _Ry(a: float) -> np.ndarray:
    return np.array([[np.cos(a), 0, np.sin(a)], [0, 1, 0], [-np.sin(a), 0, np.cos(a)]])


def pitch_down(sim: Sim, cell: Cell, rise: float = 0.05) -> bool:
    """Rise and pitch the gripper -90 deg about world y: the parcel swings end over end until it hangs below the
    fingers, former bottom face towards +x. A full 180 deg pitch in one arm ends in tool/forearm self-contact and
    pitching up drives the wrist into the outlets (both found in simulation), so the left arm does the other 90 deg."""
    p, R = cell.tcp_cmd("right")
    ok = cell.move_l("right", p + [0, 0, rise], _Ry(-np.pi / 2) @ R, speed=0.2)
    sim.event("command", arm="right", data={"skill": "pitch_down", "ok": ok})
    return ok


def side_regrasp_flip(sim: Sim, cell: Cell, est: Estimate, off: np.ndarray, frame=None) -> tuple[bool, dict]:
    """After pitch_down: yaw the hanging parcel 180 deg so its former bottom faces the left arm, left sucks that face
    from the side, right releases and parks, left pitches 90 deg so the former bottom faces up. Afterwards the left
    holds the parcel with the requested axial offset retained in its swept envelope."""
    info: dict = {}
    p, R = cell.tcp_cmd("right")
    # Keep the final side approach on the negative wrist-2 branch. At x=0.38
    # the 210 mm box instead sends wrist 3 into its upper limit during pitch.
    if est.size[0] < 0.26:
        p = np.array([max(p[0], 0.42), p[1], p[2]])
    ok = cell.move_l("right", p, np.diag([-1.0, -1.0, 1.0]) @ R, speed=0.2)
    info["yaw_180"] = ok
    sim.wait(1.0)  # let the hanging parcel stop swinging before the cups touch it
    if frame:
        frame("after_pitch")
    if not ok:
        return False, info
    p, Rg = cell.tcp("right")
    centre = p + Rg @ off
    normal = Rg[:, 1]
    Rh = np.column_stack([-Rg[:, 2], -Rg[:, 0], normal])
    lip = centre - normal * (est.size[2] / 2 - 0.002)  # face centre: fingers cover only the top 55 mm
    sim.valve[:] = False
    phase(sim, "regrasp", CUPS, *GRIP)
    # pick the side-grasp IK branch that, after the later -90 deg pitch, lands on the canonical tool-down branch;
    # otherwise the left ends up in the other wrist branch and cannot reach the outlets without a wrist flip
    end = lip + [-0.05, 0, 0]
    a = cell.ik["left"]
    q_end, ok_end, *_ = a.solve(end, ik.down(0), ik.seed_for(a, end))
    seed = None
    if ok_end:  # tilt the tool from down to +x with wrist 1 only, which keeps the wrist-2 branch
        cands = [q_end + np.r_[0, 0, 0, s * np.pi / 2, 0, 0] for s in (1, -1)]
        seed = max(cands, key=lambda q: a.fk(q)[1][:, 2] @ [1.0, 0, 0])
    ok = cell.move_j("left", lip - [0.08, 0, 0], Rh, seed=seed)
    sim.wait(0.2)
    empty = sim.tool_load("left")
    cell.allow = [("left_", "phantom_right"), ("left_", "right_"), ("phantom_left", "right_")]  # both hold it
    ok = ok and cell.move_l("left", lip, Rh, speed=0.1)
    sim.valve[:] = True
    ok = ok and sim.run_until(lambda: min(sim.p) > 0.8 * scene.VACUUM_KPA, 0.8)
    sim.log_vacuum()
    info["re_suck_side"] = {"ok": ok, "kpa": sim.p.round(1).tolist()}
    if not ok:
        cell.allow = []
        return False, info
    L, W, h = est.size
    # The caller may move the cup centre below the fingers on short boxes.
    shift = off[2] - (L / 2 - 0.025)
    cell.hold("left", (L, W, h), [shift, 0.0, h / 2])
    pl, Rl = cell.tcp_cmd("left")
    pr, Rr = cell.tcp_cmd("right")
    retreat = pr - Rr[:, 2] * 0.15
    target = (pl + [-0.05, 0, 0], _Ry(np.pi / 2) @ Rl)
    pitch = cell.linear_ik("left", *target)
    if pitch is None or pitch[0][-1, 4] >= 0 or cell.linear_ik("right", retreat, Rr) is None:
        info["withdrawal_ik"] = False
        cell.allow = []
        cell.suction_release()
        return False, info
    sim.holding["right"] = False
    sim.grip(est.size[2] + 0.04)
    cell.hold("right", None)
    sim.wait(0.4)
    withdrawn = cell.move_l("right", retreat, Rr)
    cell.allow = []
    sim.set_holding("left", True, empty)
    phase(sim, "carry_left", CUPS)
    if not withdrawn or not cell.move_j("right", PARK_RIGHT, ik.down(0)):
        info["withdrawal"] = False
        return False, info
    ok = cell.move_l("left", *target, speed=0.2)
    info["rotate_up"] = ok
    return ok, info


def _slerp(R0: np.ndarray, R1: np.ndarray, a: float) -> np.ndarray:
    w, v = _log(R0.T @ R1)
    return R0 @ _exp(w * a, v)


def _log(R):
    c = np.clip((np.trace(R) - 1) / 2, -1, 1)
    th = np.arccos(c)
    if th < 1e-9:
        return 0.0, np.zeros(3)
    if np.pi - th < 1e-6:
        v = np.sqrt(np.maximum((np.diag(R) + 1) / 2, 0))
        i = int(np.argmax(v))
        v = R[:, i] + np.eye(3)[i]
        return th, v / np.linalg.norm(v)
    v = np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]]) / (2 * np.sin(th))
    return th, v


def _exp(th, v):
    if th == 0:
        return np.eye(3)
    K = np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])
    return np.eye(3) + np.sin(th) * K + (1 - np.cos(th)) * K @ K


def grip_frame(approach, opening_axis) -> np.ndarray:
    """Gripper orientation with tool z = approach direction and tool y = finger opening axis."""
    z = np.asarray(approach, float) / np.linalg.norm(approach)
    y = np.asarray(opening_axis, float)
    y = y - z * (y @ z)
    y /= np.linalg.norm(y)
    return np.column_stack([np.cross(y, z), y, z])
