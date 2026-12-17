"""Scripted skills over the runtime. The controller sees only sensors (rangefinders, belt encoder, joint positions,
vacuum, finger opening, grip force); parcel poses come from sensor estimates, never from MjData truth.
Each skill returns (ok, reason) and logs events on the Sim.
"""

import dataclasses

import ik
import numpy as np
import scene
from runtime import P_SUPPLY, Sim

V_JOINT = 1.2  # rad/s peak joint speed for free moves
V_LIN = 0.20  # m/s for Cartesian approach / retreat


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
        self.collisions: list[tuple[float, str, str]] = []

    # --- perception from sensors -------------------------------------------------------------------------
    def estimate_at_stop(self, length: float) -> Estimate:
        """Parcel resting against the end stop: x from the stop rangefinder, y/width from the side gaps, height from
        the overhead rangefinder. Length is supplied by the infeed encoder measurement (or the routing manifest)."""
        s = self.sim.sensors()
        x_lead = scene.STOP_X - (s["eye_stop"] - scene.EYE_STOP_IN)
        yl = scene.GUIDE_Y + 0.025 - s["gap_l"]
        yr = -scene.GUIDE_Y - 0.025 + s["gap_r"]
        h = 0.75 - s["height"]
        c = np.array([x_lead - length / 2, (yl + yr) / 2, scene.BELT_Z + h / 2])
        return Estimate(c, np.array([length, yl - yr, h]))

    # --- motion --------------------------------------------------------------------------------------------
    def tcp(self, side: str) -> tuple[np.ndarray, np.ndarray]:
        return self.ik[side].fk(self.sim.arm_q(side))

    def plan_j(self, side: str, pos, R, q_from=None) -> tuple[np.ndarray, float] | None:
        q0 = self.sim.data.ctrl[self.sim.arm_act[side]].copy() if q_from is None else q_from
        best = None
        for seed in (ik.seed_for(self.ik[side], pos), q0):  # canonical elbow-up/wrist-down seed first
            q, ok, ep, er = self.ik[side].solve(pos, R, seed)
            if ok and (best is None or np.max(np.abs(q - q0)) < np.max(np.abs(best - q0))):
                best = q
        if best is None:
            return None
        q = best
        T = max(0.4, 1.875 * np.max(np.abs(q - q0)) / V_JOINT)
        return q, T

    def move_j(self, side: str, pos, R, wait: bool = True) -> bool:
        plan = self.plan_j(side, pos, R)
        if plan is None:
            self.sim.event("command", arm=side, data={"move_j": "ik_fail", "pos": list(map(float, pos))})
            return False
        q, T = plan
        self.sim.set_traj(side, [T], [q])
        return self.wait_arms() if wait else True

    def move_l(self, side: str, pos, R, speed: float = V_LIN, wait: bool = True) -> bool:
        q = self.sim.data.ctrl[self.sim.arm_act[side]].copy()
        p0, R0 = self.ik[side].fk(q)
        pos = np.asarray(pos, float)
        dist = float(np.linalg.norm(pos - p0))
        n = max(2, int(np.ceil(dist / 0.01)))
        qs = []
        for i in range(1, n + 1):
            a = i / n
            Ri = _slerp(R0, np.asarray(R, float), a)
            q, ok, ep, er = self.ik[side].solve(p0 + (pos - p0) * a, Ri, q, iters=100)
            if not ok:
                self.sim.event("command", arm=side, data={"move_l": "ik_fail", "at": a})
                return False
            qs.append(q)
        T = max(0.3, 1.875 * dist / speed)
        self.sim.set_traj(side, _minjerk_times(n, T), np.array(qs))
        return self.wait_arms() if wait else True

    def wait_arms(self, timeout: float = 20.0) -> bool:
        ok = self.sim.run_until(lambda: not (self.sim.moving("left") or self.sim.moving("right")), timeout)
        self.sim.wait(0.1)  # settle servo
        return ok and not self.sim.estop

    # --- suction -------------------------------------------------------------------------------------------
    def suction_pick(self, est: Estimate, offset_x: float = 0.0, yaw: float = 0.0) -> tuple[bool, str]:
        sim = self.sim
        R = ik.down(yaw)
        top = est.centre[2] + est.size[2] / 2
        xy = est.centre[:2] + np.array([np.cos(yaw), np.sin(yaw)]) * offset_x
        if not self.move_j("left", [*xy, top + 0.08], R):
            return False, "approach_unreachable"
        if not self.move_l("left", [*xy, top - 0.005], R, speed=0.10):  # 5 mm bellows compression
            return False, "descend_failed"
        sim.valve[:] = True
        sim.event("vacuum", arm="left", data={"valve": "on"})
        ok = sim.run_until(lambda: min(sim.p) > 0.8 * P_SUPPLY, 0.8)
        sim.event("vacuum", arm="left", data={"kpa": sim.p.round(1).tolist(), "seal": sim.seal.tolist()})
        if not ok:
            sim.valve[:] = False
            self.move_l("left", [*xy, top + 0.08], R)
            return False, f"no_seal kPa={np.round(sim.p, 1).tolist()}"
        if not self.move_l("left", [*xy, top + 0.15], R, speed=0.15):
            return False, "lift_failed"
        if min(sim.p) < 0.6 * P_SUPPLY:
            return False, f"vacuum_lost_on_lift kPa={np.round(sim.p, 1).tolist()}"
        return True, "held"

    def suction_release(self) -> None:
        self.sim.valve[:] = False
        self.sim.event("vacuum", arm="left", data={"valve": "off"})
        self.sim.run_until(lambda: max(self.sim.p) < 1.0, 0.5)

    # --- gripper -------------------------------------------------------------------------------------------
    def grip_close(self, timeout: float = 1.0) -> tuple[bool, float]:
        """Close force-limited; success when the fingers stall with an opening > 5 mm and force near the limit."""
        sim = self.sim
        sim.grip(0.0)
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
        return o > 0.005, o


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
