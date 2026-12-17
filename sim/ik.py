"""Per-arm inverse kinematics with mink 1.4.0 on a private MjData (never the simulation's data)."""

import mink
import mujoco
import numpy as np
import scene


class ArmIK:
    def __init__(self, model: mujoco.MjModel, side: str):
        self.side = side
        self.site = "left_tcp" if side == "left" else "right_tcp"
        self.cfg = mink.Configuration(model)
        self.adr = scene.arm_qpos_adr(model, side)
        self.dof = np.array([model.jnt_dofadr[model.joint(f"{side}/{j}_joint").id] for j in scene._JOINTS])
        self.task = mink.FrameTask(self.site, "site", position_cost=1.0, orientation_cost=0.5)
        cost = np.zeros(model.nv)
        cost[self.dof] = 1e-3
        self.posture = mink.PostureTask(model, cost=cost)
        lo, hi = model.jnt_range[[model.joint(f"{side}/{j}_joint").id for j in scene._JOINTS]].T
        self.lo, self.hi = lo, hi
        self.limits = [mink.ConfigurationLimit(model)]

    def fk(self, q: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        qq = self.cfg.q.copy()
        qq[self.adr] = q
        self.cfg.update(qq)
        T = self.cfg.get_transform_frame_to_world(self.site, "site")
        return T.translation(), T.rotation().as_matrix()

    def solve(self, pos, R, q_seed, iters: int = 300, tol=(1e-4, 2e-3)) -> tuple[np.ndarray, bool, float, float]:
        """Return (q, ok, position error m, rotation error rad)."""
        qq = self.cfg.q.copy()
        qq[self.adr] = q_seed
        self.cfg.update(qq)
        self.posture.set_target(qq)
        target = mink.SE3.from_rotation_and_translation(
            mink.SO3.from_matrix(np.asarray(R, float)), np.asarray(pos, float)
        )
        self.task.set_target(target)
        for _ in range(iters):
            err = self.task.compute_error(self.cfg)
            if np.linalg.norm(err[:3]) < tol[0] and np.linalg.norm(err[3:]) < tol[1]:
                break
            v = mink.solve_ik(self.cfg, [self.task, self.posture], 0.05, "daqp", 1e-3, limits=self.limits)
            mask = np.zeros_like(v)
            mask[self.dof] = 1.0
            self.cfg.integrate_inplace(v * mask, 0.05)
        err = self.task.compute_error(self.cfg)
        ep, er = float(np.linalg.norm(err[:3])), float(np.linalg.norm(err[3:]))
        return self.cfg.q[self.adr].copy(), ep < 1e-3 and er < 9e-3, ep, er


def seed_for(ik_: ArmIK, pos, q_ref=None) -> np.ndarray:
    """Elbow-up, tool-down seed with the shoulder pan turned toward the target azimuth. Pan and wrist 3 are unwrapped
    to the branch nearest q_ref (default HOME) so joint moves take the short way round."""
    home = np.array(scene.HOME[ik_.side], float)
    ref = home if q_ref is None else np.asarray(q_ref, float)
    q = home.copy()
    base = np.array(scene.BASES[ik_.side][:2])
    p0 = ik_.fk(home)[0][:2] - base
    p1 = np.asarray(pos, float)[:2] - base
    q[0] += np.arctan2(p1[1], p1[0]) - np.arctan2(p0[1], p0[0])
    q[5] += q[0] - home[0]  # keep the tool yaw
    for j in (0, 5):
        q[j] = ref[j] + (q[j] - ref[j] + np.pi) % (2 * np.pi) - np.pi
    return q


def down(yaw: float = 0.0) -> np.ndarray:
    """Tool z pointing to world -z, tool x along world (cos yaw, sin yaw)."""
    c, s = np.cos(yaw), np.sin(yaw)
    return np.array([[c, s, 0.0], [s, -c, 0.0], [0.0, 0.0, -1.0]])
