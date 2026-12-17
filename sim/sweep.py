"""Swept-volume pre-check for planned arm motions on a private planning model (no parcels, no simulation state).

The held parcel is a phantom box on the tool, sized from the sensor estimate. Every sampled configuration is checked
with MuJoCo collision detection at a 20 mm margin: robot and phantom against the environment, the other arm (at its
measured pose) and the arm's own upper links. Pairs named in `allow` (prefix pairs, e.g. the outlet being placed on)
are ignored. While holding, a joint move whose tool axis leaves the endpoint slerp by more than 20 deg (a wrist flip)
is rejected.
"""

import mink
import mujoco
import numpy as np
import scene
import support

MARGIN = 0.020
TILT_MAX = np.deg2rad(20.0)
TOOL_PARTS = ("left_tool", "left_cup", "right_tool", "right_finger", "phantom")
UPPER_LINKS = ("shoulder_link", "upper_arm_link", "forearm_link")


class Sweep:
    def __init__(self, forks=None, line=None):
        self.forks = forks
        spec = scene.build([], line=line)
        if forks is not None:
            support.attach(spec, scene.BELT_Z)
        # The phantom has its own jointless child body so it can be moved by body_pos (MuJoCo's per-body BVH is
        # built at compile time in body coordinates). It is compiled at the largest parcel so its bounds cover any
        # later, smaller size; parked = 1 mm cube inside the flange adapter.
        for side in ("left", "right"):
            pb = spec.body(f"{side}_tool").add_body(name=f"{side}_phantom", pos=[0, 0, 0.02])
            pb.add_geom(
                name=f"phantom_{side}", type=mujoco.mjtGeom.mjGEOM_BOX, size=[0.18, 0.18, 0.18], mass=0,
                rgba=[1, 0, 1, 0.3],
            )  # fmt: skip
        for g in spec.geoms:  # robot collision geoms get the clearance margin at build time
            b = g.parent.name
            if b.startswith(("left", "right")) and g.contype:
                g.margin = MARGIN
        self.m = spec.compile()
        self.cfg = mink.Configuration(self.m)
        m = self.m
        self.adr = {s: scene.arm_qpos_adr(m, s) for s in ("left", "right")}
        self.phantom = {s: m.geom(f"phantom_{s}").id for s in ("left", "right")}
        self.side_of = {}
        for g in range(m.ngeom):
            n = m.body(m.geom_bodyid[g]).name
            self.side_of[g] = "left" if n.startswith("left") else "right" if n.startswith("right") else None
        self.names = [m.geom(g).name or m.body(m.geom_bodyid[g]).name for g in range(m.ngeom)]
        self.bodies = [m.body(m.geom_bodyid[g]).name for g in range(m.ngeom)]
        self.hold("left", None)
        self.hold("right", None)

    def hold(self, side: str, size=None, centre_tool=None) -> None:
        """Set (or clear with size=None) the phantom parcel: full size and centre in the TCP frame."""
        g, m = self.phantom[side], self.m
        b = m.geom_bodyid[g]
        if size is None:
            m.geom_size[g] = 0.001
            m.body_pos[b] = [0, 0, 0.02]
            return
        tcp = m.site(f"{side}_tcp")
        m.geom_size[g] = np.minimum(np.asarray(size, float) / 2, 0.18)
        Rt = np.zeros(9)
        mujoco.mju_quat2Mat(Rt, tcp.quat)
        m.body_pos[b] = tcp.pos + Rt.reshape(3, 3) @ np.asarray(centre_tool, float)
        m.body_quat[b] = tcp.quat

    def check(self, side: str, qs, q_other, allow=(), vertical_pick=False) -> dict | None:
        """First violation along the sampled joint path `qs` of `side`, or None when clear."""
        m, d = self.m, self.cfg.data
        other = "right" if side == "left" else "left"
        base = np.zeros(m.nq)
        base[self.adr[other]] = q_other
        if self.forks is not None:
            for axis, value in zip(support.AXES, self.forks.position(), strict=True):
                base[m.joint(axis).qposadr[0]] = value
        for k, q in enumerate(qs):
            qq = base.copy()
            qq[self.adr[side]] = q
            self.cfg.update(qq)  # mink owns this private planning MjData
            mujoco.mj_collision(m, d)
            for i in range(d.ncon):
                c = d.contact[i]
                if c.dist >= MARGIN:
                    continue
                g1, g2 = c.geom1, c.geom2
                s1, s2 = self.side_of[g1], self.side_of[g2]
                if side not in (s1, s2):
                    continue  # the other arm against the world is not this move's business
                if s1 == s2 and not self._self_pair(g1, g2):
                    continue
                if (
                    f"{side}_pedestal" in (self.names[g1], self.names[g2])
                    and "shoulder" in self.bodies[g1] + self.bodies[g2]
                ):
                    continue  # the shoulder always sits a few mm above its own pedestal
                n1, n2 = self.names[g1], self.names[g2]
                if (
                    vertical_pick
                    and c.dist >= 0.008
                    and (
                        (n1 == "belt_z3" and n2.startswith("left_cup") and "_rim" in n2)
                        or (n2 == "belt_z3" and n1.startswith("left_cup") and "_rim" in n1)
                    )
                ):
                    continue
                if any(
                    (n1.startswith(a) and n2.startswith(b)) or (n1.startswith(b) and n2.startswith(a)) for a, b in allow
                ):
                    continue
                return {"sample": k, "of": len(qs), "pair": [n1, n2], "dist": round(float(c.dist), 4)}
        return None

    def _self_pair(self, g1: int, g2: int) -> bool:
        """Within one arm only tool or phantom against the upper links counts (UR wrist links always sit close)."""
        a, b = self.bodies[g1], self.bodies[g2]
        tool = (
            a.startswith(TOOL_PARTS) or "phantom" in self.names[g1],
            b.startswith(TOOL_PARTS) or "phantom" in self.names[g2],
        )
        upper = (a.endswith(UPPER_LINKS), b.endswith(UPPER_LINKS))
        return (tool[0] and upper[1]) or (tool[1] and upper[0])


def _match(n1: str, n2: str, a: str, b: str) -> bool:
    return (n1.startswith(a) and n2.startswith(b)) or (n1.startswith(b) and n2.startswith(a))


def tilt_ok(axes: np.ndarray, z0: np.ndarray, z1: np.ndarray) -> bool:
    """Tool z axes along a path stay within TILT_MAX of the great-circle interpolation between the endpoints."""
    n = len(axes)
    for k, z in enumerate(axes):
        a = (k + 1) / n
        ref = _nlerp(z0, z1, a)
        if np.arccos(np.clip(z @ ref, -1, 1)) > TILT_MAX:
            return False
    return True


def _nlerp(a, b, t):
    v = (1 - t) * a + t * b
    nv = np.linalg.norm(v)
    return v / nv if nv > 1e-9 else a
