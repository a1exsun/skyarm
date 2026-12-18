"""Teleoperated J02 desk: two stock NERO arms, the feed belt and one mixed parcel, moved only by atomic commands.

The operator picks an arm and moves its tool (a point on the overview image, or a jog), turns the wrist, opens or
closes the stock gripper, homes the arm, runs or stops the belt, or stops everything. The desk only solves inverse
kinematics, plays a smooth joint move, keeps joint and force limits, and refuses or stops a move that would hit the
other arm or the station. It never chooses an arm, a point, a lane or an action, and never retries.
"""

import io
import json
import math
from pathlib import Path

import mujoco
import numpy as np

from sim import feed_transfer, nero
from sim import nero_mixed as mixed
from sim import nero_press as press

SIDES = ("left", "right")
# Ready pose: tool straight down 0.35 m up, 0.2 m upstream of the belt end and 0.25 m off centre, fingers' closing line
# along the belt, each joint 16 degrees or more off a limit. Tucked there, an idle arm blocks about half as many of the
# other arm's moves as it did straight over the belt end at 0.15 m off centre (sim/test_nero_desk.py, Reach).
STANDBY = {
    "left": np.array([-1.4837, 0.0999, 0.758, 1.773, -0.2995, -0.6773, 1.2159]),
    "right": np.array([1.4837, 0.0999, -0.758, 1.773, 0.2995, 0.6773, 1.2159]),
}
HOVER = 0.05  # m above the clicked surface
# A point move goes via the point over its goal at this height (the tallest parcel is 0.20 m), rising straight up to it
# first if the tool is lower, and ends with a straight descent; the plain solve if that chain is out of reach.
# The straight line from the ready pose to a lane dropped through a 144 mm box on the way and shoved it (5038).
TRAVEL = 0.25
OPEN = press.OPEN  # finger travel; 2 x 50 mm = the stock 100 mm opening
BELT = 0.2  # m/s
SPEED = 0.5  # rad/s, fastest joint during a move
GRIP = 1.0  # s for the fingers to open or close fully
MOVE = 1.2  # s, shortest move: a held parcel slips under harder starts
SURFACES = ("feed_belt", "feed_plate", "receive_")  # fingertips may touch these, the rest of an arm may not
# End-of-belt photo-eye: two of the curtain's beams (5 and 35 mm up) across the belt 40 mm before its end, where the
# bag plate leaves a bag's front. A running
# belt stops when either is blocked, as an infeed section does: Skydive sees the page a few seconds late, and at 0.2 m/s
# a parcel it meant to stop in front of the arms rode off the end onto the Q pad (5026, 5030).
EYE_X = 0.05
JOG = (1, 5, 20, 50)  # mm
TURN = (5, 15, 45)  # degrees


# Fallback IK seeds: the standby pose and a spread of base turns, shoulder lifts and elbow bends.
SEEDS = [*STANDBY.values()] + [
    np.array([j1, j2, 0, j4, 0, 0, 0]) for j1 in (-1.5, -0.75, 0, 0.75, 1.5) for j2 in (0.4, 1.2) for j4 in (0.8, 1.8)
]


def down(now):
    """The tool pointing straight down with its fingers' closing line kept as level as it is now (arm frame)."""
    close = now[:, 2] - now[2, 2] * np.array([0.0, 0.0, 1.0])
    close = close / np.linalg.norm(close) if np.linalg.norm(close) > 1e-6 else np.array([0.0, 1.0, 0.0])
    reach = np.array([0.0, 0.0, -1.0])
    return np.column_stack((reach, np.cross(close, reach), close))


def smooth(u):
    return u**3 * (10 - 15 * u + 6 * u * u)


class Refused(ValueError):
    """A command that would leave a joint, force or clearance limit; nothing moved."""


class Desk:
    def __init__(self, seed):
        self.item = mixed.seeded(seed)
        self.seed = seed
        self.model = m = model = mixed.build(self.item, desk=True)
        self.cell = mixed.Cell(model)
        self.data = data = self.cell.data
        self.kin = press.Arm()
        self.joints = {s: [model.jnt_qposadr[model.joint(f"{s}_joint{i}").id] for i in range(1, 8)] for s in SIDES}
        self.fingers = {s: [model.jnt_qposadr[model.joint(f"{s}_gripper_joint{i}").id] for i in (1, 2)] for s in SIDES}
        self.acts = {s: [model.actuator(f"{s}_joint{i}").id for i in range(1, 8)] for s in SIDES}
        self.grippers = {s: model.actuator(f"{s}_gripper").id for s in SIDES}
        self.kin.gain = model.actuator_gainprm[self.acts["left"], 0]  # the desk's own servos (nero_mixed.STIFF)
        self.private = mujoco.MjData(model)
        self.kind = self._classify()
        self.home_pose()
        mujoco.mj_forward(model, data)
        self.base = {
            s: (data.xpos[model.body(f"{s}_base_link").id].copy(), data.xmat[model.body(f"{s}_base_link").id].copy())
            for s in SIDES
        }
        self.motion = dict.fromkeys(SIDES)
        self.aim = {s: STANDBY[s].copy() for s in SIDES}  # joint targets of the last move sent to each arm
        self.fingering = dict.fromkeys(SIDES)
        self.touching = {s: set() for s in SIDES}  # forbidden contacts already there when the arm's move began
        self.arm = "left"
        self.speed = 0.0
        self.message = "ready"
        self.history = []  # every command outcome and every contact stop, in order
        self.log = []  # every command as [sim s, selected arm, op, value, outcome], for the review after a run
        self.steps = self.commands = 0
        self.rows = {k: [] for k in ("step", "geom", "force", "frame", "dist")}
        self.blocks = []
        flexes = [m.names[m.name_flexadr[f] :].split(b"\0", 1)[0].decode() for f in range(m.nflex)]
        self.names = [m.geom(g).name or m.body(m.geom_bodyid[g]).name for g in range(m.ngeom)] + flexes
        watched = [k == "parcel" or s is not None for s, _, k in self.kind] + [True] * m.nflex
        self.watched = np.array(watched)

    def home_pose(self):
        """Initial pose only: both arms at standby, grippers open, rack parked."""
        for s in SIDES:
            for adr, q in zip(self.joints[s], STANDBY[s], strict=True):
                self.data.qpos[adr] = q  # policy: allow B2 private -- initial standby pose before the first step
            self._hold(s, STANDBY[s])
            self.data.ctrl[self.grippers[s]] = OPEN

    def _classify(self):
        """Per geom: (arm side or None, fingertip?, kind) with kind parcel, surface, base, arm or structure."""
        m = self.model
        out = []
        for g in range(m.ngeom):
            body = m.body(m.geom_bodyid[g]).name
            name = m.geom(g).name
            side = next((s for s in SIDES if body.startswith(s + "_")), None)
            if side:
                kind = "base" if body.endswith("base_link") else "arm"
            elif name.startswith("feed_000") or body.startswith("feed_000"):
                kind = "parcel"
            elif name.startswith(SURFACES):
                kind = "surface"
            else:
                kind = "structure"
            out.append((side, "gripper_link" in body, kind))
        return out

    # --- readouts --------------------------------------------------------------------------------------------------

    def q(self, side):
        return self.data.qpos[self.joints[side]].copy()

    def tool(self, side, q=None):
        """Fingertip midpoint in world metres, the heading of the fingers' closing line in degrees (0 = along the
        belt, +90 = across it) and the tool's tilt from pointing straight down in degrees."""
        tip, turn, _, _ = self.kin.pose(self.q(side) if q is None else q)
        pos, mat = self.base[side]
        axes = mat.reshape(3, 3) @ turn
        close, reach = axes[:, 2], axes[:, 0]
        yaw = math.degrees(math.atan2(close[1], close[0]))
        return pos + mat.reshape(3, 3) @ tip, (yaw + 90) % 180 - 90, math.degrees(math.acos(-np.clip(reach[2], -1, 1)))

    def gripper(self, side):
        """Finger gap in mm and what each finger presses on anything outside its own arm, in N (contact normal force).
        The stock servo's 10 N is shared by the two coupled fingers, so a squeeze reads about 5 N on each."""
        m, d = self.model, self.data
        gap = (d.qpos[self.fingers[side][0]] - d.qpos[self.fingers[side][1]]) * 1000
        bodies = [m.body(f"{side}_gripper_link{i}").id for i in (1, 2)]
        pressed, force = [0.0, 0.0], np.zeros(6)
        for i, c in enumerate(d.contact[: d.ncon]):
            ids = [m.geom_bodyid[g] if g >= 0 else -1 for g in c.geom]
            for k, body in enumerate(bodies):
                other = c.geom[1 - ids.index(body)] if body in ids else None
                if other is not None and (other < 0 or self.kind[other][0] != side):  # -1: a bag's flex skin
                    mujoco.mj_contactForce(m, d, i, force)
                    pressed[k] += force[0]
        return float(gap), pressed

    # --- planning --------------------------------------------------------------------------------------------------

    def _solve(self, side, goal, spin=0.0, line=False):
        """Joint knots that put the fingertip at a world goal. First a straight fingertip line from where the arm was
        sent, keeping its orientation turned by spin degrees about the vertical; failing that, the goal itself from a
        spread of seeds, with the tool straight down if any seed gets there, else leaning as little as the solver
        finds. A turn never leans."""
        pos, mat = self.base[side]
        mat = mat.reshape(3, 3)
        start, now, _, _ = self.kin.pose(self.aim[side])
        a = math.radians(spin)
        z = mat.T @ np.array([[math.cos(a), -math.sin(a), 0], [math.sin(a), math.cos(a), 0], [0, 0, 1]]) @ mat
        want = z @ now
        target = mat.T @ (goal - pos)
        knots = [self.aim[side]]
        for u in np.linspace(0.1, 1, 10):
            knots.append(self._ik(knots[-1], start + (target - start) * u, want, True))
            if knots[-1] is None:
                break
        else:
            return knots
        if line:
            raise Refused(f"no straight path for the {side} arm")
        turn = want if spin else down(now)
        for strict in (True, False) if not spin else (True,):
            for seed in (self.aim[side], *SEEDS):
                q = self._ik(seed, target, turn, strict)
                if q is not None:
                    return [self.aim[side], q]
        raise Refused(f"outside {side} arm reach")

    def _via(self, side, goals):
        """Joint knots through a chain of (fingertip goal, straight line only) from the last goal, or Refused."""
        aim = self.aim[side]
        knots = [aim]
        try:
            for goal, line in goals:
                knots += self._solve(side, np.asarray(goal, float), line=line)[1:]
                self.aim[side] = knots[-1]
        finally:
            self.aim[side] = aim
        return knots

    def _ik(self, q, tip, turn, strict):
        """Damped least squares. A move solves the fingertip position and only leans towards the wanted orientation
        in the joints the position leaves free; a wrist turn solves position and orientation together."""
        low, high = self.kin.low, self.kin.high
        best, since = np.inf, 0
        for _ in range(300):
            at, now, jac, _ = self.kin.pose(q)
            ep, er = tip - at, 0.5 * np.cross(now.T, turn.T).sum(axis=0)
            err = np.linalg.norm(ep) + (np.linalg.norm(er) if strict else 0)
            if np.linalg.norm(ep) < 2e-4 and (not strict or np.linalg.norm(er) < 1e-3):
                return q
            best, since = (err, 0) if err < best - 1e-6 else (best, since + 1)
            if since > 40:  # stuck against a limit or out of reach from this seed
                return None
            free = np.ones(7, bool)
            for _ in range(7):  # a joint pinned at its limit and pushed further drops out of this iteration
                if strict:
                    j = np.r_[jac[:3], jac[3:]] * free
                    dq = j.T @ np.linalg.solve(j @ j.T + 1e-4 * np.eye(6), np.r_[ep, er])
                else:
                    j = jac[:3] * free
                    pinv = j.T @ np.linalg.inv(j @ j.T + 1e-4 * np.eye(3))
                    dq = pinv @ ep + (np.eye(7) - pinv @ j) @ (0.3 * (jac[3:] * free).T @ er)
                pinned = free & (((q <= low + 1e-6) & (dq < 0)) | ((q >= high - 1e-6) & (dq > 0)))
                if not pinned.any():
                    break
                free &= ~pinned
            q = np.clip(q + np.clip(dq, -0.1, 0.1), low, high)
        return None

    def _path(self, side, knots):
        """A smooth start and stop through the knots, no joint faster than SPEED."""
        knots = np.array(knots)
        span = float(np.abs(np.diff(knots, axis=0)).max(axis=1).sum())
        steps = max(2, round(max(MOVE, span / SPEED) / press.DT))
        u = smooth(np.arange(1, steps + 1) / steps) * (len(knots) - 1)
        i = np.minimum(u.astype(int), len(knots) - 2)
        path = knots[i] + (u - i)[:, None] * (knots[i + 1] - knots[i])
        low, high = self.model.actuator_ctrlrange[self.acts[side]].T
        if np.any(path < low - 1e-9) or np.any(path > high + 1e-9):
            raise Refused("joint limit")
        self._clear(side, path[:: max(1, steps // 40)])
        return path

    def _clear(self, side, samples):
        """Kinematic clearance of the moving arm along its path, with everything else where it is now."""
        m, d = self.model, self.private
        d.qpos[:] = self.data.qpos  # policy: allow B2 private -- clearance check on a private copy
        mujoco.mj_kinematics(m, d)
        mujoco.mj_collision(m, d)
        already = self._forbidden(d, side)  # an arm already touching may still move away
        for q in samples:
            d.qpos[self.joints[side]] = q  # policy: allow B2 private -- clearance check on a private copy
            mujoco.mj_kinematics(m, d)
            mujoco.mj_collision(m, d)
            new = {k: v for k, v in self._forbidden(d, side).items() if k not in already}
            if new:
                raise Refused(f"would hit: {next(iter(new.values()))}")

    def _forbidden(self, d, side=None):
        """Contacts an arm may not make, as {(arm geom, other geom): text}: another arm, the station, or a link
        other than a fingertip on a belt or receiver. Parcels may be touched; a base on its post is not a contact."""
        m = self.model
        out = {}
        for c in d.contact[: d.ncon]:
            pair = [self.kind[g] if g >= 0 else (None, False, "parcel") for g in c.geom]  # a flex is the bag
            for (s, tip, kind), (s2, _, kind2), g, g2 in (
                (pair[0], pair[1], c.geom[0], c.geom[1]),
                (pair[1], pair[0], c.geom[1], c.geom[0]),
            ):
                if kind != "arm" or (side and s != side):
                    continue
                if kind2 == "parcel" or (kind2 == "surface" and tip) or kind2 == "base" or (kind2 == "arm" and s2 == s):
                    continue
                out[(int(g), int(g2))] = f"{s} arm with {m.geom(g2).name or m.body(m.geom_bodyid[g2]).name}"
        return out

    def reach_grid(self, side, xs, ys, z):
        """Which world points (x, y, z) this arm reaches from standby, by the same solver a click uses."""
        aim, self.aim[side] = self.aim[side], STANDBY[side].copy()
        try:
            mask = np.zeros((len(xs), len(ys)), bool)
            for i, x in enumerate(xs):
                for j, y in enumerate(ys):
                    try:
                        self._solve(side, np.array([x, y, z]))
                        mask[i, j] = True
                    except Refused:
                        pass
            return mask
        finally:
            self.aim[side] = aim

    # --- commands --------------------------------------------------------------------------------------------------

    def command(self, op, value=None):
        """One atomic operation. Returns the one-line outcome; a refused command changes nothing."""
        self.commands += 1
        arm = self.arm
        try:
            self.message = self._run(op, value)
        except Refused as exc:
            self.message = f"refused: {exc}"
        self.history.append(self.message)
        shown = np.round(np.asarray(value) * 1000).astype(int).tolist() if op == "point" else value  # point: mm
        self.log.append([round(self.data.time, 2), arm, op, shown, self.message])
        return self.message

    def _run(self, op, value):
        side = self.arm
        if op == "arm":
            if value not in SIDES:
                raise Refused("unknown arm")
            self.arm = value
            return f"{value} arm selected"
        if op == "stop":
            for s in SIDES:
                self._halt(s)
            self.speed = 0.0
            return "stopped: arms held, belt off"
        if op == "belt":
            if value not in ("run", "stop"):
                raise Refused("unknown belt command")
            if value == "run" and self.at_end():
                raise Refused("a parcel is at the belt end")
            self.speed = BELT if value == "run" else 0.0
            return f"belt {value}"
        if op == "grip":
            if value not in ("open", "close"):
                raise Refused("unknown gripper command")
            now, goal = self.data.ctrl[self.grippers[side]], OPEN if value == "open" else 0.0
            u = smooth(np.arange(1, round(GRIP / press.DT) + 1) * press.DT / GRIP)
            self.fingering[side] = [now + (goal - now) * u, 0]  # a smooth squeeze, not a snap
            return f"{side} gripper {value}"
        tip = self.tool(side, self.aim[side])[0]  # from where the arm was sent, so jogs add up without sag
        if op == "home":  # straight up to the ready height first, so the fingers never sweep the belt or a parcel
            up = tip.copy()
            up[2] = max(up[2], self.tool(side, STANDBY[side])[0][2])
            try:
                goal_q = [*self._solve(side, up), STANDBY[side]]
            except Refused:
                goal_q = [self.aim[side], STANDBY[side]]
        elif op == "jog":
            axis, mm = value
            if axis not in "xyz" or abs(mm) not in JOG:
                raise Refused("unknown jog")
            goal = tip.copy()
            goal["xyz".index(axis)] += mm / 1000
            goal_q = self._solve(side, goal)
        elif op == "turn":
            if abs(value) not in TURN:
                raise Refused("unknown turn")
            goal_q = self._solve(side, tip, value)
        elif op == "point":
            goal = np.asarray(value, float) + [0, 0, HOVER]
            high = max(goal[2], TRAVEL)
            rise = [([*tip[:2], high], True)] if tip[2] < high else []
            try:
                goal_q = self._via(side, [*rise, ([*goal[:2], high], False), (goal, True)])
            except Refused:
                goal_q = None
            try:
                goal_q = goal_q or self._solve(side, goal)
            except Refused:
                other = SIDES[1 - SIDES.index(side)]
                try:
                    self._solve(other, goal)
                except Refused:
                    raise Refused("outside both arms' reach") from None
                raise Refused(f"outside {side} arm reach, the {other} arm reaches it") from None
        else:
            raise Refused("unknown command")
        path = self._path(side, goal_q)
        if self.motion[side] is None:
            self.touching[side] = set(self._forbidden(self.data, side))
        else:  # sent while the arm still moves: it follows on from where the last move ends, as a controller queues
            track, i = self.motion[side]
            path = np.vstack([track[i:], path])
        self.motion[side] = [path, 0]
        self.aim[side] = path[-1]
        return f"{side} arm moving"

    # --- execution -------------------------------------------------------------------------------------------------

    def _hold(self, side, q):
        self.data.ctrl[self.acts[side]] = q + self.kin.pose(q)[3] / self.kin.gain

    def _halt(self, side):
        self.motion[side] = self.fingering[side] = None
        # held where it stands, within its limits: a contact can push a joint just past one, and a hold beyond it
        # would refuse every later move, home included, as "joint limit"
        self.aim[side] = np.clip(self.q(side), self.kin.low, self.kin.high)
        self._hold(side, self.aim[side])

    def step(self):
        """One 2 ms physics step: play each arm's move, stop an arm whose move hit something it may not touch."""
        for s in SIDES:
            for plays, apply in ((self.motion, lambda v, s=s: self._hold(s, v)), (self.fingering, None)):
                if plays[s] is None:
                    continue
                track, i = plays[s]
                if apply:
                    apply(track[i])
                else:
                    self.data.ctrl[self.grippers[s]] = track[i]
                plays[s][1] += 1
                if plays[s][1] == len(track):
                    plays[s] = None
        if self.speed and self.steps % 10 == 0 and self.at_end():
            self.speed = 0.0
            self.message = "belt stopped: a parcel reached the belt end"
            self.history.append(self.message)
        self.cell.belt(self.speed)
        self.cell.step()
        self._record()
        for s in SIDES:
            if self.motion[s] is None:
                continue
            new = {k: v for k, v in self._forbidden(self.data, s).items() if k not in self.touching[s]}
            if new:
                self._halt(s)
                self.message = f"stopped: {next(iter(new.values()))}"
                self.history.append(self.message)

    def at_end(self):
        """Whether the end-of-belt eye sees anything."""
        beams = [nero.ray(self.model, self.data, np.array([EYE_X, -feed_transfer.Y, z]), np.array([0.0, 1.0, 0.0]))
                 for z in feed_transfer.Z[:2]]  # fmt: skip
        return any(0 <= r <= 2 * feed_transfer.Y for r in beams)

    # --- evidence for the independent grader (evaluation/j02_landing.py) ------------------------------------------

    def _record(self):
        """Contacts that touch the parcel or an arm, every step; a flex side is numbered ngeom + flex id."""
        m, d = self.model, self.data
        for i, c in enumerate(d.contact[: d.ncon]):
            pair = [g if g >= 0 else m.ngeom + f for g, f in zip(c.geom, c.flex, strict=True)]
            if not (self.watched[pair[0]] or self.watched[pair[1]]):
                continue
            force = np.zeros(6)
            mujoco.mj_contactForce(m, d, i, force)
            for key, value in zip(self.rows, (self.steps, pair, force, c.frame, c.dist), strict=True):
                self.rows[key].append(np.array(value))
        self.steps += 1
        if self.steps % 5000 == 0:
            self._flush()

    def _flush(self):
        start = self.blocks[-1][1] if self.blocks else 0
        if start == self.steps:
            return
        arrays = {
            "contact_" + k: np.array(v) if v else np.zeros((0, 6) if k == "force" else 0) for k, v in self.rows.items()
        }
        with io.BytesIO() as buf:
            np.savez_compressed(buf, **arrays)
            self.blocks.append((start, self.steps, buf.getvalue()))
        self.rows = {k: [] for k in self.rows}

    def parcel(self):
        """Parcel centre: its body, or the centroid of a bag's flex nodes."""
        m, d = self.model, self.data
        if "feed_000" in [m.body(b).name for b in range(m.nbody)]:
            return d.xpos[m.body("feed_000").id].copy()
        nodes = [b for b in range(m.nbody) if m.body(b).name.startswith("feed_000_")]
        return d.xpos[nodes].mean(axis=0)

    def seal(self, folder):
        """Write the trace the grader reads. The folder must be new."""
        folder = Path(folder)
        folder.mkdir(parents=True)
        self._flush()
        blocks = []
        for start, end, blob in self.blocks:
            name = f"trace_{start:07d}.npz"
            (folder / name).write_bytes(blob)
            blocks.append([start, end, name])
        np.savez(folder / "final.npz", parcel=self.parcel())
        x, hx = mixed.DESK_X, mixed.DESK_LONG
        lanes = {k: [x - hx, x + hx, y - hy, y + hy] for k, (y, hy) in mixed.DESK_LANES.items()}  # graded by the COM
        report = dict(
            fixture=self.seed, steps=self.steps, blocks=blocks, geoms=self.names, commands=self.commands, lanes=lanes
        )
        (folder / "report.json").write_text(json.dumps(report))
        return folder
