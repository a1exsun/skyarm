"""Optional instrumented side forks. SI units. No parcel state, labels or fault inputs."""

import math

BASE = 0.082  # top of stowed forks above belt
THICK = 0.008
PITCH = 0.074
WIDTH = 0.026
EXTEND = 0.46
Y_HOME = -0.76
REACH = 0.48
LIMITS = ((-0.10, 0.06), (-0.005, 0.465), (-0.003, 0.105))
FORCES = (110, 110, 150)
AXES = ("support_x", "support_y", "support_z")


def attach(spec, belt_z):
    import mujoco as mj

    body = spec.worldbody.add_body(name="support_stage", pos=[0, Y_HOME, belt_z + BASE])
    for i, name in enumerate(AXES):
        body.add_joint(
            name=name,
            type=mj.mjtJoint.mjJNT_SLIDE,
            axis=[int(i == j) for j in range(3)],
            limited=1,
            range=list(LIMITS[i]),
            damping=15,
        )
        servo = spec.add_actuator(
            name=name,
            trntype=mj.mjtTrn.mjTRN_JOINT,
            target=name,
            ctrlrange=list(LIMITS[i]),
            ctrllimited=1,
            forcelimited=1,
            forcerange=[-FORCES[i], FORCES[i]],
            gaintype=mj.mjtGain.mjGAIN_FIXED,
            biastype=mj.mjtBias.mjBIAS_AFFINE,
        )
        servo.gainprm[0] = 80000
        # Fixed upward motor bias carries only the known 3 kg carriage, inside the same force limit.
        servo.biasprm[:3] = [29.43 if i == 2 else 0, -80000, -900]
        spec.add_sensor(
            name=name + "_pos", type=mj.mjtSensor.mjSENS_JOINTPOS, objtype=mj.mjtObj.mjOBJ_JOINT, objname=name
        )
    body.add_geom(
        name="support_bar",
        type=mj.mjtGeom.mjGEOM_BOX,
        size=[0.068, 0.012, 0.025],
        pos=[0, 0, -0.025],
        mass=1.5,
        rgba=[0.26, 0.31, 0.36, 1],
    )
    for key, sign in (("a", -1), ("b", 1)):
        pos = [sign * PITCH / 2, (REACH + 0.012) / 2, -THICK / 2]
        size = [WIDTH / 2, (REACH - 0.012) / 2, THICK / 2]
        name = "support_fork_" + key
        body.add_geom(
            name=name,
            type=mj.mjtGeom.mjGEOM_BOX,
            pos=pos,
            size=size,
            mass=0.75,
            friction=[0.45, 0.005, 0.0001],
            rgba=[0.84, 0.58, 0.15, 1],
            # Compliant contact strip. Preserve the scene's minimum friction mixing.
            solref=[0.024, 1.0],
            solimp=[0.78, 0.885, 0.001, 0.5, 2.0],
        )
        body.add_site(name=name, type=mj.mjtGeom.mjGEOM_BOX, pos=pos, size=[v + 0.001 for v in size], rgba=[0, 0, 0, 0])
        spec.add_sensor(
            name="support_load_" + key, type=mj.mjtSensor.mjSENS_TOUCH, objtype=mj.mjtObj.mjOBJ_SITE, objname=name
        )


def clamp(value, limit):
    return max(-limit, min(value, limit))


class Bearing:
    """Both probes must carry load continuously, including the instant before transfer."""

    def __init__(self, weight):
        if type(weight) not in (float, int) or not 0.15 <= weight <= 30:
            raise ValueError("invalid proof load")
        self.weight = weight
        self.seconds = 0.0
        self.failed = False

    def sample(self, loads, dt, required):
        if not isinstance(loads, (list, tuple)) or len(loads) != 2 or dt != 0.002:
            self.failed = True
            return False
        if not all(type(x) in (int, float) and math.isfinite(x) and 0 <= x <= 60 for x in loads):
            self.failed = True
            return False
        loaded = min(loads) >= 0.08 * self.weight and sum(loads) >= 0.65 * self.weight
        self.seconds = self.seconds + dt if loaded else 0.0
        self.failed |= required and not loaded
        return not self.failed and self.seconds >= 0.06

    def follow(self, z, total, dt):
        # Load the forks against the compliant bellows. Limit speed and stop at the upper travel.
        speed = clamp(0.006 * (self.weight + 2.5 - total), 0.03)
        return max(0, min(0.10, z + speed * dt))


class Forks:
    def __init__(self, sim):
        self.sim = sim
        self.axes = [sim.model.actuator(n).id for n in AXES]
        self.mode = "parked"
        self.bearing = None
        self.goal = [0.0, 0.0, 0.0]
        self.ready = False

    def position(self):
        return [float(self.sim.sensor(n + "_pos")[0]) for n in AXES]

    def loads(self):
        return [float(self.sim.sensor("support_load_" + k)[0]) for k in "ab"]

    def tick(self):
        sim = self.sim
        if sim.estop or self.mode in ("parked", "failed"):
            return
        dt = sim.model.opt.timestep
        loads = self.loads()
        total = sum(loads)
        if self.mode != "support" and (sim.pick_watch is None or (self.mode != "follow" and sim.pick_watch.reason)):
            self.mode = "failed"
            sim.trigger_estop()
            return
        if self.mode in ("preload", "follow", "support"):
            self.ready = self.bearing.sample(loads, dt, self.mode != "preload")
            if self.bearing.failed:
                if self.mode == "support":
                    sim.event("drop", arm="left", data={"reason": "support_lost", "loads": loads})
                self.mode = "failed"
                sim.event("recheck", data={"reason": "support_load", "loads": loads})
                sim.trigger_estop()
                return
            if self.mode == "follow" and sim.pick_watch.reason:
                self.mode = "support"
                sim.event("recheck", data={"support": "transfer", "loads": loads})
                sim.set_holding("left", False)
            if self.mode != "support":
                self.goal[2] = self.bearing.follow(self.goal[2], total, dt)
        elif self.mode == "insert" and total > 0.1:
            self.mode = "failed"
            sim.trigger_estop()
            return
        for i, axis in enumerate(self.axes):
            delta = self.goal[i] - sim.data.ctrl[axis]
            sim.data.ctrl[axis] += clamp(delta, (0.03 if i == 2 else 0.15) * dt)

    def move(self, axis, target):
        sim = self.sim
        if not LIMITS[axis][0] <= target <= LIMITS[axis][1] or sim.estop:
            return False
        self.goal[axis] = target
        reached = sim.run_until(lambda: sim.estop or abs(self.position()[axis] - target) < 0.0004, 5.0)
        return reached and not sim.estop

    def insert(self, x, weight):
        if self.mode != "parked" or not 0.15 <= weight <= 30:
            return False
        self.mode = "insert"
        if not self.move(0, x) or not self.move(1, EXTEND):
            return False
        self.bearing = Bearing(weight)
        self.ready = False
        self.mode = "preload"
        sim = self.sim
        sim.run_until(lambda: self.ready or sim.estop or sim.pick_watch.reason, 1.5)
        if not self.ready or sim.estop or sim.pick_watch.reason:
            return False
        self.mode = "follow"
        sim.event("recheck", data={"support": "loaded", "loads": self.loads(), "weight_n": weight})
        return True

    def withdraw(self):
        self.mode = "lower"
        if not self.move(2, 0) or sum(self.loads()) > 0.1:
            return False
        self.mode = "insert"
        if not self.move(1, 0) or not self.move(0, 0):
            return False
        self.mode = "parked"
        return True
