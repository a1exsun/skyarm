"""Passive H06 instrumentation and command adapter. No stepping or state initialization."""

import mujoco as m
import numpy as np

from sim import nero, nero_handover_h05, nero_handover_h06, nero_press

BODIES = ("right_link7", "right_gripper_link1", "right_gripper_link2")
JOINTS = [
    side + "_" + name
    for side in nero.SIDES
    for name in [*(f"joint{i}" for i in range(1, 8)), "gripper_joint1", "gripper_joint2"]
]


def instruments():
    """One tared fixed weighing frame, three inline load cells and inertial compensation."""
    h04 = nero_handover_h05.h04
    xml = h04.trial.scene()
    belt = next(line for line in xml.splitlines() if 'name="feed_belt"' in line)
    fixed = belt.replace("/>", ' mass="0"/>')
    xml = xml.replace(belt, '<body name="deck">' + fixed + "</body>")
    spec = nero.build(xml, h04.MOUNTS)
    for name in ("deck", *BODIES):
        body = spec.body(name)
        body.add_site(name=name + "_cell", pos=[0, 0, 0] if name == "deck" else body.ipos)
        spec.add_sensor(
            name=name + "_load", type=m.mjtSensor.mjSENS_FORCE, objtype=m.mjtObj.mjOBJ_SITE, objname=name + "_cell"
        )
        if name != "deck":
            spec.add_sensor(
                name=name + "_acc",
                type=m.mjtSensor.mjSENS_ACCELEROMETER,
                objtype=m.mjtObj.mjOBJ_SITE,
                objname=name + "_cell",
            )
    for name in JOINTS:
        spec.add_sensor(
            name=name + "_rate", type=m.mjtSensor.mjSENS_JOINTVEL, objtype=m.mjtObj.mjOBJ_JOINT, objname=name
        )
    for name in JOINTS[9:16]:
        spec.add_sensor(
            name=name + "_angle", type=m.mjtSensor.mjSENS_JOINTPOS, objtype=m.mjtObj.mjOBJ_JOINT, objname=name
        )
    return spec.compile()


class Reader:
    """Calibrated local sensor axes. Only measured joint angles enter the empty-arm FK."""

    def __init__(self):
        self.arm = nero_press.Arm()
        self.mass = np.array([self.arm.model.body(name.removeprefix("right_")).mass[0] for name in BODIES])
        self.rotations = [np.eye(3)]
        for name in BODIES[1:]:
            matrix = np.zeros(9)
            m.mju_quat2Mat(matrix, self.arm.model.body(name.removeprefix("right_")).quat)
            self.rotations.append(matrix.reshape(3, 3))

    def read(self, tick, channels):
        raw = np.asarray(channels, dtype=float)
        if raw.shape != (46,) or not np.isfinite(raw).all():
            return None
        load = raw[3:21].reshape(3, 6)
        vertical = self.arm.pose(raw[-7:])[1][2]
        projection = vertical @ np.array(self.rotations)
        # Parent-on-child force minus m times specific acceleration gives the load on the environment.
        inertia = load[:, 3:] * self.mass[:, None]
        wrist = vertical @ load[0, :3] - (projection * inertia).sum()
        pads = load[1:, :3] - inertia[1:]
        rates = abs(raw[21:39].reshape(2, 9))
        return np.array(
            [tick, raw[2], wrist, *(-pads[:, 2]), (projection[1:] * pads).sum(), rates[:, :7].max(), rates[:, 7:].max()]
        )


def plan():
    phases, values = nero_handover_h05.plan("B")
    rows = values["ctrl"].copy()
    rows[:3000, 7::8] = 0.002 + (0.045 - 0.002) * rows[:3000, 7::8] / 0.045
    before = np.repeat(rows[:1], 200, axis=0)
    u = np.linspace(0, 1, 200)
    before[:, 7::8] = (0.00005 + 0.00195 * (u**3 * (10 - 15 * u + 6 * u**2)))[:, None]
    shifted = {key: [start + 200, end + 200] for key, (start, end) in phases.items()}
    return {"startup": [0, 200], **shifted}, np.vstack((before, rows))


class Commands:
    """Previous-sample interlock. Test injection modifies delivery timing only."""

    def __init__(self, case):
        if case not in ("normal", "late", "brake"):
            raise ValueError("unknown test")
        self.phases, self.rows = plan()
        self.gate = nero_handover_h06.Interlock(self.phases)
        self.case = case
        self.held = None

    def next_command(self, packet):
        tick = self.gate.clock
        first = self.phases["unload"][0]
        if self.case == "late" and first <= tick < first + 20:
            delivered = self.held
        else:
            delivered = packet
            self.held = None if packet is None else np.array(packet, copy=True)
        index = self.gate.tick(delivered, emergency=self.case == "brake" and tick == 14500)
        return index, self.rows[index].copy()
