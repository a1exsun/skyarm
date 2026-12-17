"""Small but real MuJoCo scene with the agreed sim/runtime.py interface, for recorder tests before the cell exists.

Belt with a changing surfacevel profile, free boxes riding it, a 2-joint arm with a wrist camera, a fixed top camera,
sensors and contacts. The PLC photo-eye reads d.xpos the way a controller would; d.xpos after mj_step is the
pre-integration state, so a recorder that refreshes kinematics on the live d would change when the belt stops.
"""

import mujoco
import numpy as np

W, H = 320, 240


# label on box0's top face, same construction as sim/scene.py add_parcel: thin box, 2D texture, visual only
LABEL = """
      <geom name="box0_label" type="box" size="0.04 0.03 0.0003" pos="0 0 0.0303" material="box0_label"
            contype="0" conaffinity="0" mass="0" group="1"/>
      <camera name="label_cam" pos="0 0 0.25" fovy="40"/>"""


def xml(n_boxes: int = 3, label_png: str | None = None) -> str:
    boxes = "".join(
        f"""
    <body name="box{i}" pos="{-0.6 + 0.25 * (i % 6)} {-0.08 + 0.08 * (i // 6 % 3)} {0.07 + 0.1 * (i // 18)}">
      <freejoint/>
      <geom type="box" size="0.05 0.04 0.03" mass="0.5" friction="0.5 0.005 0.0001" rgba=".8 .6 .3 1"/>
      <site name="s{i}"/>{LABEL if i == 0 and label_png else ""}
    </body>"""
        for i in range(n_boxes)
    )
    asset = (
        f"""<asset><texture name="box0_label" type="2d" file="{label_png}"/>
    <material name="box0_label" texture="box0_label" emission="1" specular="0"/></asset>"""
        if label_png
        else ""
    )
    return f"""
<mujoco model="telemetry_scene">
  <option timestep="0.002" cone="elliptic" impratio="10"/>
  <visual><global offwidth="{W}" offheight="{H}"/></visual>
  {asset}
  <worldbody>
    <light pos="0 0 3"/>
    <geom name="floor" type="plane" size="3 3 .1" rgba=".9 .9 .9 1"/>
    <geom name="belt" type="box" pos="0 0 0.02" size="1 0.2 0.02" friction="0.8 0.005 0.0001" rgba=".2 .2 .2 1"/>
    <geom name="rail_l" type="box" pos="0 0.23 0.06" size="1 0.01 0.04"/>
    <geom name="rail_r" type="box" pos="0 -0.23 0.06" size="1 0.01 0.04"/>
    <camera name="top" pos="0 0 2.2" fovy="60"/>
    <geom name="target" type="sphere" pos="0.3 0.3 0.02" size="0.02" contype="0" conaffinity="0" rgba="0 0 1 1"/>
    <body name="base" pos="0.3 0.5 0.3">
      <joint name="yaw" type="hinge" axis="0 0 1" damping="2"/>
      <geom type="cylinder" size="0.04 0.05" mass="2"/>
      <body name="link" pos="0 0 0.05">
        <joint name="pitch" type="hinge" axis="1 0 0" damping="2"/>
        <geom type="capsule" fromto="0 0 0 0 -0.3 0" size="0.02" mass="0.5"/>
        <camera name="wrist" pos="0 -0.3 0" fovy="70"/>
        <geom name="marker" type="sphere" pos="0 -0.32 0" size="0.03" contype="0" conaffinity="0" rgba="1 0 0 1"/>
      </body>
    </body>
    {boxes}
  </worldbody>
  <actuator>
    <position name="yaw" joint="yaw" kp="40"/>
    <position name="pitch" joint="pitch" kp="40"/>
  </actuator>
  <sensor>
    <framepos name="box0_pos" objtype="body" objname="box0"/>
    <accelerometer name="box0_acc" site="s0"/>
    <jointpos name="yaw_q" joint="yaw"/>
  </sensor>
</mujoco>"""


def belt_speed(t: float) -> float:
    """Ramp up, run, step change, stop, reverse: exercises a changing surfacevel and a stopped belt."""
    if t < 0.5:
        return 0.6 * t
    if t < 1.5:
        return 0.3
    if t < 2.0:
        return 0.12
    if t < 2.4:
        return 0.0
    return -0.15


class MiniSim:
    """Same callback contract as sim/runtime.py: controller writes, mj_step, then callbacks in order."""

    def __init__(self, n_boxes: int = 3, photo_eye_x: float = -0.3, label_png: str | None = None):
        self.label_png = label_png
        self.xml = xml(n_boxes, label_png)
        self.model = mujoco.MjModel.from_xml_string(self.xml)
        self.data = mujoco.MjData(self.model)
        self.model.flg_surfacevel = 1  # compiled with zero surfacevel: must be set by hand (platform probe finding)
        self.belt = self.model.geom("belt").id
        self.box0 = self.model.body("box0").id
        self.photo_eye_x = photo_eye_x
        self.tripped = None
        self._cbs = []
        self._sinks = []
        self.n = 0

    def meta(self) -> dict:
        return {
            "belts": ["belt"],
            "cameras": {self.model.camera(i).name: [W, H] for i in range(self.model.ncam)},
            "model_xml": self.xml,
            "asset_files": [self.label_png] if self.label_png else [],
            "dt": self.model.opt.timestep,
            "seed_sha256": None,
            "clock": "continuous",
        }

    def add_step_callback(self, fn, every: int = 1) -> None:
        self._cbs.append((fn, every))

    def add_event_sink(self, fn) -> None:
        self._sinks.append(fn)

    def event(self, kind, **fields) -> None:
        for fn in self._sinks:
            fn(self.n, self.n * self.model.opt.timestep, kind, fields)

    def _control(self) -> None:
        m, d = self.model, self.data
        t = d.time
        d.ctrl[0] = 0.8 * np.sin(2.0 * t)
        d.ctrl[1] = 0.6 * np.sin(3.1 * t) - 0.3
        v = belt_speed(t)
        # photo-eye: reads d.xpos as left by the last mj_step (pre-integration), like any controller would
        if self.tripped is None and self.n and d.xpos[self.box0, 0] > self.photo_eye_x:
            self.tripped = self.n
            self.event("belt", data={"state": "stopped", "reason": "photo_eye"})
        if self.tripped is not None and self.n < self.tripped + 150:  # accumulate 0.3 s, then release
            v = 0.0
        if m.geom_surfacevel[self.belt, 0] != v:
            m.geom_surfacevel[self.belt, 0] = v

    def step(self, n: int = 1) -> None:
        for _ in range(n):
            self._control()
            mujoco.mj_step(self.model, self.data)
            self.n += 1
            for fn, every in self._cbs:
                if self.n % every == 0:
                    fn(self.model, self.data)
