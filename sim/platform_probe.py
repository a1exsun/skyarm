"""Platform probe: MuJoCo version, offscreen RGB, conveyor surfacevel forward/reverse/stop and frictionless belt.

Usage: .venv/bin/python platform_probe.py  -> prints JSON, writes out/probe.json and out/probe_rgb.png
"""

import json
import pathlib
import platform
import time

import mujoco
import numpy as np
from PIL import Image

OUT = pathlib.Path(__file__).resolve().parent / "out"

# Contact friction is the max over both geoms, so "frictionless" zeroes both.
XML = """
<mujoco>
  <option timestep="0.002" cone="elliptic" impratio="10"/>
  <visual><global offwidth="320" offheight="240"/></visual>
  <worldbody>
    <light pos="0 0 2"/>
    <geom name="belt" type="box" size="1 0.2 0.02" friction="{mu} 0.005 0.0001" rgba=".2 .2 .2 1"/>
    <body name="box" pos="0 0 0.07">
      <freejoint/>
      <geom type="box" size="0.1 0.08 0.05" mass="1" friction="{mu} 0.005 0.0001" rgba=".8 .6 .3 1"/>
    </body>
    <camera name="top" pos="0 0 1.2"/>
  </worldbody>
</mujoco>
"""


def belt_run(v: float, mu: float = 1.0, seconds: float = 2.0) -> float:
    m = mujoco.MjModel.from_xml_string(XML.format(mu=mu))
    d = mujoco.MjData(m)
    # finding: flg_surfacevel is fixed at compile time; runtime edits on a model compiled with zero need it set.
    m.flg_surfacevel = 1
    m.geom_surfacevel[m.geom("belt").id, 0] = v
    mujoco.mj_step(m, d, int(seconds / m.opt.timestep))
    return float(d.qvel[0])


def main() -> None:
    OUT.mkdir(exist_ok=True)
    r = {
        "mujoco": mujoco.__version__,
        "python": platform.python_version(),
        "machine": f"{platform.system()} {platform.machine()}",
    }
    r["belt_forward_vx"] = belt_run(0.3)
    r["belt_reverse_vx"] = belt_run(-0.3)
    r["belt_stopped_vx"] = belt_run(0.0)
    r["belt_frictionless_vx"] = belt_run(0.3, mu=0.0)
    m = mujoco.MjModel.from_xml_string(XML.format(mu=1.0))
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    t = time.perf_counter()
    with mujoco.Renderer(m, 240, 320) as ren:
        ren.update_scene(d, "top")
        rgb = ren.render()
    r["render_ms"] = round((time.perf_counter() - t) * 1e3, 1)
    r["rgb_shape"] = list(rgb.shape)
    r["rgb_mean"] = round(float(rgb.mean()), 2)
    Image.fromarray(rgb).save(OUT / "probe_rgb.png")
    assert abs(r["belt_forward_vx"] - 0.3) < 0.01 and abs(r["belt_reverse_vx"] + 0.3) < 0.01
    assert abs(r["belt_stopped_vx"]) < 1e-3 and abs(r["belt_frictionless_vx"]) < 1e-3
    assert np.ptp(rgb) > 50, "offscreen frame is blank"
    (OUT / "probe.json").write_text(json.dumps(r, indent=1))
    print(json.dumps(r, indent=1))


if __name__ == "__main__":
    main()
