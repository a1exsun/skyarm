"""Check an already verified single-parcel experiments.py recording. No resampling."""

import json
import sys

import numpy as np
from experiments import Depth


def audit(path):
    from reader import Package

    pkg = Package(path)
    static, rows = pkg.static, pkg.rows
    names = static["geom_name"].tolist()
    parcel = names.index("p")
    body = static["geom_bodyid"][parcel]
    dt = pkg.dt
    z = rows["body_pos"][:, body, 2]
    phases = np.full(len(z), "start", dtype="U32")
    for event in pkg.events:
        data = event.get("data") or {}
        if data.get("skill") == "place":
            phases[event["step"] + 1 :] = "released"
            break
        if "phase" in data:
            phases[event["step"] + 1 :] = data["phase"]
    addr = static["sensor_adr"][static["sensor_name"].tolist().index("right_finger_a_pos")]
    jaw = rows["sensor_pre"][:, addr].astype(float)
    speed = np.diff(jaw) / dt
    closing = phases[2:] == "handover"
    records = {}
    for seg in pkg.segments:
        steps = np.repeat(seg["step"], seg["contact_n_pre"])
        idx, side = np.nonzero(seg["contact_geom"] == parcel)
        for i, other in zip(idx, seg["contact_geom"][idx, 1 - side], strict=True):
            step = int(steps[i])
            geom = names[other]
            phase = "downstream" if geom.startswith("bin_") else str(phases[step])
            stat = records.setdefault((phase, geom), Depth())
            vz = (z[step - 1] - z[max(0, step - 2)]) / dt
            stat.observe(step, dt, float(-1000 * seg["contact_dist"][i]), float(seg["contact_force"][i, 0]), float(vz))
    if not records:
        raise ValueError("missing parcel contacts")
    return dict(
        ok=not any(s.fails(g) for (_, g), s in records.items()),
        closing_m_s=float(-speed[1:][closing].min()) if closing.any() else None,
        accel_m_s2=float(abs(np.diff(speed)[closing] / dt).max()) if closing.any() else None,
        min_vz=float(np.diff(z).min() / dt),
        depth=[dict(stage=h, geom=g, failed=s.fails(g), **vars(s)) for (h, g), s in records.items()],
    )


if __name__ == "__main__":
    result = audit(sys.argv[1])
    print(json.dumps(result, indent=1))
    sys.exit(0 if result["ok"] else 1)
