"""Standalone component fixtures. Load physics only from the explicit CLI."""

import argparse
import json
import math
from types import SimpleNamespace

MU = 0.6
OFFSET = 0.020


def bracket(samples, theory, tolerance):
    low = None
    for load, failed in samples:
        if failed:
            if low is None:
                return dict(theory=theory, upper=load, passed=False)
            measured = (low + load) / 2
            error = abs(measured / theory - 1)
            return dict(
                theory=theory,
                lower=low,
                upper=load,
                measured=measured,
                error_pct=100 * error,
                passed=max(abs(low / theory - 1), abs(load / theory - 1)) <= tolerance + 1e-12,
            )
        low = load
    return dict(theory=theory, lower=low, passed=False)


def fixture(tool=None):
    spec = mj.MjSpec()
    spec.option.timestep = scene.DT
    spec.option.integrator = mj.mjtIntegrator.mjINT_IMPLICITFAST
    spec.option.cone = mj.mjtCone.mjCONE_ELLIPTIC
    spec.option.impratio = 10
    spec.option.fricmix = mj.mjtFricMix.mjFRICMIX_MIN
    spec.compiler.degree = False
    if tool:
        wrist = spec.worldbody.add_body(name="rig_wrist_3_link", quat=[0, 1, 0, 0])
        wrist.add_site(name="rig_attachment_site")
        tool(spec, "rig_")
    return spec


def start(spec):
    m = spec.compile()
    d = mj.MjData(m)
    mj.mj_forward(m, d)
    return m, d


def step(m, d):
    mj.mj_step(m, d)
    if any(w.number for w in d.warning):
        raise RuntimeError("MuJoCo warning")


def incline():
    samples = []
    for deg in range(15, 51):
        spec = fixture()
        a = math.radians(deg)
        q = [math.cos(a / 2), 0, math.sin(a / 2), 0]
        spec.worldbody.add_geom(type=mj.mjtGeom.mjGEOM_BOX, size=[2, 0.5, 0.02], quat=q, friction=[0.9, 0.005, 0.0001])
        pos = (0.06 * math.sin(a), 0, 0.06 * math.cos(a))
        scene.add_parcel(spec, scene.Parcel("box", (0.22, 0.16, 0.08), 1, pos, friction=MU))
        spec.body("box").quat = q
        m, d = start(spec)
        for _ in range(round(0.5 / scene.DT)):
            step(m, d)
        dx, _, dz = d.body("box").xpos - pos
        travel = 1000 * (dx * math.cos(a) - dz * math.sin(a))
        samples.append((deg, bool(travel > 2), float(travel)))
        if travel > 2:
            break
    return dict(samples=samples, **bracket([(a, b) for a, b, _ in samples], math.degrees(math.atan(MU)), 0.05))


def load_site(spec, name, axis, pos=(0, 0, 0)):
    spec.body("box").add_site(name=name, pos=pos)
    motor = spec.add_actuator(name=name, target=name, trntype=mj.mjtTrn.mjTRN_SITE)
    motor.gear[:] = [*axis, 0, 0, 0]
    motor.gainprm[0] = 1


def fingers(d):
    mid = (d.site("right_pad_a").xpos + d.site("right_pad_b").xpos) / 2
    box = d.body("box").xpos
    return dict(
        t=float(d.time),
        xyz_mm=(box * 1000).tolist(),
        relative_mm=((box - mid) * 1000).tolist(),
        normal_N=[float(d.sensor(f"right_pad_{side}_touch").data[0]) for side in "ab"],
    )


def grip(case, diagnose=False):
    spec = fixture(scene._gripper)
    for side, sign in zip("ab", (1, -1), strict=True):
        name = f"right_finger_{side}"
        spec.body(name).pos = [0, sign * 0.04, 0]
        spec.joint(name).ref = 0.04
    if case == "B11":
        motor = spec.actuator("right_grip")
        motor.gainprm[0] = 0
        motor.biasprm[:] = 0
    mu = 0 if case == "B10" else MU
    scene.add_parcel(spec, scene.Parcel("box", (0.16, 0.08, 0.08), 1, (0, 0, -scene.GRIP_TCP_Z), friction=mu))
    load_site(spec, "support", [0, 0, 1])
    m, d = start(spec)
    g = -float(m.opt.gravity[2])
    support = m.actuator("support").id
    grip_id = m.actuator("right_grip").id
    d.ctrl[support] = g
    trace = []
    for i in range(round(0.25 / scene.DT)):
        step(m, d)
        if diagnose and (i in (0, 1, 4, 9, 24, 49, 99, 124)):
            trace.append(fingers(d))
    preload = abs(float(d.actuator_force[grip_id]))
    origin = d.body("box").xpos.copy()
    pad_ids = {m.geom(f"right_pad_{side}").id for side in "ab"}
    box = m.geom("box").id
    contacts = {
        int(a): float(c.friction[0])
        for c in d.contact
        for a, b in ((c.geom1, c.geom2), (c.geom2, c.geom1))
        if a in pad_ids and b == box
    }
    ready = contacts.keys() == pad_ids and all(abs(f - mu) <= 1e-5 for f in contacts.values())
    peak = 0
    samples = []
    for load in range(10, 101, 2) if case == "B3" else [g]:
        d.ctrl[support] = g - load
        for _ in range(round((10 if case == "B2" else 0.4) / scene.DT)):
            step(m, d)
            peak = max(peak, 1000 * math.dist(origin, d.body("box").xpos))
            if diagnose:
                fall = float(origin[2] - d.body("box").xpos[2]) * 1000
                if (_ + 1) % 50 == 0 or fall > 5:
                    trace.append(dict(load=load, fall_mm=fall, **fingers(d)))
                if case == "B3" and fall > 5:
                    break
            elif case != "B2" and peak > 5:
                break
        if diagnose:
            if case == "B3" and fall > 5:
                break
            continue
        samples.append((load, peak > 5, peak))
        if peak > 5:
            break
    if diagnose:
        return dict(trace=trace)
    result = dict(samples=samples, peak_mm=peak, preload_N=preload)
    if case == "B3":
        result.update(bracket([(a, b) for a, b, _ in samples], MU * scene.GRIP_FORCE, 0.1))
    else:
        dropped = origin[2] - d.body("box").xpos[2] > 0.005
        result["passed"] = bool(
            peak <= 1 and preload > 0 if case == "B2" else dropped and (preload == 0 if case == "B11" else preload > 0)
        )
    result["pad_mu"] = contacts
    result["passed"] &= ready or case == "B11"
    return result


def vacuum(m, d):
    n = len(scene.CUP_XY)
    return SimpleNamespace(
        model=m,
        data=d,
        cup_act=[m.actuator(f"left_cup{i}_vacuum").id for i in range(n)],
        cup_axis_site=[m.site(f"left_cup{i}").id for i in range(n)],
        rim_geoms={m.geom(f"left_cup{i}_rim{k}").id: (i, k) for i in range(n) for k in range(scene.CUP_RIM_N)},
        supply=True,
        valve=[True] + [False] * (n - 1),
        p=[0.0] * n,
        seal=[0.0] * n,
        leak_extra=0.0,
    )


def rim_reading(m, d, v, force):
    lip = d.site("left_cup0")
    axis = d.body("box").xmat.reshape(3, 3)[:, 0]
    points = []
    for i, c in enumerate(d.contact):
        if not any(g in v.rim_geoms and v.rim_geoms[g][0] == 0 for g in (c.geom1, c.geom2)):
            continue
        wrench = np.zeros(6)
        mj.mj_contactForce(m, d, i, wrench)
        points.append([float((c.pos - lip.xpos) @ axis * 1000), float(wrench[0])])
    total = sum(n for _, n in points)
    return dict(
        load=force,
        kPa=float(v.p[0]),
        seal=float(v.seal[0]),
        adhesion_N=float(d.actuator_force[v.cup_act[0]]),
        lever_mm=float((d.site("pull").xpos - lip.xpos) @ axis * 1000),
        cop_mm=sum(x * n for x, n in points) / total if total else None,
        contacts=points,
    )


def cup(case, diagnose=False):
    spec = fixture(scene._suction_tool)
    x, y = scene.CUP_XY[0]
    z = -scene.CUP_LIP_Z
    if case in ("B12", "flat"):
        halves = []
        for sign in (-1, 1) if case == "B12" else (0,):
            name = f"half{sign}"
            halves.append(name)
            spec.worldbody.add_geom(
                name=name,
                type=mj.mjtGeom.mjGEOM_BOX,
                size=[0.012 if sign else 0.025, 0.025, 0.01],
                pos=[x + sign * 0.013, -y, z - 0.009],
                friction=[MU, 0.005, 0.0001],
                condim=4,
                **scene.FIRM,
            )
        m, d = start(spec)
        v = vacuum(m, d)
        hits = peak = 0
        for _ in range(round(1 / scene.DT)):
            runtime.Sim._vacuum(v)
            seen = set()
            for c in d.contact:
                for rim, other in ((c.geom1, c.geom2), (c.geom2, c.geom1)):
                    if rim in v.rim_geoms and v.rim_geoms[rim][0] == 0:
                        seen.add(m.geom(other).name)
            hits += int(set(halves) <= seen)
            step(m, d)
            peak = max(peak, abs(float(d.actuator_force[v.cup_act[0]])))
        if case == "flat":
            return dict(contact_steps=hits, peak_N=peak, passed=hits >= round(0.8 / scene.DT) and peak > 0)
        flat = cup("flat")
        return dict(
            flat=flat,
            both_steps=hits,
            peak_N=peak,
            passed=flat["passed"] and hits >= round(0.8 / scene.DT) and peak == 0,
        )
    scene.add_parcel(spec, scene.Parcel("box", (0.05, 0.05, 0.02), 0.2, (x, -y, z - 0.01), friction=MU))
    load_site(spec, "support", [0, 0, 1])
    load_site(spec, "pull", [1, 0, 0] if case == "shear" else [0, 0, -1], (OFFSET if case == "peel" else 0, 0, 0.01))
    m, d = start(spec)
    v = vacuum(m, d)
    support = m.actuator("support").id
    weight = -0.2 * float(m.opt.gravity[2])
    for i in range(round(1.2 / scene.DT)):
        d.ctrl[support] = weight + 3 * min(1, (1.2 - i * scene.DT) / 0.3)
        runtime.Sim._vacuum(v)
        step(m, d)
    pressure = float(v.p[0])
    theory = math.pi * scene.CUP_R**2 * runtime.P_SUPPLY * 1000
    if case == "shear":
        theory *= MU
    if case == "peel":
        theory *= scene.CUP_RIM_R / (scene.CUP_RIM_R + OFFSET)
    samples = []
    origin = d.body("box").xpos.copy()
    d.ctrl[support] = weight
    trace = []
    for force in range(101):
        d.ctrl[m.actuator("pull").id] = force
        for _ in range(round(0.1 / scene.DT)):
            runtime.Sim._vacuum(v)
            step(m, d)
            slip = abs(float(d.body("box").xpos[0] - origin[0]))
            failed = bool(d.actuator_force[v.cup_act[0]] <= 0 or (case == "shear" and slip > 0.002))
            if diagnose:
                if failed or _ == round(0.1 / scene.DT) - 1:
                    trace.append(dict(slip_mm=slip * 1000, **rim_reading(m, d, v, force)))
                failed = bool(d.actuator_force[v.cup_act[0]] <= 0)
            if failed:
                break
        samples.append((force, failed, slip * 1000, float(v.seal[0])))
        if failed:
            break
    if diagnose:
        return dict(trace=trace)
    return dict(kPa=pressure, samples=samples, **bracket([(a, b) for a, b, *_ in samples], theory, 0.1))


def belt():
    parcel = scene.Parcel("box", (0.22, 0.16, 0.08), 1, (-1.65, 0, scene.BELT_Z + 0.04), friction=MU)
    sim = runtime.Sim([parcel])
    m, d = sim.model, sim.data
    box = m.geom("box").id
    readings = set()
    positions = []
    detected = False
    for i in range(round(10 / scene.DT)):
        sim.step()
        if 0.4 <= i * scene.DT <= 1.4:
            positions.append(float(d.body("box").xpos[0]))
        detected |= bool(0 <= sim.sensor("eye_stop")[0] < scene.EYE_STOP_IN + 0.004)
        for c in d.contact:
            if box in (c.geom1, c.geom2) and (c.geom1 in sim.belt_ids or c.geom2 in sim.belt_ids):
                readings.add(float(c.friction[0]))
    speed = (positions[-1] - positions[0]) / ((len(positions) - 1) * scene.DT)
    front = d.body("box").xpos[0] + abs(d.body("box").xmat[:3]) @ (np.array(parcel.size) / 2)
    error = 1000 * abs(float(front - scene.STOP_X))
    stopped = bool(detected and sim.belt_state[2] == "stopped" and not sim.meter.fault)
    return dict(
        speed=speed,
        eye=detected,
        stopped=stopped,
        error_mm=error,
        declared=MU,
        actual=sorted(readings),
        B6a=bool(readings and all(math.isclose(r, MU, abs_tol=1e-8) for r in readings)),
        passed=stopped and error <= 10 and abs(speed / runtime.BELT_SPEED - 1) <= 0.02,
    )


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("case", choices=["B1", "B2", "B3", "pull", "shear", "peel", "B6", "B10", "B11", "B12"])
    parser.add_argument("--diagnose", action="store_true")
    args = parser.parse_args()
    case = args.case
    global mj, np, runtime, scene
    import mujoco as mj
    import numpy as np
    import runtime
    import scene

    if args.diagnose:
        if case not in ("B2", "B3", "pull", "shear", "peel"):
            parser.error("diagnostics require B2/B3 or a cup load")
        result = grip(case, True) if case.startswith("B") else cup(case, True)
        print(json.dumps(dict(case=case, **result), allow_nan=False))
        return 0
    if case == "B1":
        result = incline()
    elif case == "B6":
        result = belt()
    elif case in ("B2", "B3", "B10", "B11"):
        result = grip(case)
    else:
        result = cup(case)
    print(json.dumps(dict(case=case, dt=scene.DT, **result), allow_nan=False))
    return int(not result["passed"] or not result.get("B6a", True))


if __name__ == "__main__":
    raise SystemExit(main())
