"""M01. Four free bodies per world. Public sensor policy has no access to the generator or contact log.

Development physics control only: lanes come from mix_flow.decode, so no record is an operator or Skydive run.
"""

import json
from pathlib import Path

import mujoco as m
import numpy as np

from perception import feed_read, nero_print
from sim import feed_transfer_trial, feed_trial, mix_flow
from sim import nero_index as idx
from sim import nero_integrated as planner
from sim import nero_integrated_trial as prior
from sim import nero_printed as printed
from sim import nero_transfer as tr

OUT = Path(__file__).resolve().parent / "out" / "mix01"
ORDERS = {41: "LEBT", 42: "LBET", 43: "EBTL", 44: "TLBE"}
COLORS = {"L": [0.84, 0.48, 0.22, 1], "T": [0.22, 0.54, 0.65, 1], "E": [0.91, 0.77, 0.46, 1], "B": [0.6, 0.37, 0.22, 1]}


CONTROLS = {51: "L", 52: "E", 53: "B", 54: "T", 55: "EBLT", 56: "BELT", 57: "BELT"}


def controls(seed):
    frozen = {item["key"]: item for item in layout(41)}
    items = []
    front = -0.43
    for i, key in enumerate(CONTROLS[seed]):
        item = frozen[key]
        length, width, _ = item["mm"]
        mat = np.zeros(9)
        m.mju_quat2Mat(mat, np.array(item["quat"]))
        if key == "T":
            a = abs(mat.reshape(3, 3)[:2, 2])
            rx, ry = (length * a + width * np.sqrt(1 - a * a)) / 2000
        else:
            rx, ry = abs(mat.reshape(3, 3)[:2, :2]) @ np.array([length, width]) / 2000
        gap = 0 if i == 0 else 0.003 if i == 1 else 0.12
        x = front - rx - gap
        y = item["pos"][1]
        if seed == 57 and i < 2:
            y = (ry + 0.0015) * (1 if i else -1)
            if i:
                x = items[0]["pos"][0]
        front = min(front, x - rx)
        items.append(dict(item, name=f"feed_{i:03d}", pos=[x, y, item["pos"][2]], gap=gap))
    return items


def layout(seed):
    if seed in (58, 59):
        items = controls(52 if seed == 58 else 55)
        for item in items:
            item["pos"][0] -= 0.0025
        return items
    if seed in CONTROLS:
        return controls(seed)
    rng = np.random.default_rng(seed)
    front = -0.43
    items = []
    for i, key in enumerate(ORDERS[seed]):
        length, width, height, mass, yaw = {
            "L": (115, 65, 65, 0.19, -86) if seed % 2 == 0 else (90, 60, 60, 0.16, 86),
            "E": (230, 155, 12, 0.09, 0),
            "B": (400, 290, 140, 1.1, 0),
            "T": (420, 60, 60, 0.30, 85 if seed == 44 else 0),
        }[key]
        angle = np.deg2rad(yaw + rng.uniform(-2, 2))
        c, s = np.cos(angle / 2), np.sin(angle / 2)
        y = rng.uniform(0.021, 0.037) * (1 if seed % 2 == 0 else -1) if key == "L" else rng.uniform(-0.055, 0.055)
        tube = key == "T"
        quat = [c, 0.0, 0.0, s] if not tube else [v / np.sqrt(2) for v in (c, -s, c, s)]
        radius = (length * abs(np.cos(angle)) + width * abs(np.sin(angle))) / 2000
        gap = (
            0
            if not i
            else 0.003
            if i == 1 and seed == 43
            else rng.uniform(0.22, 0.25)
            if i == 1
            else rng.uniform(0.04, 0.11)
        )
        x = front - gap - radius
        front = x - radius
        items.append(
            dict(
                name=f"feed_{i:03d}",
                key=key,
                mm=[length, width, height],
                mass=mass * rng.uniform(0.94, 1.06),
                pos=[x, y, height / 2000 + 0.0002],
                quat=quat,
                gap=gap,
                print_id=(seed % 2 if key == "L" else 3 if i == 1 else 2),
            )
        )
    return items


def build(seed):
    reference = idx.spec().compile()
    idx.validate(reference)
    assembly = idx.spec()
    for i, item in enumerate(layout(seed)):
        name = item["name"]
        key = item["key"]
        tube = key == "T"
        b = assembly.worldbody.add_body(name=name) if i else assembly.body(name)
        if i:
            b.add_freejoint(name=name)
        b.pos = item["pos"]
        b.quat = item["quat"]
        half = np.array(item["mm"]) / 2000
        g = (
            b.add_geom(name=name, priority=1, solref=[0.004, 1], friction=[0.52, 0.003, 0.0001])
            if i
            else assembly.geom(name)
        )
        g.type = m.mjtGeom.mjGEOM_CYLINDER if tube else m.mjtGeom.mjGEOM_BOX
        g.size = [half[1], half[0], 0] if tube else half
        g.mass = item["mass"]
        g.rgba = COLORS[key]
        if not tube:
            nero_print.mount(assembly, b, np.maximum(half, 0.035), [(item["print_id"], "+z", 0.0)])
            mesh = assembly.mesh(name + "_paper_0")
            vertices = np.array(mesh.uservert).reshape(4, 3)
            vertices[:, :2] *= 0.055 / 0.070
            vertices[:, 2] = half[2] + 0.0001
            mesh.uservert = vertices.ravel()
    assembly.worldbody.add_camera(name="feed_top", pos=[0, 0, 1.4], fovy=45)
    for camera, (x, y) in feed_read.CAMERAS.items():
        assembly.worldbody.add_camera(name=camera, pos=[x, y, 1.4], fovy=11.5)
    model = assembly.compile()
    if (model.nu, model.neq, model.ncam, model.nsensordata, model.nq, model.opt.timestep) != (
        17,
        2,
        7,
        30,
        reference.nq + 7 * (len(layout(seed)) - 1),
        0.002,
    ):
        raise ValueError("assembly")
    for key in ("actuator_ctrlrange", "actuator_gainprm", "actuator_biasprm", "sensor_type", "eq_data"):
        np.testing.assert_array_equal(getattr(model, key), getattr(reference, key))
    for item in layout(seed):
        np.testing.assert_allclose(model.body(item["name"]).mass, item["mass"])
    return model


def run(seed):
    folder = OUT / str(seed) / "run"
    source = 44 if seed == 45 else seed
    model = build(source)
    folder.mkdir(parents=True)
    station = prior.Cell(model)
    data = station.data
    rest = planner.home(planner.press.Arm())
    receivers = np.array([model.geom("receive_" + s).id for s in idx.LANES])
    trace = {k: [] for k in "qpos qvel ctrl sensordata feed output".split()}
    contacts = []
    samples = []
    checks = []
    ranges = None
    phases = {}
    base = brake = path = lane = None
    stable = 0
    outcome = "timeout"
    for k in range(19501):
        try:
            speeds = np.zeros(5)
            command = np.r_[rest, 0.0]
            feed = (
                0.18 * planner.smooth(min(k / 200, 1.0))
                if brake is None
                else 0.18 * planner.smooth(max(0.0, 1 - (k - brake) / 200))
            )
            if base is not None:
                j = k - base
                enc = data.sensordata.copy()
                if j < 3000:
                    stable, _ = idx.controls(lane, False, j, enc, ranges, stable)
                    command[-1] = idx.target(lane) * planner.smooth(np.clip((j + 1 - 500) / 2000, 0, 1))
                else:
                    if not idx.aligned(lane, enc):
                        raise ValueError("lost lock")
                    idx.observation(enc, ranges)
                    row = path[j - 3000]
                    command = np.r_[row[16:32], idx.target(lane)]
                    speeds = prior.delivery(lane, enc, ranges, row[33])
            station.belt(feed)
            data.ctrl[:] = command
            model.geom_surfacevel[receivers, 0] = speeds
            for key in ("qpos", "qvel", "ctrl"):
                trace[key].append(getattr(data, key).copy())
            trace["feed"].append(feed)
            trace["output"].append(speeds)
            station.step()
            trace["sensordata"].append(data.sensordata.copy())
            for ci, contact in enumerate(data.contact):
                f = np.zeros(6)
                m.mj_contactForce(model, data, ci, f)
                contacts.append((k, *contact.geom, *(contact.frame.reshape(3, 3).T @ f[:3])))
            if data.warning.number.any():
                raise ValueError("solver warning")
            if k % 25 == 0:
                ranges = idx.curtain(model, data, data.sensordata[0])
            if path is not None:
                if k + 1 == phases["stop"][1]:
                    outcome = "finished"
                    break
                continue
            if k % 10 or (base is not None and k + 1 != base + 3000):
                continue
            sample = feed_transfer_trial.sample(model, data)
            samples.append(sample)
            if brake is None:
                bounds, target, reason = mix_flow.leading(sample, 0.155 if seed == 45 else 0.055)
                if (seed == 45 and reason == "spacing") or sum(bounds[:2]) / 2 >= target - 0.036:
                    brake = k + 1
                    phases["feed"] = [0, brake]
                    phases["brake"] = [brake, brake + 200]
                continue
            if seed == 45:
                if k >= 3000:
                    raise ValueError("early brake")
                continue
            if k - brake < 550:
                continue
            if base is not None:
                idx.controls(lane, False, 3000, data.sensordata, ranges, stable)
            receipt, fault = mix_flow.receipt(samples)
            obs = printed.expose(station.trigger, receipt, k)
            result = obs["result"]
            checks.append(
                dict(
                    step=k,
                    receipt=receipt,
                    fault=fault,
                    **{key: result[key] for key in ("pose", "lens", "reasons", "associated")},
                )
            )
            for name in ("wide", "narrow"):
                if obs[name] is not None:
                    tr.save(folder, f"{name}{k}.npz", obs[name])
            if fault:
                raise ValueError(fault)
            if base is None:
                lane, _ = mix_flow.decode(result)
                first = result
                base = k + 1
                phases["index"] = [base, base + 3000]
            else:
                _, stages, path = mix_flow.plan(first, result, k + 1 - base)
                phases.update({name: [a + k + 1, b + k + 1] for name, (a, b) in stages.items()})
        except ValueError as exc:
            outcome = str(exc)
            break
    trace.update(contacts=np.array(contacts), samples=np.array(samples, dtype=np.float32))
    tr.save(folder, "trace.npz", trace)
    record = dict(
        seed=seed,
        decider="local-script",
        items=layout(source),
        steps=len(trace["ctrl"]),
        outcome=outcome,
        lane=lane,
        checks=checks,
        phases=phases,
        files={p.name: feed_trial.digest(p) for p in folder.glob("*.npz")},
    )
    tr.write(folder, "report.json", json.dumps(record, allow_nan=False, indent=2).encode())
    print(seed, outcome, checks, flush=True)


if __name__ == "__main__":
    for case in (*ORDERS, 45, *CONTROLS, 58, 59):
        run(case)
