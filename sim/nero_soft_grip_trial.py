"""s01 fixed, open-loop PB experiment. See NERO_SOFT_GRIP_TRIAL.md."""

import hashlib
import json
import shutil
import time
import zipfile
from pathlib import Path
from xml.etree import ElementTree as ET

import mujoco as m
import numpy as np

from sim import feed_cell, nero, nero_press, nero_trial
from sim import nero_soft_grip as grip

OUT = Path(__file__).resolve().parent / "out/nero_soft_grip/s01"
DT = 0.0005
BLOCK = 250
LIMIT = 24 * 2**30
RESERVE = 30 * 2**30
PHASES = dict(approach=5, close=2, load=1, lift=1, hold=0.5, lower=1, unload=1, back=2, home=5)
STEPS = round(sum(PHASES.values()) / DT)
SPEC = m.mjtState.mjSTATE_INTEGRATION
FIELDS = ("geom", "flex", "elem", "vert", "pos", "dist", "frame", "friction", "solref", "solimp", "dim", "efc_address")


def scene():
    root = ET.fromstring(feed_cell.build(0, ("pb",), staged=True, material="parcel_v2"))
    world = root.find("worldbody")
    for body in world.findall("body"):
        x, y, z = body.get("pos").split()
        body.set("pos", f"{float(x) + grip.STOP} {y} {z}")
    for i, y in enumerate((0.45, -0.45)):
        ET.SubElement(world, "geom", name=f"post{i}", type="box", pos=f"0 {y} -.425", size=".065 .065 .575")
    return ET.tostring(root, encoding="unicode")


def knots(push):
    arm = nero_press.Arm()
    axes, tip = grip.pinch()
    f = np.array([-push, 0, 0.18 * nero_press.G / 2])
    wrench = np.r_[f, np.cross(-grip.OPEN * axes[:, 2], f)]
    branch = []
    for sign in (1, -1):
        origin = tip + [-0.45, -sign * grip.STOP, -0.15]
        start = grip.solve(arm, np.array([-0.3 * sign, 1.3, -sign, 1, 1.5, 0, 0]), origin, axes)
        rows = []
        for axis, count in ((0, 7), (2, 5)):
            q = start
            path = []
            for k in range(count):
                q = grip.solve(arm, q, origin + np.eye(3)[axis] * k * 0.005, axes)
                _, _, jac, _ = arm.pose(q)
                offset = jac.T @ wrench / arm.gain
                finger = -float(f @ axes[:, 2]) / 1000 if push else 0.0
                path.append([np.r_[q, grip.OPEN], np.r_[offset, finger]])
            rows.append(np.array(path))
        branch.append(rows)
    return tuple(np.concatenate(pair, axis=2) for pair in zip(*branch, strict=True))


def program(push):
    side, up = knots(push)
    for phase, seconds in PHASES.items():
        n = round(seconds / DT)
        u = np.minimum(1.0, np.arange(1, n + 1) / (0.8 * n))
        u = u**3 * (10 - 15 * u + 6 * u * u)
        if phase in ("home", "back", "unload", "lower"):
            u = 1 - u
        if phase in ("approach", "home"):
            q = u[:, None] * side[-1, 0]
            q[:, [0, 8]] -= (2.2 * u * (1 - u))[:, None]
            yield phase, q, q
            continue
        path = side if phase in ("close", "back") else up
        if path is side:
            u = 1 - u
        elif phase == "hold":
            u = np.ones(n)
        scale = u if phase in ("load", "unload") else (0.0 if path is side else 1.0)
        v = (len(path) - 1) * (u if phase not in ("load", "unload") else np.zeros(n))
        j = np.minimum(v.astype(int), len(path) - 2)
        values = path[j] + (path[j + 1] - path[j]) * (v - j)[:, None, None]
        yield phase, values[:, 0], values[:, 0] + values[:, 1] * np.asarray(scale).reshape(-1, 1)


def digest(path):
    with path.open("rb") as f:
        return hashlib.file_digest(f, "sha256").hexdigest()


def save(path, arrays):
    with zipfile.ZipFile(path, "x", compression=zipfile.ZIP_DEFLATED, compresslevel=1) as archive:
        for key, array in arrays.items():
            with archive.open(key + ".npy", "w") as f:
                np.lib.format.write_array(f, np.asarray(array), allow_pickle=False)
    return dict(file=path.name, bytes=path.stat().st_size, sha256=digest(path))


def forces(addr, dim, efc):
    out = np.zeros((len(addr), 6))
    i, j = np.nonzero((addr[:, None] >= 0) & (np.arange(6) < dim[:, None]))
    out[i, j] = efc[addr[i] + j]
    return out


def capture(station, goals, targets):
    model, data = station.model, station.data
    log = {}
    count = []
    nefc = []
    state = np.empty((BLOCK + 1, m.mj_stateSize(model, SPEC)))
    m.mj_getState(model, data, state[0], SPEC)
    for k, target in enumerate(targets):
        for side, row in zip(nero.SIDES, target.reshape(2, 8), strict=True):
            station.command(side, row[:7], row[7])
        for key in ("qpos", "qvel", "ctrl"):
            log.setdefault(key, []).append(getattr(data, key).copy())
        station.step()
        m.mj_getState(model, data, state[k + 1], SPEC)
        c = data.contact
        count.append(data.ncon)
        nefc.append(data.nefc)
        for key in FIELDS:
            log.setdefault("contact_" + key, []).append(getattr(c, key).copy())
        force = forces(c.efc_address, c.dim, data.efc_force)
        if data.ncon and k == 0:
            check = np.empty(6)
            for j in (0, data.ncon - 1):
                m.mj_contactForce(model, data, j, check)
                if not np.array_equal(force[j], check):
                    raise ValueError("contact force basis mismatch")
        log.setdefault("contact_force", []).append(force)
        for key in ("efc_force", "flexvert_xpos", "xpos", "xquat", "actuator_force", "solver_niter"):
            log.setdefault(key, []).append(getattr(data, key).copy())
        log.setdefault("warnings", []).append(data.warning.number.copy())
        if data.warning.number.any():
            break
    n = len(count)
    arrays = {
        key: np.concatenate(rows) if key.startswith("contact_") or key == "efc_force" else np.array(rows)
        for key, rows in log.items()
    }
    return arrays | dict(
        goal=goals[:n],
        target=targets[:n],
        state=state[: n + 1],
        ncon=count,
        nefc=nefc,
        final_qpos=data.qpos,
        final_qvel=data.qvel,
        final_t=data.time,
    )


def metadata(station):
    model = station.model
    result = {"option_" + key: getattr(model.opt, key) for key in dir(model.opt) if not key.startswith("_")}
    for prefix, obj in (("stock_", station.arm), ("dual_", model)):
        result.update({prefix + k: v for k, v in nero_trial.compiled(obj).items()})
    for key in dir(model):
        if key.startswith(("mesh_", "flex_")) and isinstance(getattr(model, key), np.ndarray):
            result[key] = getattr(model, key)
    return result


def check_budget(extra):
    used = sum(p.stat().st_size for p in OUT.rglob("*") if p.is_file())
    if used + extra > LIMIT or shutil.disk_usage(OUT).free < RESERVE + extra:
        raise RuntimeError("recording capacity")


def run(label, push, xml):
    folder = OUT / label
    folder.mkdir()
    station = nero.Station(xml)
    model = station.model
    if model.opt.timestep != DT or model.opt.cone != m.mjtCone.mjCONE_ELLIPTIC or model.nflexvert != 105:
        raise ValueError("unexpected plant")
    info = save(folder / "model.npz", metadata(station))
    start = time.monotonic()
    first = 0
    with (folder / "ledger.jsonl").open("x") as ledger:
        print(json.dumps(info), file=ledger, flush=True)
        for phase, goals, targets in program(push):
            for i in range(0, len(goals), BLOCK):
                check_budget(256 * 2**20)
                a = capture(station, goals[i : i + BLOCK], targets[i : i + BLOCK])
                raw = sum(np.asarray(v).nbytes for v in a.values())
                check_budget(raw + 2**20)
                info = save(folder / f"{first:05d}.npz", a)
                n = len(a["ncon"])
                elapsed = time.monotonic() - start
                info.update(first=first, phase=phase, count=n, contacts=sum(a["ncon"]), raw=raw, seconds=elapsed)
                print(json.dumps(info), file=ledger, flush=True)
                first += n
                if first == BLOCK or first % 5000 == 0 or first == STEPS:
                    print(label, first, phase, info["bytes"], raw, round(elapsed, 2), flush=True)
                if a["warnings"].any():
                    raise RuntimeError("solver warning")
    if first != STEPS:
        raise ValueError("incomplete")


def main():
    if shutil.disk_usage(OUT.parent.parent).free < RESERVE + LIMIT:
        raise RuntimeError("insufficient reserve")
    OUT.mkdir(parents=True)
    xml = scene()
    (OUT / "scene.xml").write_text(xml)
    files = [
        Path(__file__),
        OUT / "scene.xml",
        *(Path(a.__file__) for a in (feed_cell, nero, nero_press, grip, nero_trial)),
    ]
    plan = dict(
        stock=nero.MANIFEST,
        version=m.__version__,
        spec=int(SPEC),
        dt=DT,
        phases=PHASES,
        sources={f.name: digest(f) for f in files},
        cases=dict(press=3.0, zero=0.0),
    )
    (OUT / "plan.json").write_text(json.dumps(plan, indent=1) + "\n")
    for label, push in plan["cases"].items():
        run(label, push, xml)


if __name__ == "__main__":
    main()
