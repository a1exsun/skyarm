"""Frozen PB transport probes. No controllers, arms, state installation or solver changes."""

import hashlib
import io
import json
import os
import sys
import time
from pathlib import Path
from xml.etree import ElementTree as ET

import mujoco as m
import numpy as np

OUT = Path(__file__).resolve().parent / "out"
BASE = OUT / "solver_matrix/pb01/base.xml"
SPEC = m.mjtState.mjSTATE_INTEGRATION
PLAN = {
    "base": (500, 1, False, 0),
    "timed": (500, 1, True, 0),
    "fine": (250, 1, False, 0),
    "five": (500, 5, False, 0),
    "pool": (500, 5, False, 4),
}


def sha(path):
    if path.resolve(strict=True) != path:
        raise ValueError("redirected evidence")
    return hashlib.sha256(path.read_bytes()).hexdigest()


def scene(us, count):
    if (us, count) not in ((500, 1), (250, 1), (500, 5)):
        raise ValueError("unregistered scene")
    if sha(BASE) != "42211aaedeca0f83ebfd0b590b0f47e239a737b824cd3de97e9765eaf69de072":
        raise ValueError("source changed")
    root = ET.parse(BASE).getroot()
    world = root.find("worldbody")
    belt = world.find("geom[@name='belt']")
    belt.set("surfacevel", ".5 0 0 0 0 0")
    if us == 250:
        root.find("option").set("timestep", ".00025")
    if count == 5:
        belt.set("size", "1 1.35 .02")
        world.find("geom[@name='ridge']").set("size", ".05 1.32")
        for k, offset in enumerate((-1.0, -0.5, 0.5, 1.0)):
            src = ET.parse(BASE).getroot()
            prefix = f"lane{k}_"
            for b in src.findall("worldbody/body"):
                x, y, z = b.get("pos").split()
                b.set("pos", f"{x} {float(y) + offset:.12g} {z}")
                b.set("name", prefix + b.get("name"))
                site = b.find("site")
                site.set("name", prefix + site.get("name"))
                world.append(b)
            for t in src.findall("tendon/spatial"):
                for site in t:
                    site.set("site", prefix + site.get("site"))
                root.find("tendon").append(t)
            for f in src.findall("deformable/flex"):
                f.set("name", prefix + f.get("name"))
                f.set("body", " ".join(prefix + n for n in f.get("body").split()))
                root.find("deformable").append(f)
    return ET.tostring(root, encoding="unicode")


def dot(a, b):
    return np.sum(a * b, axis=-1)


def face_distance(tri, p):
    a, b, c = tri.transpose(1, 0, 2)
    n = np.cross(b - a, c - a)
    best = np.full(len(a), np.inf)
    inside = np.ones(len(a), bool)
    for u, v in ((a, b), (b, c), (c, a)):
        w = p - u
        edge = v - u
        inside &= dot(n, np.cross(edge, w)) >= 0
        ratio = np.clip(dot(edge, w) / dot(edge, edge), 0, 1)
        best = np.minimum(best, np.linalg.norm(w - ratio[:, None] * edge, axis=1))
    return np.where(inside, abs(dot(n, p - a)) / np.linalg.norm(n, axis=1), best)


def crossed(nodes, outer, inner):
    # One interior witness plus separating axes for all overlapping triangle boxes.
    shell = nodes[:, outer]
    sheet = nodes[:, inner]
    rays = shell - sheet[:, 0, None, :1]
    rays /= np.linalg.norm(rays, axis=-1, keepdims=True)
    a, b, c = np.moveaxis(rays, 2, 0)
    angle = np.arctan2(dot(a, np.cross(b, c)), 1 + dot(a, b) + dot(a, c) + dot(b, c)).sum(1)
    bad = abs(abs(angle) - 2 * np.pi) > 1e-5
    lo, hi = sheet.min(2), sheet.max(2)
    low, high = shell.min(2), shell.max(2)
    mask = True
    for k in (2, 0, 1):
        mask = mask & (high[:, :, None, k] >= lo[:, None, :, k]) & (low[:, :, None, k] <= hi[:, None, :, k])
    frame, i, j = np.nonzero(mask)
    if len(frame):
        p, q = shell[frame, i], sheet[frame, j]
        ep, eq = np.roll(p, 1, axis=1) - p, np.roll(q, 1, axis=1) - q
        n, r = np.cross(ep[:, 0], ep[:, 1]), np.cross(eq[:, 0], eq[:, 1])
        axes = [n, r] + [np.cross(u, v) for u in np.moveaxis(ep, 1, 0) for v in np.moveaxis(eq, 1, 0)]
        axes.extend([np.cross(n, u) for u in np.moveaxis(ep, 1, 0)])
        axes.extend([np.cross(r, u) for u in np.moveaxis(eq, 1, 0)])
        overlap = np.ones(len(frame), bool)
        for axis in axes:
            x, y = dot(p, axis[:, None]), dot(q, axis[:, None])
            overlap &= (x.max(1) >= y.min(1)) & (y.max(1) >= x.min(1))
        bad[frame[overlap]] = True
    return bad


def geometry(model, nodes, rows):
    faces = model.flex_elem.reshape(-1, 3)
    outer, inner = np.split(faces, [136])
    inner = inner + 70
    bad = crossed(nodes, outer, inner)
    pairs = np.concatenate(rows)
    t, i, j = pairs[:, :3].astype(int).T
    worst = np.zeros(len(pairs))
    for which, tri in enumerate((outer[i], inner[j])):
        delta = face_distance(nodes[t[:, None], tri], pairs[:, 4:])
        worst = np.maximum(worst, abs(delta - abs(model.flex_radius[which] + pairs[:, 3] / 2)))
    return bad, np.column_stack((pairs[worst > 0.001], worst[worst > 0.001])), worst.max(initial=0)


def probe(xml, case):
    us, count, timer, threads = PLAN[case]
    steps = (1500000 if count == 1 else 500000) // us
    model = m.MjModel.from_xml_string(xml)
    data = m.MjData(model)
    if threads:
        m.mju_threadpool(data, 4)
    m.mj_forward(model, data)
    if data.ncon or not model.flg_surfacevel:
        raise ValueError("unexpected initial contact or disabled belt")
    state = np.empty((steps + 1, m.mj_stateSize(model, SPEC)))
    m.mj_getState(model, data, state[0], SPEC)
    nodes = np.empty((steps, 105 * count, 3))
    stats = np.empty((steps, 9))
    hashes = np.empty((steps, 32), np.uint8)
    support = np.zeros((steps, count))
    pairs = []
    before = data.timer.duration.copy()
    if m.get_mjcb_time() is not None:
        raise RuntimeError("timer owned")
    start = time.perf_counter()
    try:
        if timer:
            m.set_mjcb_time(time.perf_counter)
        for k in range(steps):
            begin = time.perf_counter_ns()
            m.mj_step(model, data)
            duration = time.perf_counter_ns() - begin
            m.mj_getState(model, data, state[k + 1], SPEC)
            nodes[k] = data.flexvert_xpos
            c = data.contact
            h = hashlib.sha256()
            for value in (
                c.geom,
                c.flex,
                c.elem,
                c.vert,
                c.pos,
                c.dist,
                c.frame,
                c.friction,
                c.efc_address,
                data.efc_force,
            ):
                h.update(value.tobytes())
            hashes[k] = np.frombuffer(h.digest(), np.uint8)
            addr = c.efc_address
            load = np.zeros(len(addr))
            active = addr >= 0
            load[active] = data.efc_force[addr[active]]
            ext = (c.geom >= 0).any(1)
            bag = c.flex.max(1) // 2
            np.add.at(support[k], bag[ext], load[ext])
            cross = (~ext) & (c.flex[:, 0] // 2 != c.flex[:, 1] // 2)
            stats[k] = (
                duration,
                data.ncon,
                data.nefc,
                data.nisland,
                data.solver_niter.max(),
                -c.dist.min(initial=0),
                load.sum(),
                cross.sum(),
                data.warning.number.sum(),
            )
            if count == 1:
                mask = (~ext) & (c.flex[:, 0] != c.flex[:, 1])
                if np.any(c.elem[mask] < 0) or np.any(c.flex[mask, 0] != 0):
                    raise ValueError("unexpected interlayer order")
                pairs.append(np.column_stack((np.full(mask.sum(), k), c.elem[mask], c.dist[mask], c.pos[mask])))
    finally:
        if timer:
            m.set_mjcb_time(None)
    wall = time.perf_counter() - start
    timers = {
        name: float((data.timer.duration[i] - before[i]) * 1e6 / steps)
        for name, i in m.mjtTimer.__members__.items()
        if i.value < len(before)
    }
    result = dict(state=state, stats=stats, hashes=hashes, support=support, nodes=nodes)
    report = dict(
        wall=wall,
        step_s=stats[:, 0].sum() * 1e-9,
        median_us=np.median(stats[:, 0]) / 1000,
        p99_us=np.percentile(stats[:, 0], 99) / 1000,
        contacts=stats[:, 1].sum(),
        islands=stats[:, 3].max(),
        max_iter=stats[:, 4].max(),
        depth_mm=stats[:, 5].max() * 1000,
        peak_n=stats[:, 6].max(),
        cross_bag=stats[:, 7].sum(),
        warnings=data.warning.number.tolist(),
        timers_us=timers,
        support_gaps=[int((s[s.argmax() if not s.any() else np.flatnonzero(s)[0] :] <= 0).sum()) for s in support.T],
    )
    if count == 1:
        hits = []
        errors = []
        peak = 0
        for i in range(0, steps, 32):
            block = pairs[i : i + 32]
            for row in block:
                row[:, 0] -= i
            bad, err, high = geometry(model, nodes[i : i + 32], block)
            hits.extend((i + np.flatnonzero(bad)).tolist())
            err[:, 0] += i
            errors.append(err)
            peak = max(peak, high)
        result["off_face"] = np.concatenate(errors)
        report.update(crossings=hits, off_count=len(result["off_face"]), off_mm=peak * 1000)
    return result, report


def identical(a, b):
    return a.shape == b.shape and a.dtype == b.dtype and np.array_equal(a.view(np.uint8), b.view(np.uint8))


def measures(z, us):
    nodes = z["nodes"]
    inner = nodes[:, 70:]
    center = inner.mean(1)
    bend = np.linalg.svd(inner - center[:, None], compute_uv=False)[:, -1] * 1000 / np.sqrt(35)
    ids = [5 * i + j for i in (0, 3, 6) for j in (0, 2, 4)]
    sample = nodes[:, [2 * k + s for k in ids for s in (0, 1)] + [70 + k for k in ids]]
    v = z["state"][:-1, 316:631].reshape(len(nodes), 105, 3)
    momentum = 0.03 * v[:, :70].mean(1) + 0.15 * v[:, 70:].mean(1)
    end = 1499000 // us
    clock = np.flatnonzero(center[:, 0] >= 0.15)
    return dict(
        bend=bend.max(),
        arrival=None if not len(clock) else float(clock[0] * us * 1e-6),
        end=np.stack([center[end], (5 * center[end] + nodes[end, :70].mean(0)) / 6]),
        points=sample - sample[0],
        momentum=momentum,
    )


def main():
    if os.getpriority(os.PRIO_PROCESS, 0) != 19 or m.__version__ != "4.1.0":
        raise RuntimeError("requires nice 19 and MuJoCo 4.1.0")
    if sha(BASE.with_suffix(".npz")) != "1f8fedcf48a84f4ef971b63d3bc260ebbebfeae1ae2859bd7a30b6573090d5d1":
        raise ValueError("changed baseline")
    folder = OUT / "pb_live" / "live02"
    if folder.resolve() != folder:
        raise ValueError("redirected output")
    folder.mkdir(parents=True)

    def log(**row):
        with (folder / "ledger.jsonl").open("a") as f:
            print(json.dumps(row, allow_nan=False), file=f, flush=True)
        print(row.get("case"), row.get("status"), row.get("step_s"), flush=True)

    log(
        status="rules",
        plan=PLAN,
        source=sha(Path(__file__)),
        version=m.__version__,
        numpy=np.__version__,
        python=sys.version,
        base=sha(BASE),
        ref=sha(BASE.with_suffix(".npz")),
        registration=sha(Path(__file__).with_name("PB_LIVE.md")),
    )
    for case, (us, count, _, _) in PLAN.items():
        path = folder / f"{case}.xml"
        path.write_text(scene(us, count))
        log(status="planned", case=case, xml=sha(path))
    for case, (us, _count, _, _) in PLAN.items():
        log(status="started", case=case)
        try:
            z, r = probe((folder / f"{case}.xml").read_text(), case)
            if case in ("base", "five"):
                ref = {k: z[k] for k in ("state", "hashes")}
                duration = r["step_s"]
            if case in ("timed", "pool"):
                r.update(
                    state_equal=identical(z["state"], ref["state"]),
                    contact_equal=identical(z["hashes"], ref["hashes"]),
                    speedup=duration / r["step_s"],
                )
                del ref
            if case == "base":
                with np.load(BASE.with_suffix(".npz"), allow_pickle=False) as frozen:
                    r["original_equal"] = all(
                        identical(z["state"][:-1, a : a + 315], frozen[key]) for key, a in (("qpos", 1), ("qvel", 316))
                    )
                    r["nodes_equal"] = identical(z["nodes"], frozen["nodes"])
                old = measures(z, us)
                peak = r["peak_n"]
                r["first_500ms_s"] = z["stats"][:1000, 0].sum() * 1e-9
                r.update(bend_mm=old["bend"], arrival=old["arrival"])
            if case == "fine":
                new = measures(z, us)
                r.update(
                    bend_mm=new["bend"],
                    arrival=new["arrival"],
                    peak_fraction=abs(r["peak_n"] / peak - 1),
                    end_mm=1000 * np.linalg.norm(new["end"] - old["end"], axis=1).max(),
                    node_mm=1000 * np.linalg.norm(new["points"][::2] - old["points"], axis=2).max(),
                    momentum_ns=np.linalg.norm(new["momentum"][::2] - old["momentum"], axis=1).max(),
                )
            path = folder / f"{case}.npz"
            with io.BytesIO() as buf:
                np.savez_compressed(buf, **z)
                if sum(p.stat().st_size for p in folder.iterdir()) + buf.tell() > 511 * 2**20:
                    raise ValueError("capacity")
                path.write_bytes(buf.getbuffer())
            del z
            log(case=case, status="done", size=path.stat().st_size, digest=sha(path), **r)
        except Exception as exc:
            log(case=case, status="failed", reason=str(exc))
            raise


if __name__ == "__main__":
    main()
