"""Varied parcel infeed: four shapes x three sizes, any yaw, label up, sideways or down, QR on any face, corner or
centre, offset and partly taped. Each item runs through the G1 skills (infeed, top scan, suction pick with regrasp
retries, bottom and side scans, left place on the decoded outlet). An item the cell cannot pick or read comes back
as a "reposition" receipt with the reason; the infeed range is never narrowed to avoid it.

Usage (from sim/):  .venv/bin/python parcel_mix.py validate [--per N] [--fast]   # per class runs, pass rates
                    .venv/bin/python parcel_mix.py overview                       # out/parcel_mix/overview.png
                    .venv/bin/python parcel_mix.py mixed [--count N]              # one continuous mixed line
"""

import dataclasses
import json
import os
import subprocess
import sys
import time
from concurrent.futures import ThreadPoolExecutor

import experiments as ex
import mujoco
import numpy as np
import scene
import skills
from PIL import Image, ImageDraw

OUT = ex.HERE / "out" / "parcel_mix"
SHAPES = ("box", "flat", "tube", "bag")
SIZES = ("S", "M", "L")
# Full (x, y, z) ranges in metres and mass ranges in kg. Lengths stay below the 0.42 m belt width and the bag/flat
# heights above the 20.5 mm outlet clearance that place_left keeps (see skills.place_left).
DIMS = {
    ("box", "S"): ((0.10, 0.15), (0.08, 0.12), (0.05, 0.09), (0.2, 0.6)),
    ("box", "M"): ((0.20, 0.28), (0.14, 0.20), (0.08, 0.14), (0.6, 1.5)),
    ("box", "L"): ((0.30, 0.38), (0.22, 0.28), (0.14, 0.20), (1.5, 2.5)),  # 2.5 kg cap from the heavy box runs
    ("flat", "S"): ((0.16, 0.22), (0.11, 0.15), (0.021, 0.026), (0.05, 0.2)),
    ("flat", "M"): ((0.24, 0.30), (0.16, 0.22), (0.022, 0.035), (0.1, 0.4)),
    ("flat", "L"): ((0.32, 0.38), (0.24, 0.30), (0.025, 0.045), (0.2, 0.7)),
    ("tube", "S"): ((0.15, 0.22), (0.05, 0.06), None, (0.1, 0.3)),  # (length, diameter)
    ("tube", "M"): ((0.25, 0.32), (0.07, 0.09), None, (0.3, 0.8)),
    ("tube", "L"): ((0.34, 0.40), (0.10, 0.12), None, (0.6, 1.5)),
    ("bag", "S"): ((0.14, 0.20), (0.10, 0.14), (0.04, 0.07), (0.1, 0.4)),
    ("bag", "M"): ((0.22, 0.30), (0.16, 0.22), (0.06, 0.10), (0.3, 1.0)),
    ("bag", "L"): ((0.32, 0.38), (0.22, 0.28), (0.08, 0.13), (0.8, 2.0)),
}
COLOURS = {"box": (0.72, 0.56, 0.36, 1), "flat": (0.92, 0.90, 0.84, 1), "tube": (0.55, 0.62, 0.70, 1),
           "bag": (0.30, 0.42, 0.62, 1)}  # fmt: skip
CODES = tuple(ex.ROUTES)  # public development codes with known outlets
FACES = ("+z", "+x", "-x", "+y", "-y", "-z")


@dataclasses.dataclass
class Item:
    shape: str
    size_class: str
    size: tuple
    mass: float
    yaw: float
    code: str
    face: str  # parcel face that carries the QR label; +z up, -z down, the rest sideways
    spot: str  # centre, corner or offset
    offset: tuple
    label: float  # label edge in metres
    cover: float
    lumps: tuple = ()

    @property
    def facing(self):
        return {"+z": "up", "-z": "down"}.get(self.face, "side")


def draw(rng, shape, size_class):
    """One random item of the class. Yaw is unrestricted; the label face, spot and tape are drawn independently."""
    a, b, c, (m0, m1) = DIMS[shape, size_class]
    if shape == "tube":
        d = rng.uniform(*b)
        size = (rng.uniform(*a), d, d)
    else:
        size = (rng.uniform(*a), rng.uniform(*b), rng.uniform(*c))
    face = FACES[rng.integers(len(FACES))]
    if shape == "flat":  # an envelope has no printable rim: up or down only
        face = ("+z", "-z")[rng.integers(2)]
    u, v, n = (np.abs(col) for col in scene.face_frame(face).T)
    fu, fv = u @ size / 2, v @ size / 2  # face half extents
    label = float(np.clip(min(fu, fv) * 2 - 0.01, 0.045, 0.09))
    mu, mv = max(fu - label / 2 - 0.004, 0.0), max(fv - label / 2 - 0.004, 0.0)
    spot = ("centre", "corner", "offset")[rng.integers(3)]
    if spot == "centre":
        offset = (0.0, 0.0)
    elif spot == "corner":
        offset = (mu * rng.choice([-1, 1]), mv * rng.choice([-1, 1]))
    else:
        offset = (rng.uniform(-mu, mu), rng.uniform(-mv, mv))
    cover = float(rng.choice([0.0, 0.0, rng.uniform(0.08, 0.2)]))  # one in three partly taped
    lumps = ()
    if shape == "bag":  # soft-bag skin approximated by ellipsoid bulges at the lower edges, away from the top face
        lumps = tuple(
            (sx * size[0] * rng.uniform(0.2, 0.4), sy * size[1] * rng.uniform(0.3, 0.45), -size[2] * 0.2,
             size[0] * 0.15, size[1] * 0.12, size[2] * 0.3)
            for sx, sy in ((-1, -1), (1, 1), (rng.choice([-1, 1]), -1))
        )  # fmt: skip
    return Item(shape, size_class, tuple(float(s) for s in size), float(rng.uniform(m0, m1)),
                float(rng.uniform(-np.pi, np.pi)), CODES[rng.integers(len(CODES))], face, spot,
                tuple(float(o) for o in offset), label, cover, lumps)  # fmt: skip


def parcel(item, name="p", pos=None):
    lab = scene.Label(item.face, ex.label_png(item.code, "qr"), (item.label, item.label), item.offset, item.cover)
    pos = pos if pos is not None else (-1.75, 0.0, scene.BELT_Z + item.size[2] / 2 + 0.002)
    return scene.Parcel(name, item.size, item.mass, pos, item.yaw, [lab], COLOURS[item.shape], 0.6, item.shape,
                        item.lumps)  # fmt: skip


class Pace:
    """Hold physics to 1x wall clock (step callback)."""

    def __init__(self, sim):
        self.sim, self.t0 = sim, time.perf_counter()

    def __call__(self, m, d):
        ahead = d.time - (time.perf_counter() - self.t0)
        if ahead > 0.02:
            time.sleep(ahead)


def run(args):
    """Run one item. Returns pick, scan and place results and a receipt."""
    item, name, realtime = args
    sim, cell, mon, scan = ex._start(name, [parcel(item)])
    if realtime:
        sim.add_step_callback(Pace(sim))
    t0 = time.perf_counter()
    rep = dict(item=dataclasses.asdict(item), facing=item.facing, steps=[])
    est = skills.infeed(sim, cell)
    if est is None:
        return finish(
            sim, mon, rep, t0, receipt="reposition", why=f"infeed: {sim.sensors()['gauge_fault'] or 'not at the stop'}"
        )
    rep["estimate"] = {"centre": est.centre.tolist(), "size": est.size.tolist()}
    scan.frame("before_pick", "scan_top", scene.CAMERA_RES["scan_top"][::-1])
    picked, offset = False, 0.0
    # Regrasp: the cups move along the long axis before the item is given up (labels, lumps or curvature leak).
    for offset in (0.0, -0.03, 0.03, -0.06):
        skills.phase(sim, "pick", ex.CUPS)
        picked, why = cell.suction_pick(est, offset_x=offset)
        rep["steps"].append(["suction_pick", offset, picked, why, sim.t])
        if picked or sim.estop:
            break
    rep["pick"] = bool(picked)
    if picked:
        skills.phase(sim, "carry_left", ex.CUPS)
        rep["scan_moves"] = bool(ex.covered_scan(sim, cell, scan, est, offset))
    outlet, why = scan.route()
    rep["read"] = sorted({t for r in scan.reads for t in r["texts"]})
    rep["scan"] = rep["read"] == [item.code]
    rep["outlet"] = outlet
    if not picked:
        return finish(sim, mon, rep, t0, receipt="reposition", why=f"pick: {rep['steps'][-1][3]}")
    ok = skills.place_left(sim, cell, est, offset, outlet)
    rep["steps"].append(["place_left", outlet, ok, sim.t])
    sim.wait(3.0)
    got = mon.outlet_of("p")
    rep["outlet_truth"] = got
    rep["place"] = bool(ok and got == outlet and not any(e["kind"] == "drop" for e in sim.events))
    if not rep["scan"]:
        return finish(sim, mon, rep, t0, receipt="quarantine", why=f"scan: {why}")
    return finish(sim, mon, rep, t0, receipt="delivered" if rep["place"] else "reposition",
                  why="ok" if rep["place"] else "place: not on the routed outlet")  # fmt: skip


def finish(sim, mon, rep, t0, receipt, why):
    rep.update(receipt=receipt, why=why, t_sim=sim.t, t_wall=time.perf_counter() - t0)
    for k in ("pick", "scan", "place"):
        rep.setdefault(k, False)
    rep["pass"] = rep["pick"] and rep["scan"] and rep["place"]
    for renderer in mon.scanner.renderers.values():
        renderer.close()
    mon.frame("final", "closeup")
    return rep


def items(per, seed=20261218):
    rng = np.random.default_rng(seed)
    return [(draw(rng, s, z), f"{s}_{z}_{i}") for s in SHAPES for z in SIZES for i in range(per)]


def validate(per, realtime):
    # One interpreter per item: a multiprocessing pool of offscreen renderers hung on macOS.
    cmd = [sys.executable, __file__, "one", str(per)] + ([] if realtime else ["--fast"])
    with ThreadPoolExecutor(max(1, os.cpu_count() - 4)) as pool:
        out = pool.map(lambda i: subprocess.run([*cmd, str(i)], capture_output=True, text=True, cwd=ex.HERE),
                       range(len(items(per))))  # fmt: skip
        reps = [json.loads(o.stdout.strip().splitlines()[-1]) for o in out]
    table = {}
    for r in reps:
        key = f"{r['item']['shape']}_{r['item']['size_class']}"
        row = table.setdefault(key, dict(n=0, pick=0, scan=0, place=0, all=0, receipts=[]))
        row["n"] += 1
        for k in ("pick", "scan", "place"):
            row[k] += bool(r[k])
        row["all"] += bool(r["pass"])
        row["receipts"].append([r["receipt"], r["why"], r["facing"]])
    OUT.mkdir(parents=True, exist_ok=True)
    (OUT / "validate.json").write_text(json.dumps(dict(realtime=realtime, runs=reps, table=table), default=ex._json,
                                                  indent=1))  # fmt: skip
    for key, row in table.items():
        print(f"{key:8s} n={row['n']} pick={row['pick']} scan={row['scan']} place={row['place']} all={row['all']}",
              [x[:2] for x in row["receipts"]])  # fmt: skip
    return table


def _safe(job):
    try:
        return run(job)
    except Exception as e:  # noqa: BLE001 - a crashed run is a failed run in the table, never a silent skip
        return dict(item=dataclasses.asdict(job[0]), facing=job[0].facing, pick=False, scan=False, place=False,
                    pass_=False, receipt="error", why=repr(e), **{"pass": False})  # fmt: skip


def overview(seed=7):
    """Render every class, plus one item per label facing, each in its own lit scene; tile them into one PNG."""
    rng = np.random.default_rng(seed)
    cells = []
    for s in SHAPES:
        for z in SIZES:
            it = draw(rng, s, z)
            if s != "flat":  # show label sideways on some items so the sheet shows all facings
                it = dataclasses.replace(it, face=("+z", "-y", "+x")[SIZES.index(z)], yaw=float(rng.uniform(-0.6, 0.6)))
                it = dataclasses.replace(it, offset=(0.0, 0.0) if it.spot == "centre" else it.offset)
                if not _fits(it):
                    it = dataclasses.replace(it, offset=(0.0, 0.0))
            cells.append(it)
    tiles = [_tile(it) for it in cells]
    w, h = tiles[0].size
    sheet = Image.new("RGB", (w * 3, h * 4), "white")
    for i, t in enumerate(tiles):
        sheet.paste(t, ((i % 3) * w, (i // 3) * h))
    OUT.mkdir(parents=True, exist_ok=True)
    sheet.save(OUT / "overview.png")
    print(OUT / "overview.png")


def _fits(it):
    u, v, _ = (np.abs(c) for c in scene.face_frame(it.face).T)
    return abs(it.offset[0]) + it.label / 2 <= u @ it.size / 2 and abs(it.offset[1]) + it.label / 2 <= v @ it.size / 2


def _tile(it, w=480, h=360):
    spec = mujoco.MjSpec()
    spec.visual.global_.offwidth, spec.visual.global_.offheight = w, h
    spec.worldbody.add_light(
        pos=[0, 0, 3], dir=[0, 0, -1], diffuse=[0.6] * 3, type=mujoco.mjtLightType.mjLIGHT_DIRECTIONAL
    )
    spec.worldbody.add_light(pos=[1, -1, 2], dir=[-1, 1, -1], diffuse=[0.35] * 3)
    spec.worldbody.add_geom(type=mujoco.mjtGeom.mjGEOM_PLANE, size=[2, 2, 0.1], rgba=[0.2, 0.2, 0.22, 1])
    p = parcel(it, pos=(0, 0, it.size[2] / 2 + 0.001))
    scene.add_parcel(spec, p)
    r = 0.9 * max(it.size)
    spec.worldbody.add_camera(name="c", pos=[r * 1.1, -r * 1.5, r * 1.3], xyaxes=[0.81, 0.59, 0, -0.35, 0.48, 0.8])
    m = spec.compile()
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    with mujoco.Renderer(m, h, w) as rr:
        rr.update_scene(d, "c")
        img = Image.fromarray(rr.render())
    ImageDraw.Draw(img).text((8, 8), f"{it.shape} {it.size_class}  {'x'.join(f'{s * 1000:.0f}' for s in it.size)} mm"
                             f"  {it.mass:.2f} kg\nQR {it.face} ({it.facing}) {it.spot}  tape {it.cover:.0%}",
                             fill="white")  # fmt: skip
    return img


def mixed(count, realtime):
    """Continuous mixed infeed: items of every class in shuffled order, run one after another at the stop."""
    rng = np.random.default_rng(99)
    order = [draw(rng, SHAPES[i % 4], SIZES[(i // 4) % 3]) for i in range(count)]
    rng.shuffle(order)
    reps = [_safe((it, f"parcel_mix/mixed_{i}", realtime)) for i, it in enumerate(order)]
    OUT.mkdir(parents=True, exist_ok=True)
    (OUT / "mixed.json").write_text(json.dumps(reps, default=ex._json, indent=1))
    for r in reps:
        print(r["item"]["shape"], r["item"]["size_class"], r["facing"], r["receipt"], r["why"])
    return reps


if __name__ == "__main__":
    argv = sys.argv[1:]
    flag = {a: argv[i + 1] for i, a in enumerate(argv) if a.startswith("--") and i + 1 < len(argv)}
    realtime = "--fast" not in argv
    if argv[0] == "one":  # one validation item by index, JSON on the last stdout line
        item, name = items(int(argv[1]))[int(argv[2])]
        print(json.dumps(_safe((item, f"parcel_mix/{name}", realtime)), default=ex._json))
    elif argv[0] == "validate":
        validate(int(flag.get("--per", 2)), realtime)
    elif argv[0] == "overview":
        overview()
    elif argv[0] == "mixed":
        mixed(int(flag.get("--count", 12)), realtime)
