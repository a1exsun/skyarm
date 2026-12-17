"""Reproducible stratified vision benchmark in the standalone mini scene (not the station).

Usage (repo root): sim/.venv/bin/python -m perception.bench [--n 24] [--seed 7] [--samples]
Writes perception/out/report.json and routes.json; --samples refreshes perception/samples/.
Truth stays in this grader process; decoder.decode only ever sees rendered pixels plus frame ids.
Expected outcomes come from the sample spec and imaging geometry (module px, tilt), never from a decode.
"""

import argparse
import json
import math
import pathlib
import platform
import subprocess
import sys
import time

import mujoco
import numpy as np
from PIL import Image

from perception import decoder, labels, router, scene
from perception.sweep import module_m

MACHINE = f"{platform.system()} {platform.machine()} py{platform.python_version()} mujoco {mujoco.__version__}"
HERE = pathlib.Path(__file__).resolve().parent
OUT = HERE / "out"
SAMPLES = HERE / "samples"
# Real-size boxes from docs/architecture/0001 section 5, plus a flat pack. Full edge lengths, metres.
SIZES = [(0.35, 0.25, 0.2), (0.3, 0.22, 0.11), (0.22, 0.16, 0.08), (0.12, 0.08, 0.04), (0.32, 0.23, 0.035)]
FACE_CAM = {"+z": "top", "-z": "scan_bottom", "-y": "scan_side"}
OK, NONE, SAFE = {"ok"}, {"none", "damaged"}, {"ok", "none", "damaged"}
# Readability classes from perception.sweep (noise 8): every Code128 at >= 1.8 px/module across the bars read at
# all yaws and tilts; QR read at every tested density up to 40 deg tilt and failed beyond 55 deg. Margins below.
READ_PX, NOREAD_PX, QR_MAX_TILT = 2.5, 0.6, 40.0
LEGACY_TOP = {"top": ((0, 0, scene.BELT_Z + 1.0), (1, 0, 0, 0, 1, 0), 32)}  # first camera layout, kept as a control
# name: (face, expected statuses for a readable sample; None = by geometry alone)
STRATA = {
    "clean_top": ("+z", None),
    "clean_bottom": ("-z", None),
    "clean_side": ("-y", None),
    "tilt_top": ("+z", None),
    "c128_70mm_legacy_top": ("+z", None),
    "swap_top": ("+z", None),
    "swap_lowres": ("+z", None),
    "blank": ("+z", NONE),
    "occluded_full": ("+z", NONE),
    "occluded_partial": ("+z", SAFE),
    "conflict_same_face": ("+z", {"conflict"}),
    "conflict_cross_face": ("+z", {"conflict"}),
    "smudge_light": ("+z", SAFE),
    "smudge_heavy": ("+z", SAFE),
    "glare": ("+z", SAFE),
    "noise_8": ("+z", None),
    "noise_40": ("+z", SAFE),
    "tiny_unreadable": ("+z", None),
    "unknown_code": ("+z", {"unknown"}),
    "unknown_route": ("+z", None),
}


def face_dims(size, face):
    u, v, _ = labels.face_frame(face)
    return float(np.abs(u) @ size), float(np.abs(v) @ size)


def quat(axis, angle):
    q = np.zeros(4)
    mujoco.mju_axisAngle2Quat(q, np.asarray(axis, float), angle)
    return q


def label_spec(rng, size, face, fmt=None, room=1.0):
    """(fmt, side, offset) that fits the face; code128 only where a 110 mm label fits."""
    fw, fh = face_dims(size, face)
    fit = 0.9 * min(fw * room, fh)
    fmt = str(fmt or rng.choice(["qr", "code128"]))
    if fmt == "code128" and fit < 0.11:
        fmt = "qr"
    side = min(0.11 if fmt == "code128" else 0.08, fit)
    off = rng.uniform(-1, 1, 2) * [(fw * room - side) * 0.4, (fh - side) * 0.4]
    return fmt, side, tuple(off)


def geometry(m, d, cam, geom, face, fmt, side):
    """Module width in px across the bars, tilt (deg) between the label normal and the line of sight, and the
    label centre's image position (x, y)."""
    g = m.geom(geom)
    c = d.geom_xpos[g.id]  # mesh frame sits at the quad centre (its orientation is the mesh's, not the face's)
    n = d.xmat[g.bodyid[0]].reshape(3, 3) @ labels.face_frame(face)[2]
    cid = m.camera(cam).id
    to_cam = d.cam_xpos[cid] - c
    depth = float(-to_cam @ -d.cam_xmat[cid].reshape(3, 3)[:, 2])
    tilt = math.degrees(math.acos(np.clip(n @ to_cam / np.linalg.norm(to_cam), -1, 1)))
    f_px = scene.H / 2 / math.tan(math.radians(m.cam_fovy[cid]) / 2)
    p = -to_cam @ d.cam_xmat[cid].reshape(3, 3)  # label centre in camera coordinates
    xy = (scene.W / 2 + f_px * p[0] / -p[2], scene.H / 2 - f_px * p[1] / -p[2])
    return module_m(fmt, side) * f_px / depth * math.cos(math.radians(tilt)), tilt, xy


def readability(px, tilt, fmt):
    if tilt >= 90 or px < NOREAD_PX:
        return "unreadable"
    if px >= READ_PX and (fmt == "code128" or tilt <= QR_MAX_TILT):
        return "readable"
    return "marginal"


def make_case(name, i, rng, tmp):
    """Build one sample: frames plus truth and the expected status of every frame, all from the spec."""
    face, fixed = STRATA[name]
    sizes = SIZES[:3] if name == "conflict_same_face" or face == "-y" else SIZES
    size = np.array(sizes[rng.integers(len(sizes))])
    main = labels.new_id(rng)
    fmt0 = {"c128_70mm_legacy_top": "code128", "swap_lowres": "code128", "tiny_unreadable": "qr"}.get(name)
    if name == "conflict_same_face":
        fmt0 = "qr"
    fmt, side, off = label_spec(rng, size, face, fmt0, room=0.5 if name == "conflict_same_face" else 1.0)
    side = {"c128_70mm_legacy_top": 0.07, "swap_lowres": 0.018, "tiny_unreadable": 0.006}.get(name, side)
    if name in ("c128_70mm_legacy_top", "swap_lowres"):
        fmt = "code128"
    smudge = {"smudge_light": 0.05, "smudge_heavy": 0.5}.get(name, 0.0)
    content = {"blank": None, "unknown_code": f"LEGACY-{rng.integers(10**6):06d}"}.get(name, main)
    png = labels.make_label(tmp / f"{name}_{i}_a.png", content, fmt, smudge=smudge, rng=rng)
    labs = [(face, png, side, off)]
    occ = []
    if name == "occluded_full":
        occ = [(face, off, (side * 1.3, side * 1.3))]
    elif name == "occluded_partial":
        occ = [(face, (off[0] - side * 0.3, off[1]), (side * 0.55, side * 1.3))]
    elif name == "glare":  # lamp reflection on a glossy sleeve: 30-60 % of the label edge, 60-95 % opaque
        du, dv = rng.uniform(-0.25, 0.25, 2) * side
        occ = [(face, (off[0] + du, off[1] + dv), tuple(rng.uniform(0.3, 0.6, 2) * side), rng.uniform(0.6, 0.95))]
    printed = [t for t in [content] if t]
    if name == "conflict_cross_face":  # old number underneath: top frame on the belt, bottom frame lifted
        old = labels.new_id(rng)
        printed.append(old)
        _, s2, o2 = label_spec(rng, size, "-z", "qr")
        labs.append(("-z", labels.make_label(tmp / f"{name}_{i}_o.png", old), s2, o2))
    if name == "conflict_same_face":
        old = labels.new_id(rng)
        printed.append(old)
        fw, _ = face_dims(size, face)
        labs = [
            (face, png, side, (-fw / 4, 0.0)),
            (face, labels.make_label(tmp / f"{name}_{i}_o.png", old), side, (fw / 4, 0.0)),
        ]
    rot = quat((0, 0, 1), rng.uniform(-np.pi, np.pi) if face != "-y" else rng.uniform(-0.17, 0.17))
    if name == "tilt_top":
        tilted = np.zeros(4)
        mujoco.mju_mulQuat(tilted, quat((*rng.normal(size=2), 0), math.radians(rng.uniform(15, 40))), rot)
        rot = tilted
    on_belt = (0, 0, scene.BELT_Z + size[2] / 2 + (0.1 if name == "tilt_top" else 0))
    lifted = (0, 0, scene.LIFT_Z + size[2] / 2)
    noise = {"noise_8": 8, "noise_40": 40}.get(name, 0)
    cams = LEGACY_TOP | {k: v for k, v in scene.CAMERAS.items() if k != "top"} if "legacy" in name else None

    centre = None

    def shoot(labs_, pose, cam, geom=0, fmt_=fmt):
        m, d = scene.build(size, labs_, pose, rot, cam != "scan_bottom", occ, cams)
        nonlocal centre
        px, tilt, centre = geometry(m, d, cam, f"parcel_l{geom}", labs_[geom][0], fmt_, labs_[geom][2])
        return scene.render(m, d, [cam], noise, rng)[cam], px, tilt

    def expect(cls, statuses=None):
        # a fixed set applies only when the symbol is resolvable; geometry overrides it otherwise
        if cls == "unreadable":
            return NONE
        if cls == "marginal":
            return SAFE | (statuses or set())
        return statuses or OK

    pose = lifted if face == "-z" else on_belt
    rgb, px, tilt = shoot(labs, pose, FACE_CAM[face])
    if noise:  # noisy frames do not compress; keep a 768 px crop around the label, as a cropping camera ROI would
        x0, y0 = (int(np.clip(c - 384, 0, n - 768)) for c, n in zip(centre, (scene.W, scene.H), strict=True))
        rgb = rgb[y0 : y0 + 768, x0 : x0 + 768]
    cls = readability(px, tilt, fmt)
    must_read = cls == "readable" and not (fixed or OK) & NONE  # only then is the exact text fixed in advance
    views = [{"v": "a", "rgb": rgb, "expect": expect(cls, fixed), "texts": printed if must_read else None}]
    if name.startswith("swap"):  # same pose, only the texture changes: A -> B -> blank; the reading must follow
        new = labels.new_id(rng)
        for v, content2 in (("b", new), ("c", None)):
            png2 = labels.make_label(tmp / f"{name}_{i}_{v}.png", content2, fmt)
            rgb2, _, _ = shoot([(face, png2, side, off)], pose, FACE_CAM[face])
            ok2 = cls == "readable" and content2
            views.append(
                {"v": v, "rgb": rgb2, "expect": expect(cls) if content2 else NONE, "texts": [new] if ok2 else None}
            )
        printed = [main, new]
    if name == "conflict_cross_face":
        rgb_b, px_b, tilt_b = shoot(labs, lifted, "scan_bottom", geom=1, fmt_="qr")
        cls_b = readability(px_b, tilt_b, "qr")
        both = cls == cls_b == "readable"
        views = [
            {"v": "a", "rgb": rgb, "expect": expect(cls), "texts": [main] if cls == "readable" else None},
            {"v": "b", "rgb": rgb_b, "expect": expect(cls_b), "texts": [printed[1]] if cls_b == "readable" else None},
        ]
        merged_expect = {"conflict"} if both else SAFE | {"conflict"}
    else:
        merged_expect = views[0]["expect"]
    truth = {"main": main, "printed": printed, "merged_expect": sorted(merged_expect), "fmt": fmt, "side": side,
             "size": size.tolist(), "px": round(px, 2), "tilt": round(tilt, 1), "class": cls}  # fmt: skip
    return views, truth


def score(name, views, reads, truth, table):
    """Verdict for one sample. Misread = any grammar-valid number not printed on this parcel at any time."""
    printed = set(truth["printed"])
    misread = sorted({t for r in reads for t in r["texts"] if decoder.ID.fullmatch(t) and t not in printed})
    good = all(r["status"] in v["expect"] for v, r in zip(views, reads, strict=True))
    good = good and all(
        v["texts"] is None or r["texts"] == sorted(v["texts"]) for v, r in zip(views, reads, strict=True)
    )
    merged = decoder.merge(reads[:1] if name.startswith("swap") else reads)
    good = good and merged["status"] in truth["merged_expect"]
    if merged["status"] == "conflict" and truth["merged_expect"] == ["conflict"]:
        good = good and set(merged["texts"]) == printed
    exit_, why = router.route(merged, table)
    if name == "unknown_route" and merged["status"] == "ok":
        good = good and why == "unknown_route"
    right = table.get(truth["main"]) if merged["texts"] == [truth["main"]] else None
    wrong_exit = exit_ != "quarantine" and exit_ != right
    read = merged["status"] == "ok" and merged["texts"] == [truth["main"]] and not misread
    statuses = "/".join(r["status"] for r in reads)
    # lenient: the spec accepts both a read and no read, so "as expected" says nothing about reading here
    lenient = any({"ok", "none"} <= set(e) for e in [*(v["expect"] for v in views), truth["merged_expect"]])
    return {"status": statuses, "merged": merged["status"], "expected": good and not misread, "read": read,
            "misread": misread, "route": [exit_, why], "wrong_exit": wrong_exit,
            "texts": [r["texts"] for r in reads], "lenient": lenient}  # fmt: skip


def cold_start(png):
    """Fresh interpreter: import + first decode, then a second (hot) decode of the same frame."""
    code = (
        "import time,sys;t=time.perf_counter();from perception import decoder;import numpy as np;from PIL import Image;"
        "i=time.perf_counter();a=np.array(Image.open(sys.argv[1]));t1=time.perf_counter();decoder.decode(a,'c','x');"
        "t2=time.perf_counter();decoder.decode(a,'c','x');t3=time.perf_counter();"
        "print((i-t)*1e3,(t2-t1)*1e3,(t3-t2)*1e3)"
    )
    out = subprocess.run([sys.executable, "-c", code, str(png)], capture_output=True, text=True, check=True,
                         cwd=HERE.parent).stdout.split()  # fmt: skip
    keys = ["import_ms", "first_decode_ms", "second_decode_ms"]
    return dict(zip(keys, (round(float(x), 1) for x in out), strict=True))


NORMAL = ("clean_top", "clean_bottom", "clean_side", "tilt_top", "swap_top", "noise_8", "unknown_route")


def upper95(n):
    """Exact one-sided 95 % upper bound on a rate after 0 events in n trials (Clopper-Pearson)."""
    return round(1 - 0.05 ** (1 / n), 4) if n else 1.0


def denominators(rows):
    """Each claim over the samples that can show it. Misread: samples that emitted a grammar-valid number (a frame
    with no such number cannot misread). Wrong exit: samples the router released to A-D. Read rate: normal labels
    the geometry calls readable. Bounds are filled only for zero events (shortcut: no beta quantile without scipy)."""
    emitted = [r for r in rows if any(decoder.ID.fullmatch(t) for ts in r["texts"] for t in ts)]
    assert all(r in emitted for r in rows if r["misread"]), "a misread is always an emitted number"
    released = [r for r in rows if r["route"][0] != "quarantine"]
    normal = [r for r in rows if r["stratum"] in NORMAL and r["class"] == "readable"]
    misread = sum(bool(r["misread"]) for r in emitted)
    wrong = sum(r["wrong_exit"] for r in released)
    missed = sum(not r["read"] for r in normal)
    return {
        "total": len(rows),
        "as_expected": sum(r["expected"] for r in rows),
        "lenient": sum(r["lenient"] for r in rows),
        "readable": sum(r["class"] == "readable" for r in rows),
        "read": sum(r["read"] for r in rows),
        "emitted_frames": sum(any(decoder.ID.fullmatch(t) for t in ts) for r in rows for ts in r["texts"]),
        "misread": {"n": len(emitted), "events": misread, "upper95": upper95(len(emitted)) if not misread else None},
        "wrong_exit": {"n": len(released), "events": wrong, "upper95": upper95(len(released)) if not wrong else None},
        "normal_read": {
            "n": len(normal),
            "missed": missed,
            "fmt": {f: sum(r["fmt"] == f for r in normal) for f in ("qr", "code128")},
            "lower95": round(1 - upper95(len(normal)), 4) if not missed else None,
        },  # fmt: skip
    }


def summarize(rows, key):
    out = {}
    for k in sorted({key(r) for r in rows}, key=str):
        rs = [r for r in rows if key(r) == k]
        out["/".join(map(str, k))] = {
            "n": len(rs),
            "first_scan_read": sum(r["read"] for r in rs),
            "as_expected": sum(r["expected"] for r in rs),
            "misread": sum(bool(r["misread"]) for r in rs),
            "wrong_exit": sum(r["wrong_exit"] for r in rs),
            "statuses": {s: sum(r["status"] == s for r in rs) for s in sorted({r["status"] for r in rs})},
        }
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--n", type=int, default=24)
    ap.add_argument("--seed", type=int, default=7)
    ap.add_argument("--samples", action="store_true", help="refresh committed sample frames")
    a = ap.parse_args()
    rng = np.random.default_rng(a.seed)
    tmp = OUT / "labels"
    tmp.mkdir(parents=True, exist_ok=True)
    cases = [(name, i, *make_case(name, i, rng, tmp)) for name in STRATA for i in range(a.n)]
    # Public routing table: every main number except the unknown_route stratum; exits drawn at random.
    table = {t["main"]: str(rng.choice(list("ABCD"))) for n, _, _, t in cases if n != "unknown_route"}
    (OUT / "routes.json").write_text(json.dumps(table, indent=0, sort_keys=True))
    table = router.load(OUT / "routes.json")
    rows, per = [], {}
    for name, i, views, truth in cases:
        reads = [decoder.decode(v["rgb"], f"{name}-{i}-{v['v']}", "x") for v in views]
        res = score(name, views, reads, truth, table)
        rows.append({"stratum": name, "i": i, **{k: truth[k] for k in ("fmt", "px", "tilt", "class")},
                     "ms": [r["ms"] for r in reads], **res})  # fmt: skip
        if i == 0 and a.samples:
            SAMPLES.mkdir(exist_ok=True)
            for v in views:
                Image.fromarray(v["rgb"]).save(SAMPLES / f"{name}_{v['v']}.png", optimize=True)
            per[name] = {"views": [{"v": v["v"], "expect": sorted(v["expect"]), "texts": v["texts"]} for v in views],
                         **{k: truth[k] for k in ("printed", "merged_expect", "class", "px", "tilt")}}  # fmt: skip
    if a.samples:
        (SAMPLES / "expected.json").write_text(json.dumps(per, indent=1) + "\n")
    hot = [m for r in rows for m in r["ms"]][1:]  # the first call in this process is the in-process cold one
    Image.fromarray(cases[0][2][0]["rgb"]).save(OUT / "cold_frame.png")
    report = {
        "machine": MACHINE,
        "date": time.strftime("%Y-%m-%d"),
        "seed": a.seed,
        "n_per_stratum": a.n,
        "frame": [scene.W, scene.H],
        "thresholds": {"read_px": READ_PX, "noread_px": NOREAD_PX, "qr_max_tilt": QR_MAX_TILT},
        "cold": cold_start(OUT / "cold_frame.png"),
        "hot_decode_ms": {"median": round(float(np.median(hot)), 1), "p95": round(float(np.percentile(hot, 95)), 1)},
        "by_stratum": summarize(rows, lambda r: (r["stratum"],)),
        "by_stratum_fmt": summarize(rows, lambda r: (r["stratum"], r["fmt"])),
        "by_class": summarize(rows, lambda r: (r["class"], r["fmt"])),
        "denominators": denominators(rows),
        "rows": rows,
    }
    (OUT / "report.json").write_text(json.dumps(report, indent=1))
    print(MACHINE, "cold", report["cold"], "hot", report["hot_decode_ms"])
    for title in ("by_stratum", "by_class"):
        print(f"\n{title:30s} {'n':>3s} {'read':>5s} {'expect':>6s} {'misrd':>5s} {'wrongx':>6s}  statuses")
        for k, s in report[title].items():
            print(f"{k:30s} {s['n']:3d} {s['first_scan_read']:5d} {s['as_expected']:6d} {s['misread']:5d} "
                  f"{s['wrong_exit']:6d}  {s['statuses']}")  # fmt: skip
    print("\ndenominators", json.dumps(report["denominators"], ensure_ascii=False))
    bad = [r for r in rows if not r["expected"]]
    print(f"\n{len(rows)} samples, {len(bad)} not as expected, {sum(bool(r['misread']) for r in rows)} misread")
    return 1 if any(r["misread"] or r["wrong_exit"] for r in rows) else 0


if __name__ == "__main__":
    sys.exit(main())
