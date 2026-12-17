"""Reproducible sample sets for the real station (sim/scene.py): station input, public routes, grader-only truth.

Usage (repo root):
  sim/.venv/bin/python -I evaluation/dataset.py dev [--out evaluation/out/dev]        public dev set, fixed seed
  sim/.venv/bin/python -I evaluation/dataset.py unseen --freeze-tag TAG --ledger FILE --out DIR < seed_hex
      blind set after freeze: the seed is read from stdin once and never written; only its hash goes to the ledger

Outputs, kept apart on purpose:
  station/station_input.json + station/labels/*.png   what the plant builds (sizes, masses, label images). No
                                                      category, no expected outlet, no fault schedule.
  routes.json                                         public routing table (with decoy numbers)
  truth/truth.json                                    grader only: category, expected outlet, label texts, faults,
                                                      reachability, rejected draws with their cause

Expected outlets are assigned by the generator before any number is minted; they are never derived by running the
controller's table lookup (perception/router.py), so a bug there cannot make the truth agree with it.
"""

import argparse
import hashlib
import json
import os
import pathlib
import subprocess
import sys

import numpy as np

ROOT = pathlib.Path(__file__).resolve().parent.parent
sys.path[:0] = [str(ROOT), str(ROOT / "sim")]
import scene  # noqa: E402

from perception import labels  # noqa: E402

GENERATOR = "skyarm-eval-dataset"
VERSION = 1
DEV_SEED = b"skyarm-dev-2026-12-17"
N_NORMAL, OUTLETS = 20, ("A", "B", "C", "D")
ABNORMAL = (
    "blank",
    "no_label",
    "damaged",
    "conflict_cross_face",
    "conflict_same_face",
    "unknown_code",
    "unknown_route",
    "duplicate_id",
    "fault_leak",
    "fault_air_cut",
)
# 0001 section 5. Cylinders (15%) cannot be built by scene.Parcel (boxes only); their share is redistributed.
CLASSES = {  # name: (min size m, max size m, mass kg range, weight)
    "small": ((0.12, 0.08, 0.04), (0.22, 0.16, 0.08), (0.1, 1.0), 25),
    "medium": ((0.25, 0.18, 0.10), (0.35, 0.25, 0.20), (0.5, 2.5), 40),
    "flat": ((0.20, 0.15, 0.010), (0.32, 0.23, 0.035), (0.05, 0.5), 20),
}
FACES = ("-z", "+x", "-y", "+z", "-x", "+y")  # cycled for normal items: bottom, sides, top
LABEL_SIDE, LABEL_MIN, MARGIN = 0.08, 0.05, 0.005
# Static reachability rules [建议]: geometry of sim/scene.py, not a physics proof. A draw that fails one is logged
# with its cause and redrawn, so the scored set is feasible on paper and the bias of the filter stays visible.
CUP_SPAN = (2 * 0.04 + 2 * scene.CUP_R, 2 * 0.03 + 2 * scene.CUP_R)  # suction pattern footprint x, y
MAX_WIDTH = 2 * scene.GUIDE_Y - 0.01
MAX_MASS = 2.5
HANDOVER_MAX_H = 0.13  # gripper stroke 140 mm minus clearance (sim/experiments.py handover)
HANDOVER_MIN_L = 0.20  # finger insert 55 mm and 10 mm finger-cup clearance with the 25 mm suction offset


def sha256_bytes(b: bytes) -> str:
    return hashlib.sha256(b).hexdigest()


def dev_seed(replicate):
    if type(replicate) is not int or replicate not in range(5):
        raise ValueError("development replicate must be 0..4")
    return DEV_SEED if not replicate else DEV_SEED + f"/replicate/{replicate}".encode()


def _rng(seed: bytes) -> np.random.Generator:
    return np.random.default_rng(int.from_bytes(hashlib.sha256(GENERATOR.encode() + seed).digest()[:8], "big"))


def _dims(face: str, size) -> tuple[float, float]:
    """(extent along u, extent along v) of a box face."""
    R = scene.face_frame(face)
    return float(np.abs(R[:, 0]) @ size), float(np.abs(R[:, 1]) @ size)


def reach(size, mass, faces) -> tuple[str | None, list[str]]:
    """Physical path the station needs for this parcel, or None with the causes that rule every path out."""
    causes = []
    if size[1] > MAX_WIDTH:
        causes.append(f"width {size[1]:.3f} m exceeds the belt guides {MAX_WIDTH:.3f} m")
    if mass > MAX_MASS:
        causes.append(f"mass {mass:.2f} kg above the 2.5 kg arm payload envelope")
    if size[0] < CUP_SPAN[0] or size[1] < CUP_SPAN[1]:
        causes.append("top face smaller than the 4-cup pattern; a gripper-only path is not built in sim")
    if causes:
        return None, causes
    if "+z" not in faces:
        return ("suction+bottom_scan" if faces <= {"-z"} else "suction+side_scan"), []
    if size[2] > HANDOVER_MAX_H or size[0] < HANDOVER_MIN_L:
        return None, ["top label needs a flip, but height > 130 mm or length < 200 mm rules out the handover"]
    return "suction+handover+flip", []


def _draw_box(rng, cls=None):
    names = list(CLASSES)
    w = np.array([CLASSES[c][3] for c in names], float)
    cls = cls or names[rng.choice(len(names), p=w / w.sum())]
    lo, hi, (m0, m1), _ = CLASSES[cls]
    size = tuple(round(float(rng.uniform(a, b)), 3) for a, b in zip(lo, hi, strict=True))
    return cls, size, round(float(rng.uniform(m0, m1)), 3)


def _label_spec(rng, face, size, side=None):
    du, dv = _dims(face, size)
    s = side or min(LABEL_SIDE, min(du, dv) - 2 * MARGIN)
    if s < LABEL_MIN:
        return None
    ou = float(rng.uniform(-1, 1)) * max(0.0, du / 2 - s / 2 - MARGIN)
    ov = float(rng.uniform(-1, 1)) * max(0.0, dv / 2 - s / 2 - MARGIN)
    return {"face": face, "size": round(s, 4), "offset": [round(ou, 4), round(ov, 4)]}


class _Ids:
    def __init__(self, rng):
        self.rng, self.used = rng, set()

    def new(self):
        while (i := labels.new_id(self.rng)) in self.used:
            pass
        self.used.add(i)
        return i


def _item(rng, ids, kind, face, rejected, cls=None):
    """One parcel spec with label texts. Redraws until every label fits and a station path exists."""
    while True:
        c, size, mass = _draw_box(rng, cls)
        labs, why = [], None
        if kind == "conflict_cross_face":
            plan = [("-z", "id"), (FACES[1 + int(rng.integers(0, 3))], "id")]
        elif kind == "conflict_same_face":
            plan = [("-z", "id"), ("-z", "id")]
        elif kind == "no_label":
            plan = []
        else:
            plan = [(face, kind)]
        for j, (f, _) in enumerate(plan):
            if kind == "conflict_same_face":  # two 60 mm labels side by side along u
                du, dv = _dims(f, size)
                ok = du >= 2 * 0.06 + 3 * MARGIN and dv >= 0.06 + 2 * MARGIN
                lab = {"face": f, "size": 0.06, "offset": [(-1) ** j * (0.03 + MARGIN), 0.0]} if ok else None
            else:
                lab = _label_spec(rng, f, size)
            if lab is None:
                why = f"label does not fit face {f} of {size}"
                break
            labs.append(lab)
        path, causes = reach(size, mass, {lab["face"] for lab in labs}) if why is None else (None, [why])
        if path is None:
            rejected.append(
                {"kind": kind, "class": c, "size": size, "mass": mass, "faces": [p[0] for p in plan], "causes": causes}
            )
            continue
        return c, size, mass, labs, path


def build(seed: bytes, out: pathlib.Path, split: str, seed_sha256: str, *, persist_truth=True) -> dict:
    """Generate one set into `out` (must not exist or be empty). Returns the truth dict."""
    out = pathlib.Path(out)
    if out.exists() and any(out.iterdir()):
        raise FileExistsError(f"refusing to overwrite {out}")
    rng = _rng(seed)
    ids = _Ids(rng)
    rejected: list = []
    outlets = list(OUTLETS) * (N_NORMAL // len(OUTLETS))
    rng.shuffle(outlets)
    items = []
    for k, outlet in enumerate(outlets):
        c, size, mass, labs, path = _item(rng, ids, "normal", FACES[k % len(FACES)], rejected)
        txt = ids.new()
        items.append(
            {
                "category": "normal",
                "kind": "normal",
                "class": c,
                "size": size,
                "mass": mass,
                "labels": [{**lab, "text": txt, "smudge": 0.0} for lab in labs],
                "expected": outlet,
                "route_id": txt,
                "route_outlet": outlet,
                "path": path,
            }
        )
    fake_out = list(OUTLETS) * 3
    rng.shuffle(fake_out)
    for j, kind in enumerate(ABNORMAL):
        face = FACES[int(rng.integers(0, 3))]  # bottom or side: the reason to quarantine is the label, not reach
        cls = "medium" if kind == "conflict_same_face" else None
        c, size, mass, labs, path = _item(rng, ids, kind, face, rejected, cls)
        routed = None  # (number, outlet) entered into the public table for this parcel, if any
        texts = []
        if kind in ("blank", "no_label"):
            texts = [None] * len(labs)
        elif kind == "unknown_code":
            texts = [f"LEGACY-{int(rng.integers(0, 10**6)):06d}"]
        elif kind == "unknown_route":
            texts = [ids.new()]
        elif kind == "duplicate_id":
            texts = [None]  # filled from its predecessor after ordering
        elif kind.startswith("conflict"):
            texts = [ids.new(), ids.new()]
            routed = [(texts[0], fake_out[j]), (texts[1], fake_out[j + 1] if fake_out[j + 1] != fake_out[j] else "A")]
        else:  # damaged and faults carry a valid routed number
            texts = [ids.new()]
            routed = [(texts[0], fake_out[j])]
        smudge = 0.5 if kind == "damaged" else 0.0
        it = {
            "category": "abnormal",
            "kind": kind,
            "class": c,
            "size": size,
            "mass": mass,
            "expected": "Q",
            "labels": [{**lab, "text": t, "smudge": smudge} for lab, t in zip(labs, texts, strict=True)],
            "routed": routed or [],
            "path": path,
        }
        if kind == "fault_leak":
            it["fault"] = {"kind": "leak", "leak_extra": 400.0, "rise_m": 0.10}
        elif kind == "fault_air_cut":
            it["fault"] = {"kind": "air_cut", "rise_m": 0.10}
        items.append(it)
    order = [int(i) for i in rng.permutation(len(items))]
    dup = next(i for i, it in enumerate(items) if it["kind"] == "duplicate_id")
    order.remove(dup)
    src_pos = next(p for p, i in enumerate(order) if items[i]["category"] == "normal" and items[i]["labels"])
    order.insert(src_pos + 1, dup)  # adjacent same number: the second one is the duplicate
    src = items[order[src_pos]]
    items[dup]["labels"][0]["text"] = src["route_id"]
    items[dup]["duplicate_of_seq"] = src_pos

    (out / "station" / "labels").mkdir(parents=True)
    if persist_truth:
        (out / "truth").mkdir(mode=0o700)
    routes = {}
    parcels, truth_items = [], []
    for seq, i in enumerate(order):
        it = items[i]
        name = f"p{seq:02d}_{rng.bytes(3).hex()}"  # no category or outlet in any name
        labs_in, labs_truth = [], []
        for n, lab in enumerate(it["labels"]):
            png = f"{rng.bytes(8).hex()}.png"
            labels.make_label(out / "station" / "labels" / png, lab["text"], "qr", lab["smudge"], rng)
            labs_in.append(
                {"face": lab["face"], "png": f"labels/{png}", "size": [lab["size"]] * 2, "offset": lab["offset"]}
            )
            labs_truth.append(
                {
                    "geom": f"{name}_label{n}",
                    "face": lab["face"],
                    "size": lab["size"],
                    "text": lab["text"],
                    "smudge": lab["smudge"],
                }
            )
        yaw = round(float(rng.uniform(-0.05, 0.05)), 4)
        friction = round(float(rng.uniform(0.25, 0.6)), 3)
        parcels.append(
            {
                "name": name,
                "size": list(it["size"]),
                "mass": it["mass"],
                "yaw": yaw,
                "friction": friction,
                "labels": labs_in,
            }
        )
        if it["category"] == "normal":
            routes[it["route_id"]] = it["route_outlet"]
        for num, o in it.get("routed", []):
            routes[num] = o
        t = {k: it[k] for k in ("category", "kind", "class", "size", "mass", "expected", "path")}
        t.update(seq=seq, name=name, labels=labs_truth, friction=friction, yaw=yaw)
        for k in ("fault", "duplicate_of_seq"):
            if k in it:
                t[k] = it[k]
        truth_items.append(t)
    for _ in range(20):  # decoys: the table size does not reveal the item count
        routes[ids.new()] = OUTLETS[int(rng.integers(0, 4))]
    station = {"format": GENERATOR + "/station", "version": VERSION, "split": split, "parcels": parcels}
    sb = (json.dumps(station, indent=1, sort_keys=True) + "\n").encode()
    rb = (json.dumps(dict(sorted(routes.items())), indent=1) + "\n").encode()
    (out / "station" / "station_input.json").write_bytes(sb)
    (out / "routes.json").write_bytes(rb)
    label_sha = {
        p["name"]: [sha256_bytes((out / "station" / lab["png"]).read_bytes()) for lab in p["labels"]] for p in parcels
    }
    truth = {
        "format": GENERATOR + "/truth",
        "version": VERSION,
        "split": split,
        "seed_sha256": seed_sha256,
        "generator_sha256": sha256_bytes(pathlib.Path(__file__).read_bytes()),
        "station_input_sha256": sha256_bytes(sb),
        "routes_sha256": sha256_bytes(rb),
        "label_png_sha256": label_sha,
        "n_normal": sum(t["category"] == "normal" for t in truth_items),
        "n_abnormal": sum(t["category"] == "abnormal" for t in truth_items),
        "items": truth_items,
        "rejected_draws": rejected,
        "notes": [
            "cylinders (0001: 15%) are not representable by scene.Parcel; their share is drawn from the box classes",
            "soft bags are rigid boxes; reachability is a static geometric rule set, not a physics proof",
        ],
    }
    if persist_truth:
        (out / "truth" / "truth.json").write_text(json.dumps(truth, indent=1, ensure_ascii=False) + "\n")
    return truth


def to_parcels(station_dir, names=None, x_lead=scene.EYES["eye_z2"] - 0.05, gap=0.10, line=None):
    """scene.Parcel list for the named parcels (default all, in infeed order), leading edge at x_lead (upstream of
    the zone-2 eye, so the infeed gauge measures every parcel) and the rest further upstream.
    shortcut: only as many parcels as fit on the 2 m belt; a 30-item batch needs the cockpit's infeed."""
    d = pathlib.Path(station_dir)
    inp = json.loads((d / "station_input.json").read_text())
    out, x = [], x_lead
    if line is not None:
        if line != "continuous30_v1" or (names is not None and names != [p["name"] for p in inp["parcels"]]):
            raise ValueError("continuous line requires original full order")
        positions = scene.line_positions([p["size"] for p in inp["parcels"]], [p["yaw"] for p in inp["parcels"]])
    for p in inp["parcels"]:
        if names is not None and p["name"] not in names:
            continue
        L = p["size"][0]
        x -= L / 2
        if line is None and x - L / 2 < scene.ZONES[0][1] + 0.02:
            raise ValueError(f"{p['name']} does not fit on the belt; feed fewer parcels per run")
        labs = [
            scene.Label(lab["face"], str(d / lab["png"]), tuple(lab["size"]), tuple(lab["offset"]))
            for lab in p["labels"]
        ]
        pos = (x, 0.0, scene.BELT_Z + p["size"][2] / 2 + 1e-4)
        if line:
            pos = tuple(positions[len(out)])
        out.append(scene.Parcel(p["name"], tuple(p["size"]), p["mass"], pos, p["yaw"], labs, friction=p["friction"]))
        x -= L / 2 + gap
    if line:
        scene.check_line_layout(out, line)
    return out


def ledger_line(ledger: pathlib.Path, rec: dict) -> None:
    prev = "0" * 64
    if ledger.exists() and ledger.read_bytes().strip():
        prev = sha256_bytes(ledger.read_bytes().splitlines()[-1])
    with open(ledger, "ab") as f:
        f.write(json.dumps({**rec, "prev": prev}, sort_keys=True).encode() + b"\n")


def unseen(seed: bytes, commit: str, ledger: pathlib.Path, out: pathlib.Path) -> dict:
    """Blind set for one freeze. One seed per frozen commit: a second registration for the same commit is refused.
    The seed itself is never written; the ledger gets SHA256(commit || seed) (0001 section 11)."""
    if len(seed) < 32:
        raise ValueError("seed must be at least 32 bytes (os.urandom(32))")
    ledger = pathlib.Path(ledger)
    if ledger.exists():
        for line in ledger.read_text().splitlines():
            if json.loads(line).get("frozen_commit") == commit:
                raise ValueError(f"a seed is already registered for frozen commit {commit}")
    commitment = sha256_bytes(commit.encode() + seed)
    ledger_line(ledger, {"kind": "unseen_seed", "frozen_commit": commit, "seed_commitment": commitment})
    result = build(seed, out, "unseen", commitment)
    ledger_line(
        ledger,
        {
            "kind": "unseen_truth",
            "frozen_commit": commit,
            "seed_commitment": commitment,
            "truth_sha256": sha256_bytes((out / "truth" / "truth.json").read_bytes()),
        },
    )
    return result


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    d = sub.add_parser("dev")
    d.add_argument("--replicate", type=int, choices=range(5), default=0)
    d.add_argument("--out", default=str(ROOT / "evaluation" / "out" / "dev"))
    u = sub.add_parser("unseen")
    u.add_argument("--freeze-tag", required=True)
    u.add_argument("--ledger", required=True)
    u.add_argument("--out", required=True)
    a = ap.parse_args(argv)
    if a.cmd == "dev":
        seed = dev_seed(a.replicate)
        t = build(seed, pathlib.Path(a.out), "dev", sha256_bytes(seed))
    else:
        git = ["git", "-C", str(ROOT)]
        commit = subprocess.check_output([*git, "rev-parse", f"{a.freeze_tag}^{{commit}}"], text=True).strip()
        if commit != subprocess.check_output([*git, "rev-parse", "HEAD"], text=True).strip():
            raise SystemExit("freeze tag must point at HEAD")
        if subprocess.check_output([*git, "status", "--porcelain", "--", "evaluation"], text=True).strip():
            raise SystemExit("evaluation/ has uncommitted changes: freeze first")
        seed = bytes.fromhex(sys.stdin.readline().strip())
        t = unseen(seed, commit, pathlib.Path(a.ledger), pathlib.Path(a.out))
        del seed
    print(json.dumps({k: t[k] for k in ("split", "seed_sha256", "station_input_sha256", "n_normal", "n_abnormal")}))
    print(f"rejected draws: {len(t['rejected_draws'])}", file=sys.stderr)
    return 0


if __name__ == "__main__":
    os.umask(0o077)
    sys.exit(main())
