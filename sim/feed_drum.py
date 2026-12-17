"""Frozen d01 development only. No controller imports this private acquisition and audit entry."""

import json
import shutil
import sys
from pathlib import Path

import numpy as np

from sim import feed_cell, feed_trial

ROOT = feed_trial.OUT / "d01"
CASES = (
    *((seed, ("drum",)) for seed in (0, 1, 2, 4, 10, 18)),
    *((seed, ("drum", "probe")) for seed in (0, 5, 22)),
    *((seed, ("drum", "letter")) for seed in (1, 5, 12)),
)
MIB = 2**20


def write(path, obj):
    with path.open("x") as f:
        json.dump(obj, f, indent=1, allow_nan=False)
        f.write("\n")


def cases():
    for i, (seed, kinds) in enumerate(CASES):
        speed, rows = feed_cell.layout(seed, kinds)
        gap = None
        if len(rows) == 2:
            gap = rows[0]["pos"][0] - rows[1]["pos"][0] - sum(r["half"][0] for r in rows)
        yield dict(
            key=f"{i:02}",
            seed=seed,
            kinds=kinds,
            rows=rows,
            drive=dict(target=0.0, cruise=speed),
            gap=gap,
            nominal_gap_s=None if gap is None else gap / speed,
        )


def sources():
    return {
        name: feed_trial.digest(Path(__file__).with_name(name + ".py"))
        for name in ("feed_cell", "feed_sense", "feed_trial", "nero")
    }


def freeze():
    ROOT.mkdir()
    (ROOT / "public").mkdir()
    entries = list(cases())
    for entry in entries:
        folder = ROOT / entry["key"]
        folder.mkdir()
        path = folder / "scene.xml"
        path.write_text(feed_cell.build(entry["seed"], entry["kinds"], material="parcel_v2"))
        entry["xml"] = feed_trial.digest(path)
    write(ROOT / "plan.json", dict(entries=entries, sources=sources(), entry_sha=feed_trial.digest(Path(__file__))))
    print(feed_trial.digest(ROOT / "plan.json"))


def used():
    return sum(p.stat().st_size for p in ROOT.rglob("*") if p.is_file())


def batch(number):
    plan = json.loads((ROOT / "plan.json").read_text())
    if number not in range(4) or sources() != plan["sources"] or plan["entry_sha"] != feed_trial.digest(Path(__file__)):
        raise ValueError("unregistered batch or source")
    entries = plan["entries"]
    if [{k: v for k, v in item.items() if k != "xml"} for item in entries] != json.loads(json.dumps(list(cases()))):
        raise ValueError("plan differs")
    for i, entry in enumerate(entries[: 3 * (number + 1)]):
        folder = ROOT / entry["key"]
        path = folder / "scene.xml"
        if feed_trial.digest(path) != entry["xml"] or path.read_text() != feed_cell.build(
            entry["seed"], entry["kinds"], material="parcel_v2"
        ):
            raise ValueError("scene differs")
        if i < 3 * number:
            if not (folder / "complete.json").is_file():
                raise ValueError("earlier batch incomplete")
            continue
        if used() > 68 * MIB or shutil.disk_usage(ROOT).free < 80 * MIB:
            raise ValueError("insufficient space")
        write(folder / "started.json", dict(plan=feed_trial.digest(ROOT / "plan.json")))
        try:
            drive = entry["drive"]
            feed_trial.run(folder, drive, adaptive=True)
            report = json.loads((folder / "report.json").read_text())
            if report["trace"] != feed_trial.digest(folder / "trace.npz"):
                raise ValueError("trace digest")
            with np.load(folder / "trace.npz", allow_pickle=False) as a:
                steps = a["sample_step"]
                if len(a["t"]) != report["steps"] or abs(float(a["final_t"]) - len(a["t"]) * 0.002) > 1e-8:
                    raise ValueError("missing endpoint")
                target = ROOT / "public" / (entry["key"] + ".npz")
                with target.open("xb") as f:
                    np.savez_compressed(
                        f,
                        geometry_step=steps,
                        geometry_t=a["t"][steps],
                        speed=a["speed"][steps],
                        distances=a["distances"],
                    )
            meta = target.with_suffix(".json")
            with meta.open("xb") as f:
                f.write((folder / "receipts.json").read_bytes())
            write(
                folder / "complete.json",
                dict(
                    packet=feed_trial.digest(target),
                    receipt=feed_trial.digest(meta),
                    report=feed_trial.digest(folder / "report.json"),
                ),
            )
        except Exception as exc:
            write(folder / "failed.json", dict(reason=repr(exc)))
            raise
        print("total bytes", used(), flush=True)


if __name__ == "__main__":
    if sys.argv[1] == "freeze":
        freeze()
    else:
        batch(int(sys.argv[1]))
