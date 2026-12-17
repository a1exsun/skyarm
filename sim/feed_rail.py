"""One frozen comparison. Only two fixed obstacles are appended to each reference scene."""

import json
import shutil
import sys
from pathlib import Path
from xml.etree import ElementTree as ET

from sim import feed_trial

SOURCE = feed_trial.OUT / "d01"
ROOT = feed_trial.OUT / "d02"
PIN = "2713011395944cf139f8b1a449b2c70d2288ab4cf0f14bdce90a47c9eb7b1e2e"
MIB = 2**20


def guarded(scene):
    root = ET.fromstring(scene)
    world = root.find("worldbody")
    for name, y in (("rail_minus", "-0.355"), ("rail_plus", "0.355")):
        body = ET.SubElement(world, "body", name=name, pos=f"-9.5 {y} 0.0265")
        ET.SubElement(
            body, "geom", name=name, type="box", size="10.5 0.003 0.0185", friction=".52 .003 .0001", solref=".004 1"
        )
    return ET.tostring(root, encoding="unicode")


def record(path, obj):
    with path.open("x") as f:
        json.dump(obj, f, allow_nan=False, indent=1)
        f.write("\n")


def reference():
    if feed_trial.digest(SOURCE / "plan.json") != PIN:
        raise ValueError("d01 manifest changed")
    plan = json.loads((SOURCE / "plan.json").read_text())
    for name, digest in plan["sources"].items():
        if feed_trial.digest(Path(__file__).with_name(name + ".py")) != digest:
            raise ValueError("source differs: " + name)
    return plan["entries"]


def candidate(entry):
    path = SOURCE / entry["key"] / "scene.xml"
    if feed_trial.digest(path) != entry["xml"]:
        raise ValueError("d01 scene changed")
    return guarded(path.read_text())


def freeze():
    entries = reference()
    ROOT.mkdir()
    hashes = {}
    for entry in entries:
        folder = ROOT / entry["key"]
        folder.mkdir()
        path = folder / "scene.xml"
        path.write_text(candidate(entry))
        hashes[entry["key"]] = feed_trial.digest(path)
    record(ROOT / "plan.json", dict(source=PIN, xml=hashes, entry_sha=feed_trial.digest(Path(__file__))))
    print(feed_trial.digest(ROOT / "plan.json"))


def used():
    return sum(p.stat().st_size for p in ROOT.rglob("*") if p.is_file())


def batch(number):
    entries = reference()
    plan = json.loads((ROOT / "plan.json").read_text())
    if number not in range(4) or plan["source"] != PIN or plan["entry_sha"] != feed_trial.digest(Path(__file__)):
        raise ValueError("unregistered batch or source")
    for i, entry in enumerate(entries[: 3 * (number + 1)]):
        folder = ROOT / entry["key"]
        path = folder / "scene.xml"
        if feed_trial.digest(path) != plan["xml"][entry["key"]] or path.read_text() != candidate(entry):
            raise ValueError("rail differs")
        if i < 3 * number:
            if not (folder / "complete.json").is_file():
                raise ValueError("earlier batch incomplete")
            continue
        if used() > 68 * MIB or shutil.disk_usage(ROOT).free < 80 * MIB:
            raise ValueError("archive capacity")
        record(folder / "started.json", dict(plan=feed_trial.digest(ROOT / "plan.json")))
        try:
            drive = entry["drive"]
            feed_trial.run(folder, drive, adaptive=True)
            report = json.loads((folder / "report.json").read_text())
            if report["trace"] != feed_trial.digest(folder / "trace.npz") or report["xml"] != plan["xml"][entry["key"]]:
                raise ValueError("evidence changed")
            record(
                folder / "complete.json",
                dict(
                    report=feed_trial.digest(folder / "report.json"),
                    receipts=feed_trial.digest(folder / "receipts.json"),
                ),
            )
        except Exception as exc:
            record(folder / "failed.json", dict(error=repr(exc)))
            raise
        print("total bytes", used(), flush=True)


if __name__ == "__main__":
    if sys.argv[1] == "freeze":
        freeze()
    else:
        batch(int(sys.argv[1]))
