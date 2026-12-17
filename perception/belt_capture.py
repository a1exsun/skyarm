"""Static development fixtures, each captured once before any movement."""

import copy
import hashlib
import json
import math
from pathlib import Path
from xml.etree import ElementTree as ET

import mujoco
import numpy as np

from sim import feed_cell, nero

ROOT = Path("perception/out/belt_pose")
CASES = (
    ("b7", 300, 0, 0, "+z"),
    ("probe", -14, 33, 37, "+z"),
    ("large", 281, 48, -27, "+z"),
    ("letter", 18, 205, 61, "+z"),
    ("drum", 0, -65, -32, "+x"),
    ("pb", 0, 0, 0, "+z"),
    ("b7", 309, 181, 17, "+z"),
    ("large", 300, 0, 29, "+x"),
    ("pair", -33, 0, 0, "+z"),
    ("b7", 316, -53, 73, "+z"),
)


def fixture(kind, x, y, yaw, face):
    item = "probe" if kind == "pair" else kind
    xml = feed_cell.build(kinds=(item,), staged=True)
    if kind == "pb":
        return xml
    root = ET.fromstring(xml)
    world = root.find("worldbody")
    body = world.find("body")
    quat, half = feed_cell._pose(item, face, math.radians(yaw))
    if abs(y / 1000) + half[1] > 0.36:
        raise ValueError("unsupported footprint")
    body.set("quat", " ".join(map(str, quat)))
    body.set("pos", f"{x / 1000} {y / 1000} {half[2] + 0.0002}")
    if kind == "pair":
        other = copy.deepcopy(body)
        for node in other.iter():
            node.set("name", node.get("name").replace("000", "001"))
        other.set("pos", f"{-x / 1000} 0 {half[2] + 0.0002}")
        world.append(other)
    return ET.tostring(root, encoding="unicode")


def main():
    public = ROOT / "public"
    public.mkdir(parents=True)
    records = []
    for index, case in enumerate(CASES):
        xml = fixture(*case)
        station = nero.Station(xml)
        mujoco.mj_forward(station.model, station.data)
        frame = station.trigger("feed_top", 1280, 800)
        path = public / f"{index:02}.npz"
        np.savez_compressed(path, rgb=frame["rgb"], depth=frame["depth"], focal=frame["focal"])
        records.append(dict(scene=xml, sha256=hashlib.sha256(path.read_bytes()).hexdigest()))
        del station
    (ROOT / "fixtures.json").write_text(json.dumps(records))


if __name__ == "__main__":
    main()
