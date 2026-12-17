"""Independent v2 mixed-feed integration check. One explicitly selected short case per invocation."""

import argparse
import hashlib
import json
import math
import re
import resource
import sys
import time
import xml.etree.ElementTree as ET
import zipfile
from pathlib import Path

import numpy as np

CASE = re.compile(r"(press|[0-9]+)_(soft|rigid)_(1000|500|250)us")
LAYERS = {"PB_soft", "PB_rigid", "KP_rigid"}
PINS = {
    "cells": "c9d63d2e653d932dfad0f48f5fc5b81a7ceaaf1803684b1d027a4e8ec85d8036",
    "layers_exact": "c2103b16dd707aef7ec5a90e0748c88e563a3b6b4799546571a9e6b59e7f6ff8",
}
FREE = {"box", "letter", "large", "upright", "drum"}
NODES = [f"v{i}" for i in range(54)]


class Divergence(ValueError):
    """A concrete discrepancy, distinct from missing evidence."""


def require(ok, reason):
    if not ok:
        raise Divergence(reason)


def equal(k, field, actual, expected):
    a, b = np.asarray(actual), np.asarray(expected)
    if a.shape != b.shape:
        raise Divergence(f"step {k} {field}: shape {a.shape} vs {b.shape}")
    if not np.array_equal(a, b):
        i = int(np.flatnonzero(a != b)[0])
        raise Divergence(f"step {k} {field}[flat {i}]: computed {a.flat[i]} recorded {b.flat[i]}")


def topology(xml, soft, press, dt):
    """Reject attachments even when an edited XML and its simulated observations agree."""
    root = ET.fromstring(xml)
    tags = set(
        "mujoco compiler option default worldbody geom body joint freejoint inertial site tendon spatial "
        "deformable flex edge contact actuator position".split()
    )
    for e in root.iter():
        require(e.tag in tags and "file" not in e.attrib and "mocap" not in e.attrib, f"unsupported XML {e.tag}")
    option = root.find("option")
    require(float(option.attrib["timestep"]) == dt and option.get("cone") == "elliptic", "solver or timestep")
    bodies = root.findall("worldbody/body")
    named = {b.get("name"): b for b in bodies}
    free = {"cargo"} | (set() if press else FREE) | (set() if soft else {"shell"})
    expected = free | ({"ram"} if press else set()) | (set(NODES) if soft else set())
    require(
        len(root.findall(".//body")) == len(named) == len(expected) and named.keys() == expected,
        "nested or missing body",
    )
    for name in free:
        b = named[name]
        require(len(b.findall("freejoint")) == 1 and not b.findall("joint"), f"{name} must be free")
    flex = root.find("deformable/flex")
    require(flex.attrib["body"].split() == (NODES if soft else ["shell"]), "skin binding")
    if soft:
        for name in NODES:
            b = named[name]
            joints = b.findall("joint")
            require(
                len(joints) == 3 and all(j.get("type") == "slide" and "range" not in j.attrib for j in joints), name
            )
            equal(0, name, np.array([j.attrib["axis"].split() for j in joints], float), np.eye(3))
            require([s.get("name") for s in b.findall("site")] == ["n" + name[1:]], "skin site")
    sites = {f"n{i}" for i in range(54)}
    for tendon in root.findall("tendon/spatial"):
        require(soft and len(tendon) == 2 and all(s.tag == "site" and s.get("site") in sites for s in tendon), "tether")
    actuators = root.findall("actuator/*")
    require(len(actuators) == int(press), "unexpected actuator")
    if press:
        require(actuators[0].get("joint") == "stroke" and named["ram"].find("joint").get("name") == "stroke", "ram")


def vector(element, key):
    return np.array(element.attrib[key].split(), float)


def geometry(actual, expected, label):
    # Only for decimal rounding in serialized MJCF geometry, never for trajectory data.
    require(np.allclose(actual, expected, rtol=1e-10, atol=1e-15), label)


def partition(root, stem):
    cargo = root.find("worldbody/body[@name='cargo']")
    half = np.array([0.051, 0.036, 0.020] if stem.startswith("47_") else [0.041, 0.029, 0.016])
    part = half / [6, 4, 1]
    require(len(cargo.findall("geom")) == 24 and cargo.find("freejoint") is not None, "cargo ownership")
    for i in range(6):
        for j in range(4):
            g = cargo.find(f"geom[@name='cell_{i}_{j}']")
            require(g is not None and g.get("type") == "box", "cell ownership")
            geometry(vector(g, "size"), part, "cell dimensions")
            geometry(vector(g, "pos"), part * [2 * i - 5, 2 * j - 3, 0], "cell position")
    inertial = cargo.find("inertial")
    require(float(inertial.get("mass")) == 0.32, "cargo mass")
    geometry(vector(inertial, "pos"), np.zeros(3), "center of mass")
    geometry(vector(inertial, "diaginertia"), 0.32 * (half @ half - half**2) / 3, "cargo inertia")


def layers(root, stem):
    require(not any(root.findall(".//" + tag) for tag in ("equality", "actuator", "include", "plugin")), "attachment")
    bodies = {b.get("name"): b for b in root.findall("worldbody/body")}
    require(
        len(bodies) == len(root.findall(".//body")) and not any(b.get("mocap") for b in bodies.values()), "nested body"
    )
    require(len(root.findall("deformable/flex")) == 2, "layer count")
    owner = {}
    expected = set()
    for name, count, mass in (("outer", 70, 0.03), ("inner", 35, 0.11 if stem.startswith("KP") else 0.15)):
        flex = root.find(f"deformable/flex[@name='{name}']")
        points = vector(flex, "vertex").reshape(count, 3)
        names = flex.get("body").split()
        expected.update(names)
        if name == "inner" and stem.endswith("rigid"):
            require(names == ["inner_shell"], "shell ownership")
            b = bodies["inner_shell"]
            require(len(b.findall("freejoint")) == 1 and not b.findall("joint"), "shell freedom")
            inertia = b.find("inertial")
            require(float(inertia.get("mass")) == mass, "shell mass")
            geometry(vector(inertia, "pos"), points.mean(0), "shell center")
            tensor = mass / count * (np.sum(points**2) * np.eye(3) - points.T @ points)
            geometry(tensor, np.diag(vector(inertia, "diaginertia")), "shell inertia")
            continue
        require(names == [name + str(i) for i in range(count)] and not points.any(), "node ownership")
        for i, key in enumerate(names):
            b = bodies[key]
            joints = b.findall("joint")
            require(
                len(joints) == 3 and all(j.get("type") == "slide" and "range" not in j.attrib for j in joints),
                "node freedom",
            )
            equal(0, key, [vector(j, "axis") for j in joints], np.eye(3))
            inertia = b.find("inertial")
            require(float(inertia.get("mass")) == mass / count, "node mass")
            geometry(vector(inertia, "diaginertia"), [1e-8] * 3, "node inertia")
            site = f"{name}_n{i}"
            require([x.get("name") for x in b.findall("site")] == [site], "node site")
            owner[site] = name
    require(expected == bodies.keys(), "extra body")
    for t in root.findall("tendon/*"):
        require(t.tag == "spatial" and len(t) == 2 and all(x.tag == "site" for x in t), "unexpected tendon")
        require(len({owner[x.attrib["site"]] for x in t}) == 1, "cross-layer tether")


def pin(group, raw):
    require(hashlib.sha256(raw).hexdigest() == PINS[group], "frozen ledger hash")


def schedule(z, speed, sub, layered=False):
    n = (math.ceil(3.05 / (speed * 0.001)) if speed else 1900) * sub
    if layered:
        n = 3000
    frames = np.arange(n)
    equal(0, "t", frames * (0.001 / sub), z["t"])
    equal(0, "speed", np.full(n, speed), z["speed"])
    i = frames // sub
    load = np.zeros(n) if speed else np.clip(np.minimum(i - 400, 1400 - i) * 0.00024, 0, 0.07)
    equal(0, "stroke", load, z["stroke"])
    for k in ("qpos", "qvel", "xpos", "xquat", "nodes", "speed", "stroke", "t", "force", "spin"):
        require(z[k].dtype == np.float64 and len(z[k]) == n, f"invalid or incomplete {k}")
    if not speed or layered:
        equal(0, "spin", np.zeros(n), z["spin"])
    c = z["contacts"]
    require(c.dtype == np.float64 and c.ndim == 2 and c.shape[1] == 10, "contacts layout")
    return n


def plan(folder, stem):
    raw = (folder / "ledger.jsonl").read_bytes()
    entries = [json.loads(line) for line in raw.splitlines()]
    layered = stem in LAYERS
    if folder.name in PINS:
        pin(folder.name, raw)
    if layered:
        pin("layers_exact", raw)
    elif entries[0].get("configuration") == "cells":
        pin("cells", raw)
    events = [e for e in entries if e["stem"] == stem and e["status"] != "audit"]
    if len(events) < (2 if layered else 3) or events[-1]["status"] == "failed":
        raise KeyError("incomplete ledger")
    if layered:
        require([e["status"] for e in events] == ["planned", "done"], "layer ledger")
        first, last = events
        require(first["steps"] == 3000 and first["speed"] == 0.5, "layer timing")
        xml = (folder / f"{stem}.xml").read_bytes()
        require(hashlib.sha256(xml).hexdigest() == first["xml_sha256"], "XML hash")
        layers(ET.fromstring(xml), stem)
        return xml, first | {"substeps": 2}, last
    case, kind, micros = CASE.fullmatch(stem).groups()
    require([e["status"] for e in events] == ["planned", "started", "done"], "ledger order or duplicate")
    first, _, last = events
    require(first["substeps"] * int(micros) == 1000 and (first["speed"] == 0) == (case == "press"), "case metadata")
    xml = (folder / f"{stem}.xml").read_bytes()
    require(hashlib.sha256(xml).hexdigest() == first["xml_sha256"], "XML hash")
    topology(xml, kind == "soft", case == "press", int(micros) / 1e6)
    if entries[0].get("configuration") == "cells" or b"cell_0_0" in xml:
        pin("cells", raw)
        partition(ET.fromstring(xml), stem)
    return xml, first, last


def storage(path):
    """Read ZIP directory only. Raw sizes include NPY headers."""
    with zipfile.ZipFile(path) as archive:
        entries = archive.infolist()
        require(len(set(archive.namelist())) == len(entries), "duplicate NPZ member")
        raw = sum(x.file_size for x in entries)
        size = path.stat().st_size
        return dict(
            raw=raw,
            bytes=size,
            ratio=size / raw,
            contact_bytes=archive.getinfo("contacts.npy").compress_size,
            node_bytes=archive.getinfo("nodes.npy").compress_size,
        )


def compare_contacts(k, d, contacts, offset):
    end = offset + d.ncon
    if d.ncon:
        c = d.contact
        address = c.efc_address
        normal = np.zeros(d.ncon)
        active = address >= 0
        normal[active] = d.efc_force[address[active]]
        actual = np.column_stack((np.full(d.ncon, k), c.geom, c.elem, c.dist, normal, c.pos))
        equal(k, "contacts", actual, contacts[offset:end])
    require(end == len(contacts) or contacts[end, 0] > k, f"extra contacts at step {k}")
    return end


def integrate(mj, xml, z, n, layered=False):
    m = mj.MjModel.from_xml_string(xml.decode())
    d = mj.MjData(m)
    mj.mj_forward(m, d)
    require(
        not m.neq and not m.nmocap and m.nflexvert == (105 if layered else 54), "unexpected binding or vertex count"
    )
    if layered:
        require(m.nu == 0 and m.nflex == 2 and m.opt.timestep == 0.0005, "layer solver")
        equal(0, "vertices", m.flex_vertnum, [70, 35])
    if not m.nu:
        equal(0, "force", np.zeros(n), z["force"])
    for kind, count in (("body", m.nbody), ("geom", m.ngeom)):
        equal(0, kind, [getattr(m, kind)(i).name for i in range(count)], z[kind + "_names"])
    belt = m.geom("belt").id
    m.flg_surfacevel = 1
    offset = 0
    now = time.perf_counter()
    cpu = time.process_time()
    for k in range(n):
        require(abs(d.time - z["t"][k]) <= 1e-8, f"time discontinuity {k}")
        equal(k, "qpos", d.qpos, z["qpos"][k])
        equal(k, "qvel", d.qvel, z["qvel"][k])
        m.geom_surfacevel[belt, 0] = z["speed"][k]
        if m.nu:
            d.ctrl[0] = z["stroke"][k]
        mj.mj_step(m, d)
        require(not d.warning.number.any() and abs(d.time - (k + 1) * m.opt.timestep) <= 1e-8, f"solver at {k}")
        # All three are still the geometry evaluated at t[k]. Do not refresh kinematics here.
        for key, value in (("nodes", d.flexvert_xpos), ("xpos", d.xpos), ("xquat", d.xquat)):
            equal(k, key, value, z[key][k])
        offset = compare_contacts(k, d, z["contacts"], offset)
        if m.nu:
            equal(k, "force", d.actuator_force[0], z["force"][k])
        elif not layered:
            drum = d.body("drum")
            equal(k, "spin", drum.cvel[:3] @ drum.xmat.reshape(3, 3)[:, 2], z["spin"][k])
    require(offset == len(z["contacts"]), "trailing contacts")
    return dict(
        steps=n,
        contacts=offset,
        seconds=n * m.opt.timestep,
        replay_wall=time.perf_counter() - now,
        replay_cpu=time.process_time() - cpu,
    )


def verify(folder, stem):
    result = dict(case=stem, status="unverified")
    begin = time.perf_counter()
    try:
        layered = stem in LAYERS
        if not layered and not CASE.fullmatch(stem):
            raise ValueError("expected v2 case stem")
        xml, first, last = plan(folder, stem)
        report = None if layered else json.loads((folder / "report.json").read_text())
        path = folder / f"{stem}.npz"
        result.update(storage(path))
        with path.open("rb") as stream:
            require(hashlib.file_digest(stream, "sha256").hexdigest() == last["npz_sha256"], "NPZ hash")
            stream.seek(0)
            with np.load(stream, allow_pickle=False) as a:
                z = {k: a[k] for k in a.files}
        n = schedule(z, first["speed"], first["substeps"], layered)
        import mujoco as mj

        if report is not None and (report["mujoco"] != mj.__version__ or report["numpy"] != np.__version__):
            raise ValueError("runtime mismatch")
        result.update(
            mujoco=mj.__version__,
            numpy=np.__version__,
            recorded_runtime=report is not None,
            xml_sha256=first["xml_sha256"],
            npz_sha256=last["npz_sha256"],
        )
        result.update(integrate(mj, xml, z, n, layered))
        result["depth_mm"] = float(-1000 * z["contacts"][:, 5].min())
        if layered:
            crossed = np.flatnonzero(z["nodes"][:, 70:, 0].mean(1) >= 0.15)
            result["arrival_s"] = float(z["t"][crossed[0]]) if len(crossed) else None
        result["status"] = "verified"
    except Divergence as e:
        result.update(status="failed", reason=str(e))
    except (
        OSError,
        KeyError,
        ValueError,
        TypeError,
        AttributeError,
        IndexError,
        ImportError,
        RuntimeError,
        ET.ParseError,
        zipfile.BadZipFile,
        EOFError,
        ArithmeticError,
    ) as e:
        result.update(reason=str(e))
    result.update(
        total_wall=time.perf_counter() - begin,
        peak_rss_bytes=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss * (1 if sys.platform == "darwin" else 1024),
    )
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path)
    parser.add_argument("stem")
    args = parser.parse_args()
    result = verify(args.folder, args.stem)
    print(json.dumps(result, ensure_ascii=False))
    return {"verified": 0, "failed": 1, "unverified": 2}[result["status"]]


if __name__ == "__main__":
    sys.exit(main())
