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


def schedule(z, speed, sub):
    n = (math.ceil(3.05 / (speed * 0.001)) if speed else 1900) * sub
    frames = np.arange(n)
    equal(0, "t", frames * (0.001 / sub), z["t"])
    equal(0, "speed", np.full(n, speed), z["speed"])
    i = frames // sub
    load = np.zeros(n) if speed else np.clip(np.minimum(i - 400, 1400 - i) * 0.00024, 0, 0.07)
    equal(0, "stroke", load, z["stroke"])
    for k in ("qpos", "qvel", "xpos", "xquat", "nodes", "speed", "stroke", "t", "force", "spin"):
        require(z[k].dtype == np.float64 and len(z[k]) == n, f"invalid or incomplete {k}")
    c = z["contacts"]
    require(c.dtype == np.float64 and c.ndim == 2 and c.shape[1] == 10, "contacts layout")
    return n


def plan(folder, stem):
    case, kind, micros = CASE.fullmatch(stem).groups()
    entries = [json.loads(line) for line in (folder / "ledger.jsonl").read_text().splitlines()]
    events = [e for e in entries if e["stem"] == stem and e["status"] != "audit"]
    if len(events) < 3 or events[-1]["status"] == "failed":
        raise KeyError("incomplete ledger")
    require([e["status"] for e in events] == ["planned", "started", "done"], "ledger order or duplicate")
    first, _, last = events
    require(first["substeps"] * int(micros) == 1000 and (first["speed"] == 0) == (case == "press"), "case metadata")
    xml = (folder / f"{stem}.xml").read_bytes()
    require(hashlib.sha256(xml).hexdigest() == first["xml_sha256"], "XML hash")
    topology(xml, kind == "soft", case == "press", int(micros) / 1e6)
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


def integrate(mj, xml, z, n):
    m = mj.MjModel.from_xml_string(xml.decode())
    d = mj.MjData(m)
    mj.mj_forward(m, d)
    require(not m.neq and not m.nmocap and m.nflexvert == 54, "unexpected binding or vertex count")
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
        else:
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
        if not CASE.fullmatch(stem):
            raise ValueError("expected v2 case stem")
        xml, first, last = plan(folder, stem)
        report = json.loads((folder / "report.json").read_text())
        path = folder / f"{stem}.npz"
        result.update(storage(path))
        with path.open("rb") as stream:
            require(hashlib.file_digest(stream, "sha256").hexdigest() == last["npz_sha256"], "NPZ hash")
            stream.seek(0)
            with np.load(stream, allow_pickle=False) as a:
                z = {k: a[k] for k in a.files}
        n = schedule(z, first["speed"], first["substeps"])
        import mujoco as mj

        if report["mujoco"] != mj.__version__ or report["numpy"] != np.__version__:
            raise ValueError("runtime mismatch")
        result.update(integrate(mj, xml, z, n))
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
