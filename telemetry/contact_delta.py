"""Offline experiment only. Contacts require a pinned engine. Observations are ordinary independent NPZ arrays."""

import argparse
import hashlib
import json
import resource
import tempfile
import time
import zlib
from pathlib import Path

import numpy as np

CHUNK = 512
LIMIT = 128 * 1024**2
ENGINE = (
    "4.1.0",
    "2.5.5",
    "f45a37d25483e3a25e2218952505dc186bccc634c6c95d968f09469f80dd5148",
    "e716531414f7809bcaef14c39401460f7411b982b0853f22c0f1af04d6977257",
)
PINS = {
    "dev/47_soft_1000us": (
        "b75779445374d5bc37a202b2660570678fd34aee618af628329b694404caff7e",
        "c0be868c1b11595fe5eaab00f142ed26825210aa12a27959a8afcbfec6231625",
    ),
    "dev/101_soft_1000us": (
        "b9a6e3a78dc55920b09817b3641eae80d77c28bc0cbb7a4060bf2f9d198351c2",
        "1ac86b441838a32b71810b911dbb142bf5f35b31527b49c3b14591cb11e3cf02",
    ),
    "flat/press_soft_1000us": (
        "921b606a6c5be48d6de269a92da74697ecc2c8d96542ead652ef36ab5a0e2f33",
        "48b96c75d1fb74ca1a5f9721db2a3522da85ad977813af22a80266815f75bd09",
    ),
    "flat/press_rigid_1000us": (
        "2bae859b4f8ade952bee141f3295c1a5d266cce21e5f67b263ff6ee5524eb565",
        "6150801de0387983f267f02388e52ea884b3a0cf252dedd0c4800cd03f50de02",
    ),
}
# Raw witness roots computed before compression, separate from the archive index.
RAW = {
    "dev/101_soft_1000us": "49713ccd7cc1f17b2685169f980f4f57bf019ca8695fa3e46954fb82a2fe39bf",
    "dev/47_soft_1000us": "e2c29b5c880be8b6ba0c84afeb7f43652381239f44624fa0d153ae7f3fa0fd4a",
    "flat/press_rigid_1000us": "f47a009ce943a0c7d5cf662d52b6c68f73b2e413cc71bb0f6fa6583ac29e1397",
    "flat/press_soft_1000us": "184b793b62b7324380c41c4df882645ebdc0dc4b740737a9ef660e6fcc28a72e",
}
OUT = Path(__file__).resolve().parent / "out" / "contact_delta"


def check(cond, what):
    if not cond:
        raise ValueError(what)


def sha(data):
    return hashlib.sha256(data).hexdigest()


def file_hash(path):
    check(path.is_file() and path.resolve() == path.absolute() and path.stat().st_size <= LIMIT, "invalid file")
    with path.open("rb") as f:
        return hashlib.file_digest(f, "sha256").hexdigest()


def canonical(obj):
    return json.dumps(obj, separators=(",", ":")).encode()


def proof(a, xml):
    """Derive from input arrays before prediction. Commits to array order, shapes and every raw byte."""
    n = len(a["t"])
    check(0 < n <= 6000 and np.array_equal(a["t"], np.arange(n) * 0.001), "time grid")
    c = a["contacts"]
    check(c.dtype == "<f8" and c.shape == (len(c), 10), "contact shape")
    steps = c[:, 0]
    check(
        np.all((steps >= 0) & (steps < n) & (steps == np.floor(steps))) and np.all(steps[1:] >= steps[:-1]),
        "contact order",
    )
    fields = {}
    for k, v in a.items():
        check(not v.dtype.hasobject and v.flags.c_contiguous, "layout")
        if k not in ("body_names", "geom_names", "contacts"):
            check(len(v) == n, "missing row")
        fields[k] = [v.dtype.str, list(v.shape), sha(v.tobytes())]
    blocks = []
    for start in range(0, n, CHUNK):
        stop = min(n, start + CHUNK)
        lo, hi = map(int, np.searchsorted(steps, [start, stop]))
        h = hashlib.sha256()
        for k, v in a.items():
            if k not in ("body_names", "geom_names", "contacts"):
                h.update(v[start:stop])
        blocks.append([start, stop, lo, hi, h.hexdigest(), sha(c[lo:hi].tobytes())])
    return dict(xml=sha(xml), fields=fields, blocks=blocks)


def version(actual):
    check(tuple(actual) == ENGINE, "wrong engine")


def predictions(xml, speed, stroke):
    import mujoco as mj

    base = Path(mj.__file__).resolve().parent
    version(
        (
            mj.__version__,
            np.__version__,
            file_hash(base / "libmujoco.4.1.0.dylib"),
            file_hash(Path(mj._functions.__file__).resolve()),
        )
    )
    m = mj.MjModel.from_xml_string(xml.decode())
    d = mj.MjData(m)
    mj.mj_forward(m, d)
    m.flg_surfacevel = 1
    belt = m.geom("belt").id
    rows = []
    for i, (v, u) in enumerate(zip(speed, stroke, strict=True)):
        m.geom_surfacevel[belt, 0] = v
        if m.nu:
            d.ctrl[0] = u
        mj.mj_step(m, d)
        check(not d.warning.number.any(), "solver warning")
        if d.ncon:
            c = d.contact
            adr = c.efc_address
            normal = np.zeros(d.ncon)
            active = adr >= 0
            normal[active] = d.efc_force[adr[active]]
            rows.append(np.column_stack((np.full(d.ncon, i), c.geom, c.elem, c.dist, normal, c.pos)))
        if (i + 1) % CHUNK == 0 or i + 1 == len(speed):
            yield np.concatenate(rows) if rows else np.empty((0, 10))
            rows = []


def residual(actual, predicted):
    if actual.shape != predicted.shape:
        return "full", zlib.compress(actual.tobytes(), 1)
    xor = actual.view("<u8") ^ predicted.view("<u8")
    return "xor", zlib.compress(xor.tobytes(), 1)


def restore(mode, blob, predicted, count, expected):
    size = count * 80
    check(0 <= size <= LIMIT and mode in ("xor", "full"), "length or mode")
    stream = zlib.decompressobj()
    raw = stream.decompress(blob, size + 1)
    check(stream.eof and len(raw) == size and not stream.unused_data, "invalid compressed block")
    bits = np.frombuffer(raw, "<u8").reshape(count, 10)
    if mode == "xor":
        check(predicted.shape == bits.shape, "prediction count")
        bits = bits ^ predicted.view("<u8")
    check(sha(bits.tobytes()) == expected, "raw contact hash")
    return bits.view("<f8")


def encode(path, xml, a, witness, predict=predictions):
    path.mkdir()
    (path / "model.xml").write_bytes(xml)
    observed = path / "observed.npz"
    np.savez_compressed(observed, **{k: v for k, v in a.items() if k != "contacts"})
    records = []
    for block, pred in zip(witness["blocks"], predict(xml, a["speed"], a["stroke"]), strict=True):
        start, _, lo, hi, _, _ = block
        mode, blob = residual(a["contacts"][lo:hi], pred)
        (path / f"{start}.bin").write_bytes(blob)
        records.append([mode, len(blob), sha(blob)])
    data = canonical(dict(engine=ENGINE, witness=witness, observed=file_hash(observed), records=records))
    (path / "index.json").write_bytes(data)
    return sha(data)


def decode(path, index_root, raw_root, predict=predictions):
    index = path / "index.json"
    check(file_hash(index) == index_root and index.stat().st_size <= 2**20, "index hash")
    meta = json.loads(index.read_bytes())
    version(meta["engine"])
    w = meta["witness"]
    check(sha(canonical(w)) == raw_root, "independent proof")
    check(
        {f.name for f in path.iterdir()}
        == {"model.xml", "index.json", "observed.npz", *(f"{b[0]}.bin" for b in w["blocks"])},
        "inventory",
    )
    x = path / "model.xml"
    obs = path / "observed.npz"
    check(file_hash(x) == w["xml"] and file_hash(obs) == meta["observed"], "archive hash")
    xml = x.read_bytes()
    with np.load(obs, allow_pickle=False) as z:
        a = dict(z)
    check(list(a) == [k for k in w["fields"] if k != "contacts"], "observation keys")
    for k, v in a.items():
        check([v.dtype.str, list(v.shape), sha(v.tobytes())] == w["fields"][k], "observation hash")
    contacts = np.empty(w["fields"]["contacts"][1], "<f8")
    for b, rec, pred in zip(w["blocks"], meta["records"], predict(xml, a["speed"], a["stroke"]), strict=True):
        start, _, lo, hi, _, expected = b
        mode, size, digest = rec
        f = path / f"{start}.bin"
        check(file_hash(f) == digest and f.stat().st_size == size, "block hash")
        contacts[lo:hi] = restore(mode, f.read_bytes(), pred, hi - lo, expected)
    a["contacts"] = contacts
    result = {k: a[k] for k in w["fields"]}
    check(proof(result, xml) == w, "restored observations")
    return result


def source_data(case):
    check(case in PINS, "case")
    base = Path(__file__).resolve().parents[1] / "sim/out/mixed_feed/v2"
    x, p = (base / (case + suffix) for suffix in (".xml", ".npz"))
    check((file_hash(x), file_hash(p)) == PINS[case], "source hash")
    with np.load(p, allow_pickle=False) as z:
        return x.read_bytes(), dict(z), p.stat().st_size


def bench(case):
    xml, a, size = source_data(case)
    check(OUT.resolve() == OUT, "redirected output")
    OUT.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=OUT) as tmp:
        path = Path(tmp) / "archive"
        cpu, wall = time.process_time(), time.perf_counter()
        witness = proof(a, xml)
        raw = sha(canonical(witness))
        check(raw == RAW[case], "original witness")
        anchor = encode(path, xml, a, witness)
        enc, elapsed = time.process_time() - cpu, time.perf_counter() - wall
        files = [f.stat() for f in path.iterdir()]
        del a
        cpu, wall = time.process_time(), time.perf_counter()
        restored = decode(path, anchor, raw)
        return dict(
            case=case,
            npz=size,
            archive=sum(f.st_size for f in files),
            allocated=sum(f.st_blocks * 512 for f in files),
            observed=(path / "observed.npz").stat().st_size,
            residual=sum(f.stat().st_size for f in path.glob("*.bin")),
            rows=len(restored["contacts"]),
            raw=raw,
            index=anchor,
            enc_cpu=enc,
            enc_wall=elapsed,
            dec_cpu=time.process_time() - cpu,
            dec_wall=time.perf_counter() - wall,
            rss=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss,
        )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("case", choices=PINS)
    print(json.dumps(bench(parser.parse_args().case)))
