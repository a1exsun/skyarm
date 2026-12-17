"""Optional v2 NPZ lossless experiment. No solver. Keep the returned manifest digest outside the archive."""

import argparse
import hashlib
import json
import math
import resource
import tempfile
import time
import zlib
from pathlib import Path

import numpy as np

MODES = ("plain", "shuffle", "xor", "sorted", "dedup", "plain_dedup")
SOURCES = ("dev/47_soft_1000us", "dev/101_soft_1000us", "flat/press_soft_1000us", "flat/press_rigid_1000us")
STATIC = ("body_names", "geom_names")
LIMIT = 256 * 1024**2


def check(ok):
    if not ok:
        raise ValueError("invalid length, order or digest")


def digest(data):
    return hashlib.sha256(data).hexdigest()


def raw_hash(rows, contacts):
    h = hashlib.sha256(rows)
    h.update(contacts)
    return h.hexdigest()


def encode_words(a, mode):
    if mode in ("plain", "plain_dedup"):
        return a.tobytes()
    words = a.T.copy(order="C")
    if mode != "shuffle":
        words[:, 1:] ^= words[:, :-1]
    return words.view("u1").reshape(*words.shape, 8).transpose(0, 2, 1).tobytes()


def decode_words(data, n, width, mode):
    if mode in ("plain", "plain_dedup"):
        return np.frombuffer(data, "<u8").reshape(n, width)
    b = np.frombuffer(data, "u1").reshape(width, 8, n)
    words = b.transpose(0, 2, 1).copy(order="C").view("<u8").reshape(width, n)
    if mode != "shuffle":
        np.bitwise_xor.accumulate(words, axis=1, out=words)
    return words.T


def encode_block(rows, c, mode):
    parts = []
    if mode in ("dedup", "plain_dedup"):
        # Compare whole column bytes, including NaN payloads and signed zero.
        unique = {}
        ids = np.array([unique.setdefault(col.tobytes(), len(unique)) for col in rows.T], "<u4")
        parts.append(ids.tobytes())
        rows = rows[:, np.unique(ids, return_index=True)[1]]
    if mode in ("sorted", "dedup"):
        order = np.lexsort(c[:, 1:5].T[::-1])
        parts.append(order.astype("<u4").tobytes())
        c = c[order]
    parts.extend((encode_words(rows, mode), encode_words(c.view("<u8"), mode)))
    return zlib.compress(b"".join(parts), 1)


def decode_block(data, n, width, count, mode):
    size = 8 * (n * width + count * 10)
    bound = size + 4 * (width + count)
    check(0 < n and 0 < width and count >= 0 and bound <= LIMIT)
    stream = zlib.decompressobj()
    buf = memoryview(stream.decompress(data, bound + 1))
    check(stream.eof and not stream.unused_data and len(buf) <= bound)
    if mode in ("dedup", "plain_dedup"):
        ids = np.frombuffer(buf, "<u4", width)
        buf = buf[4 * width :]
        check(ids.max() < width)
        width = int(ids.max()) + 1
    if mode in ("sorted", "dedup"):
        order = np.frombuffer(buf, "<u4", count)
        buf = buf[4 * count :]
        check(np.array_equal(np.sort(order), np.arange(count)))
    cut = 8 * n * width
    check(len(buf) == cut + count * 80)
    rows = decode_words(buf[:cut], n, width, mode)
    contacts = decode_words(buf[cut:], count, 10, mode)
    if mode in ("dedup", "plain_dedup"):
        rows = rows[:, ids]
    if mode in ("sorted", "dedup"):
        original = np.empty_like(contacts)
        original[order] = contacts
        contacts = original
    return np.ascontiguousarray(rows), np.ascontiguousarray(contacts)


def pack(arrays, path, mode="plain", chunk=512):
    """Write a new directory. The caller must retain the returned SHA-256 independently."""
    check(mode in MODES and chunk > 0)
    n = len(arrays["t"])
    c = arrays["contacts"]
    check(n > 0 and c.dtype == "<f8" and c.shape == (len(c), 10))
    steps = c[:, 0]
    check(np.all((steps >= 0) & (steps < n) & (steps == np.floor(steps))) and np.all(steps[1:] >= steps[:-1]))
    fields = {}
    for k, a in arrays.items():
        check(a.flags.c_contiguous and not a.dtype.hasobject)
        fields[k] = [a.dtype.str, a.shape, digest(a)]
        if k in STATIC:
            check(a.dtype.kind == "U")
            fields[k].append(a.tobytes().hex())
        elif k != "contacts":
            check(a.dtype == "<f8" and len(a) == n)
    check(sum(a.nbytes for a in arrays.values()) <= LIMIT)
    path.mkdir()
    blocks = []
    for start in range(0, n, chunk):
        end = min(n, start + chunk)
        lo, hi = np.searchsorted(steps, [start, end])
        rows = np.concatenate(
            [
                a[start:end].reshape(end - start, -1).view("<u8")
                for k, a in arrays.items()
                if k not in STATIC and k != "contacts"
            ],
            axis=1,
        )
        part = c[lo:hi]
        raw = raw_hash(rows, part)
        data = encode_block(rows, part, mode)
        (path / f"{start}.bin").write_bytes(data)
        blocks.append([start, end, len(part), len(data), digest(data), raw])
    body = json.dumps(
        dict(version=1, mode=mode, chunk=chunk, fields=fields, blocks=blocks), separators=(",", ":")
    ).encode()
    check(len(body) <= 2**20)
    (path / "index.json").write_bytes(body)
    return digest(body)


def unpack(path, anchor):
    """Reconstruct all C-order arrays using only a block directory and trusted index digest."""
    index = path / "index.json"
    check(not path.is_symlink() and not index.is_symlink() and index.is_file() and index.stat().st_size <= 2**20)
    body = index.read_bytes()
    check(digest(body) == anchor)
    meta = json.loads(body)
    mode, chunk = meta["mode"], meta["chunk"]
    check(meta["version"] == 1 and mode in MODES and chunk > 0)
    fields = meta["fields"]
    check(
        all(shape and all(type(dim) is int and 0 <= dim <= LIMIT for dim in shape) for _, shape, *_ in fields.values())
    )
    check(len(fields["t"][1]) == 1 and fields["t"][1][0] > 0 and fields["contacts"][1][1:] == [10])
    total = sum(math.prod(shape) * np.dtype(dt).itemsize for dt, shape, *_ in fields.values())
    check(0 < total <= LIMIT and len(meta["blocks"]) == (fields["t"][1][0] + chunk - 1) // chunk)
    arrays = {}
    for k, (dt, shape, _, *extra) in fields.items():
        if k in STATIC:
            check(np.dtype(dt).kind == "U")
            arrays[k] = np.frombuffer(bytes.fromhex(extra[0]), dt).reshape(shape)
        else:
            check(dt == "<f8")
            arrays[k] = np.empty(shape, dt)
    n = len(arrays["t"])
    contacts = arrays["contacts"]
    dynamic = [a.reshape(n, -1).view("<u8") for k, a in arrays.items() if k not in STATIC and k != "contacts"]
    width = sum(a.shape[1] for a in dynamic)
    offset = 0
    check({f.name for f in path.iterdir()} == {"index.json", *(f"{i}.bin" for i in range(0, n, chunk))})
    for i, entry in zip(range(0, n, chunk), meta["blocks"], strict=True):
        start, end, count, size, encoded, raw = entry
        check(start == i and end == min(i + chunk, n) and 0 <= count <= len(contacts) - offset)
        f = path / f"{i}.bin"
        check(not f.is_symlink() and f.is_file() and f.stat().st_size == size and size <= LIMIT)
        data = f.read_bytes()
        check(digest(data) == encoded)
        rows, c = decode_block(data, end - i, width, count, mode)
        check(raw_hash(rows, c) == raw)
        col = 0
        for a in dynamic:
            a[i:end] = rows[:, col : col + a.shape[1]]
            col += a.shape[1]
        contacts[offset : offset + count] = c.view("<f8")
        offset += count
    check(offset == len(contacts))
    for k, a in arrays.items():
        check(digest(a) == fields[k][2])
    return arrays


def bench(source, mode):
    with np.load(source, allow_pickle=False) as z:
        arrays = dict(z)
    out = Path(__file__).parent / "out"
    out.mkdir(exist_ok=True)
    with tempfile.TemporaryDirectory(dir=out) as tmp:
        path = Path(tmp) / "blocks"
        cpu, wall = time.process_time(), time.perf_counter()
        anchor = pack(arrays, path, mode)
        enc, elapsed = time.process_time() - cpu, time.perf_counter() - wall
        files = [p.stat() for p in path.iterdir()]
        cpu = time.process_time()
        restored = unpack(path, anchor)
        dec = time.process_time() - cpu
        check(list(arrays) == list(restored))
        for k, a in arrays.items():
            b = restored[k]
            check(a.shape == b.shape and a.dtype == b.dtype and np.array_equal(a.view("u1"), b.view("u1")))
        return dict(
            source=source.stem,
            mode=mode,
            root=anchor,
            npz=source.stat().st_size,
            raw=sum(a.nbytes for a in arrays.values()),
            disk=sum(s.st_size for s in files),
            allocated=sum(s.st_blocks * 512 for s in files),
            encode_cpu=enc,
            encode_wall=elapsed,
            decode_cpu=dec,
            peak_rss=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss,
        )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", choices=SOURCES)
    parser.add_argument("mode", choices=MODES)
    args = parser.parse_args()
    root = Path(__file__).resolve().parents[1] / "sim/out/mixed_feed/v2"
    source = root / (args.source + ".npz")
    check(source.resolve() == source and source.is_file() and source.stat().st_size <= LIMIT)
    print(json.dumps(bench(source, args.mode)))
