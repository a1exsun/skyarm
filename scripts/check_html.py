"""Read-only integrity check of generated replay pages (demo.py, benchmark.py replay, archived results/index.html).

A page passes when it has one inline script, no leftover template placeholder, no network reference, every step's
three views resolve to a complete PNG (chunk CRCs and IEND), and its embedded data matches the given trace or the
archived metrics. Determinism (same input, same bytes) is checked by scripts/check.sh running demo.py twice.

Usage: python3 -I scripts/check_html.py PAGE [--trace trace.json] [--metrics metrics.json]
"""

import argparse
import base64
import binascii
import json
import re
import struct
import sys
import zlib
from pathlib import Path

PNG_SIG = b"\x89PNG\r\n\x1a\n"
PREFIX = "data:image/png;base64,"


def png_ok(b):
    if not b.startswith(PNG_SIG):
        return False
    i = len(PNG_SIG)
    while i + 12 <= len(b):
        (n,) = struct.unpack(">I", b[i : i + 4])
        kind, body, crc = b[i + 4 : i + 8], b[i + 8 : i + 8 + n], b[i + 8 + n : i + 12 + n]
        if len(crc) != 4 or zlib.crc32(kind + body) != struct.unpack(">I", crc)[0]:
            return False
        i += 12 + n
        if kind == b"IEND":
            return i == len(b)
    return False


def embedded(page):
    scripts = re.findall(r"<script>(.*?)</script>", page, re.S)
    if len(scripts) != 1:
        raise ValueError(f"expected one inline script, found {len(scripts)}")
    decoder = json.JSONDecoder()

    def value(name):
        m = re.search(rf"\b{name}\s*=\s*", scripts[0])
        return decoder.raw_decode(scripts[0], m.end())[0] if m else None

    return value("data"), value("png")


def audit_line(row, base):
    # Frozen format of benchmark.replay at 55b6d55, which produced results/index.html.
    head = ("通过" if row["pass"] else "失败") + f" · 模型闭环 {row['ms']:.1f} ms · 基线 {base['ms']:.1f} ms"
    return head + " ｜ " + " → ".join(f"{c.get('skill', '拒绝')} ({c['ms']:.0f} ms)" for c in row["calls"])


def errors(page, trace=None, metrics=None):
    out = [f"placeholder {p} left" for p in ("@DATA@", "@MODE@") if p in page]
    if re.search(r"""(?:src|href|action)\s*=\s*["']?(?:https?:)?//|https?://|\bfetch\(|\bimport\(""", page):
        out.append("network reference in a page that must work offline")
    try:
        data, png = embedded(page)
    except ValueError as e:
        return out + [str(e)]
    if not isinstance(data, dict) or not data:
        return out + ["no embedded scenario data"]
    used = set()
    for name, scenario in data.items():
        if not scenario.get("steps"):
            out.append(f"{name}: no steps")
        for k, step in enumerate(scenario.get("steps", [])):
            if set(step.get("images", {})) != {"top", "side", "bottom"}:
                out.append(f"{name}[{k}]: views {sorted(step.get('images', {}))}")
                continue
            for view, ref in step["images"].items():
                if png is not None:
                    if not isinstance(ref, int) or not 0 <= ref < len(png):
                        out.append(f"{name}[{k}].{view}: image index {ref!r} out of range")
                        continue
                    used.add(ref)
                    ref = png[ref]
                try:
                    ok = ref.startswith(PREFIX) and png_ok(base64.b64decode(ref[len(PREFIX) :], validate=True))
                except (AttributeError, binascii.Error):
                    ok = False
                if not ok:
                    out.append(f"{name}[{k}].{view}: not a complete PNG data URI")
    if png is not None and not ('id="audit"' in page and ".audit" in page):
        out.append("replay page lost its audit line")
    if png is not None and used != set(range(len(png))):
        out.append(f"{len(png) - len(used)} stored images are never shown")
    if trace is not None and data != trace:
        out.append("embedded data differs from trace.json")
    if metrics is not None:
        rows, base = metrics["qwen"]["rows"], metrics["baseline"]["rows"]
        if set(rows) != set(data):
            out.append("scenario set differs from metrics")
        for name in set(rows) & set(data):
            row, got = rows[name], data[name]
            if (got["result"], got["reason"]) != (row["result"], row["reason"]):
                out.append(
                    f"{name}: outcome {got['result']}/{got['reason']} != metrics {row['result']}/{row['reason']}"
                )
            if got.get("audit") != audit_line(row, base[name]):
                out.append(f"{name}: audit line does not match metrics")
        s = metrics["qwen"]["summary"]
        calls = [c for r in rows.values() for c in r["calls"]]
        if (s["passed"], s["valid"], s["decisions"]["n"]) != (
            sum(r["pass"] for r in rows.values()),
            sum(c["valid"] for c in calls),
            len(calls),
        ):
            out.append("metrics summary disagrees with its rows")
    return out


def main(argv):
    ap = argparse.ArgumentParser()
    ap.add_argument("page", type=Path)
    ap.add_argument("--trace", type=Path)
    ap.add_argument("--metrics", type=Path)
    a = ap.parse_args(argv)
    load = lambda p: json.loads(p.read_text(encoding="utf-8")) if p else None  # noqa: E731
    found = errors(a.page.read_text(encoding="utf-8"), load(a.trace), load(a.metrics))
    for e in found:
        print(f"{a.page}: {e}", file=sys.stderr)
    return 1 if found else 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
