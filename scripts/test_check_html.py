"""check_html accepts the archived replay and rejects each kind of damage, on in-memory copies only."""

import base64
import json
import struct
import sys
import unittest
import zlib
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import check_html as ch  # noqa: E402

ROOT = Path(__file__).resolve().parent.parent


def tiny_png():
    def chunk(kind, body):
        return struct.pack(">I", len(body)) + kind + body + struct.pack(">I", zlib.crc32(kind + body))

    ihdr = struct.pack(">IIBBBBB", 1, 1, 8, 0, 0, 0, 0)
    return ch.PNG_SIG + chunk(b"IHDR", ihdr) + chunk(b"IDAT", zlib.compress(b"\0\0")) + chunk(b"IEND", b"")


URI = ch.PREFIX + base64.b64encode(tiny_png()).decode()
TRACE = {"s": {"result": "A", "reason": "正常", "steps": [{"images": {"top": URI, "side": URI, "bottom": URI}}]}}


def page(data=TRACE, extra=""):
    return (
        f'<!doctype html><html lang="zh"><p>{extra}</p><script>\nconst data = {json.dumps(data)},\n x = 1;\n</script>'
    )


class CheckHtml(unittest.TestCase):
    def test_good_pages(self):
        self.assertEqual(ch.errors(page(), trace=TRACE), [])
        archived = (ROOT / "results/index.html").read_text(encoding="utf-8")
        metrics = json.loads((ROOT / "results/metrics.json").read_text(encoding="utf-8"))
        self.assertEqual(ch.errors(archived, metrics=metrics), [])

    def test_damage_is_rejected(self):
        truncated = json.loads(json.dumps(TRACE).replace(URI, URI[:-8]))
        missing_view = {"s": {**TRACE["s"], "steps": [{"images": {"top": URI, "side": URI}}]}}
        cases = {
            "placeholder": page().replace("x = 1", 'x = "@MODE@"'),
            "network": page(extra='<img src="https://example.invalid/a.png">'),
            "two scripts": page() + "<script>1</script>",
            "truncated png": page(truncated),
            "missing view": page(missing_view),
            "no data": page({}),
        }
        for name, bad in cases.items():
            with self.subTest(name):
                self.assertNotEqual(ch.errors(bad), [])
        changed = {"s": {**TRACE["s"], "reason": "超时"}}
        self.assertNotEqual(ch.errors(page(changed), trace=TRACE), [])

    def test_archived_page_against_tampered_metrics(self):
        archived = (ROOT / "results/index.html").read_text(encoding="utf-8")
        for path, value in ((("qwen", "rows", "超时", "reason"), "正常"), (("qwen", "summary", "passed"), 12)):
            metrics = json.loads((ROOT / "results/metrics.json").read_text(encoding="utf-8"))
            node = metrics
            for k in path[:-1]:
                node = node[k]
            node[path[-1]] = value
            with self.subTest(path):
                self.assertNotEqual(ch.errors(archived, metrics=metrics), [])
        metrics = json.loads((ROOT / "results/metrics.json").read_text(encoding="utf-8"))
        self.assertNotEqual(ch.errors(archived.replace('"audit": "通过', '"audit": "失败', 1), metrics=metrics), [])


if __name__ == "__main__":
    unittest.main()
