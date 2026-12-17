"""Download the pinned MuJoCo Menagerie UR5e model into assets/cache and verify every SHA-256.

Usage: .venv/bin/python fetch_assets.py
"""

import hashlib
import pathlib
import sys
import urllib.request

HERE = pathlib.Path(__file__).resolve().parent
MANIFEST = HERE / "assets" / "menagerie_ur5e.sha256"
DEST = HERE / "assets" / "cache" / "universal_robots_ur5e"


def main() -> int:
    lines = MANIFEST.read_text().splitlines()
    commit = next(x.split()[-2] for x in lines if x.startswith("# commit:"))
    bad = 0
    for line in lines:
        if line.startswith("#") or not line.strip():
            continue
        digest, rel = line.split()
        out = DEST / rel
        if not out.exists() or hashlib.sha256(out.read_bytes()).hexdigest() != digest:
            url = f"https://raw.githubusercontent.com/google-deepmind/mujoco_menagerie/{commit}/universal_robots_ur5e/{rel}"
            out.parent.mkdir(parents=True, exist_ok=True)
            out.write_bytes(urllib.request.urlopen(url, timeout=60).read())
        ok = hashlib.sha256(out.read_bytes()).hexdigest() == digest
        bad += not ok
        print("ok " if ok else "BAD", rel)
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
