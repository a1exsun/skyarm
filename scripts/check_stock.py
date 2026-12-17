"""Review stock-model probe sources and asset manifests without importing any robotics package."""

import hashlib
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1] / "research"
# Source, asset list, local checkout relative to research/. Archives intentionally omit local checkouts.
STOCK = {
    "nero": (
        "d12cbd854bb02531fc89bcaf604e94b598eb22b8e25f32dbdffc51e0d61a542a",
        "127e4032d2743a9cae5b79f5de3b3f25ff024d5eaa429e086d38b2ae4670b979",
        "work/grip8e1/a/mujoco/agilex_arm/agilex_nero",
    ),
    "openarm": (
        "e5fef174a5d37ffb56a1b4a791b00af530625c98a52150758c82f6852fa6e904",
        "fead1bef2eae4881e5307cb147cab7eba550bad98fcdd473283b0f23a2e91d90",
        "work/quote173/openarm_mujoco",
    ),
    "omy": (
        "100eaf1f9b3867c829518fed87229d8d118b3b49214957b5ec3b341863f89684",
        "437cc5af0000d6e5700fc149b3ed6f0684582940aec7ffcbc42de1da22f3c8d3",
        "work/quote173/open_manipulator",
    ),
}


def verify(path, digest):
    if not path.is_file() or path.resolve() != path:
        raise ValueError(f"missing or redirected stock input: {path}")
    with path.open("rb") as stream:
        if hashlib.file_digest(stream, "sha256").hexdigest() != digest:
            raise ValueError(f"review changed model, probe or manifest: {path}")


def check(assets):
    verify(ROOT / "b7_static.py", "01607b275baad309636801fcc92a77cc1213a8a527874a7a451c5b56b704bab0")
    verify(ROOT / "faces173.py", "24c860a46d7b2453772f7b01d5961d50fc6a8b103c92494cd23c4f2e06a992fd")
    verify(ROOT / "bench173.py", "dd96a4b2bbbb7f7111b6d13a5b1dc87adf03910e30ee005a240d58ca3df0ec02")
    for name, (probe, manifest, directory) in STOCK.items():
        verify(ROOT / f"{name}_probe.py", probe)
        path = ROOT / f"{name}.sha256"
        verify(path, manifest)
        if assets:
            lines = path.read_text().splitlines()
            for line in lines:
                digest, rel = line.split(maxsplit=1)
                verify(ROOT / directory / rel, digest)
            print(f"{name}: {len(lines)} stock files verified")


if __name__ == "__main__":
    if sys.argv[1:] not in ([], ["--assets"]):
        sys.exit("usage: check_stock.py [--assets]")
    check(bool(sys.argv[1:]))
