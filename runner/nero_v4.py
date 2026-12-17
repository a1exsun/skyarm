"""Read-only V4 dependency check. This module has no run mode."""

import ast
import sys
from pathlib import Path

if __name__ == "__main__":
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from runner import nero_foreground, nero_supervisor

V3 = "7b6e6a1a10e9b9b1e960f3722f61c233dad77548263f4ac2d002bb62f7ad8fe0"
REMOVE = {nero_foreground.BACKDROP, nero_supervisor.HOST_V3, "cockpit/native/Backdrop.swift"}
SELF = "runner/nero_v4.py"
SOURCES = {
    "cockpit/native/v4/HostV4.swift": "fa043a0f83128717a452e145a49ed9877b72c1888254c493bafb580c5e7b9f9c",
    "cockpit/native/v4/Backdrop.swift": "a38e9cb897d7578e5d79d92d1d56cf5ddfa48f51728a0fea716f6403fda71c05",
}
BINARIES = {
    "cockpit/native/out/Host-v4": "7e37ccd0d4650fb7b9f0abd8e4bd862ea88afd8025de683d940fed5555fbbf53",
    "cockpit/native/out/Backdrop-v4": "7c9b83245cffe9beb22ad8a4d3a803075e0a0a85be98d0aec7d4665160afca9b",
}


def merge(original, additions):
    """Retain Host.swift as a compilation dependency, never include old executables."""
    required = SOURCES | BINARIES
    if not REMOVE <= original.keys() or original.keys() & additions.keys():
        raise ValueError("unexpected inherited assembly")
    if additions.keys() != required.keys() | {SELF} or any(additions[k] != v for k, v in required.items()):
        raise ValueError("wrong V4 inputs")
    return {k: v for k, v in original.items() if k not in REMOVE} | additions


def check():
    files, policy = nero_foreground.assemble()
    original = {k: nero_supervisor.sha(v) for k, v in files.items()}
    if len(original) != 41 or nero_supervisor.digest(original) != V3:
        raise ValueError("wrong base assembly")
    root = nero_supervisor.ROOT
    source = nero_supervisor.read(root / "scripts/check_boundaries.py", policy)
    (pins,) = [
        ast.literal_eval(node.value)
        for node in ast.parse(source).body
        if isinstance(node, ast.Assign)
        and len(node.targets) == 1
        and isinstance(node.targets[0], ast.Name)
        and node.targets[0].id == "EXPERIMENTS"
    ]
    if not (SOURCES.keys() | {SELF}) <= pins.keys():
        raise ValueError("unregistered V4 sources")
    expected = {name: pins[name] for name in (*SOURCES, SELF)} | BINARIES
    manifest = merge(original, expected)
    for name, pin in expected.items():
        nero_supervisor.read(root / name, pin)
    return manifest


def require_check(args):
    if args != ["--check"]:
        raise SystemExit("only --check is supported")


if __name__ == "__main__":
    require_check(sys.argv[1:])
    manifest = check()
    print("foreground-v4", nero_supervisor.digest(manifest), len(manifest))
