"""Pinned compact J02 snapshot. Keep the original supervisor, protocol and worker."""

import ast
import os
import secrets
import signal
import stat
import sys
from pathlib import Path

if __name__ == "__main__":
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from runner import j02_supervisor as original
from runner import nero_supervisor as base

SELF = "runner/j02_layout.py"
STYLE = "cockpit/j02_compact.css"
CSS = "cockpit/j01.css"
GATEWAY = "cockpit/j02_gateway.py"
OLD = "d0271c67c417aac296040f8fc29cd8d2bb424513afeecba900bcb0aed543caff"
OLD_CSS = "da998af7fc5f407afcf62860857057b4b298b7ba780871d42b9c6ade1c5748fb"
OLD_GATE = "b54fa5182fe586fbc31caa6076c40f93d360c5dee425a22cb2f2ca9e2348c348"
NEW_CSS = "0c253fc75b1a991c74925d9f34b00e3bb6009e7821e5e3d79bde8ba24e6ccdf2"
NEW_GATE = "919fba5dccc43a740932410b38b206b7fe42e271d3e1c7b8a743c13eb1d2c53e"
EXPRESSION = b'j01_gateway.PINS["/j01.css"]'


def repin(raw):
    base.check(raw.count(EXPRESSION) == 1, "ambiguous CSS pin")
    return raw.replace(EXPRESSION, base.canonical(NEW_CSS), 1)


def mapping(css, source, compact):
    base.check(base.sha(css) == OLD_CSS and base.sha(source) == OLD_GATE, "wrong original pair")
    base.check(base.sha(compact) == NEW_CSS, "wrong compact CSS")
    updated = repin(source)
    base.check(base.sha(updated) == NEW_GATE, "unexpected gateway bytes")
    return {CSS: compact, GATEWAY: updated}


def manifest(files):
    return {name: base.sha(raw) for name, raw in files.items()}


def validate(files):
    base.check(len(files) == 58 and base.digest(manifest(files)) == OLD, "wrong base assembly")


def assemble():
    files, policy = original.assemble()
    validate(files)
    source = base.read(base.ROOT / "scripts/check_boundaries.py", policy)
    (pins,) = [
        ast.literal_eval(n.value)
        for n in ast.parse(source).body
        if isinstance(n, ast.Assign)
        and len(n.targets) == 1
        and isinstance(n.targets[0], ast.Name)
        and n.targets[0].id == "EXPERIMENTS"
    ]
    base.check(SELF in pins and pins.get(STYLE) == NEW_CSS, "unregistered compact layout")
    compact = base.read(base.ROOT / STYLE, NEW_CSS)
    result = files | mapping(files[CSS], files[GATEWAY], compact) | {SELF: base.read(base.ROOT / SELF, pins[SELF])}
    return result, policy


def plan(mode, inputs):
    return original.plan(mode, inputs) | dict(
        layout="compact", parent=OLD, replacements={CSS: [OLD_CSS, NEW_CSS], GATEWAY: [OLD_GATE, NEW_GATE]}
    )


def parse(args):
    base.check(args in (["--check"], ["--observe"], ["--interact"]), "explicit mode required")
    return args[0][2:]


def main():
    mode = parse(sys.argv[1:])
    files, policy = assemble()
    hashes = manifest(files)
    inputs = base.digest(hashes)
    if mode == "check":
        print("J02-compact", len(files), inputs)
        for key in ("observe", "interact"):
            print(key, base.digest(plan(key, inputs)))
        return 0
    for fd in (0, 1):
        base.check(stat.S_ISFIFO(os.fstat(fd).st_mode), "dedicated pipes required")
        os.set_blocking(fd, False)
    os.umask(0o077)
    folder = base.ROOT / "runner/out" / ("j02-compact-" + mode + "-" + secrets.token_hex(16))
    base.check(folder.resolve() == folder, "redirected folder")
    folder.mkdir(parents=True, exist_ok=False)
    print(folder, file=sys.stderr, flush=True)
    driver = original.Supervisor(folder)
    driver.mode = mode
    driver.cell_pin = hashes[original.CELL]
    preregistration = base.canonical(plan(mode, inputs))
    driver.preregistration_pin = base.sha(preregistration)
    base.seal(folder / "preregistration.json", preregistration)
    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, driver.cancel)
    files["mode.json"] = base.canonical(mode)
    hashes["mode.json"] = base.sha(files["mode.json"])
    for name, raw in files.items():
        base.seal(driver.snapshot / name, raw, 0o500 if name in (original.HOST, original.BACKDROP) else 0o400)
        base.read(driver.snapshot / name, hashes[name])
    return original.session(driver, hashes, policy)


if __name__ == "__main__":
    sys.exit(main())
