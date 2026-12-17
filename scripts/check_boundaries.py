"""Review-sensitive interfaces. Parse sources as data, never run a window or a collector."""

import ast
import hashlib
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def structure(node):
    return ast.dump(node, include_attributes=False)


# Pin the entire reviewed launch surface, including cleanup and the code before the dry-run branch.
WINDOW_SHA = "d46dca4f047f6a6f0b96f2c00b9975324064741c27bb30c5784dea312a84bff1"


# Both the collector and its injectable fixture run with access to local files. Re-review before changing pins.
WITNESS = {
    "capture.py": "421ffe31cfccdb67ea5bca13444d5b50150d26c5832a2c0bdfba3c73116aedfe",
    "test_capture.py": "86a94480a628f88adcd6751b7fefed813361e83ab38b1dc1f644cd05cbbef779",
}


def witness_errors(name, data):
    if hashlib.sha256(data).hexdigest() != WITNESS.get(name):
        return [f"evaluation/{name}: review command, window scope, read/write paths and synthetic fixtures"]
    return []


def window_errors(data):
    if hashlib.sha256(data).hexdigest() != WINDOW_SHA:
        return ["cockpit/window.swift changed: review origin, isolated profile, arguments and bounded EOF cleanup"]
    return []


def runner_errors(source):
    tree = ast.parse(source)
    errors = []
    windows = [n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == "Window"]
    if len(windows) != 1:
        return ["expected a single Window supervisor"]
    launch = ast.parse(
        """subprocess.Popen(
            ["/usr/bin/swift", ROOT / "cockpit/window.swift", str(self.port), "--segments"],
            cwd=ROOT, stdin=subprocess.PIPE, start_new_session=True
        )""",
        mode="eval",
    ).body
    calls = [n for n in ast.walk(windows[0]) if isinstance(n, ast.Call)]
    launches = [n for n in calls if ast.unparse(n.func).startswith("subprocess.")]
    if [structure(n) for n in launches] != [structure(launch)]:
        errors.append("window helper takes only the local port and --segments, with a private pipe")
    allowed = {
        "str",
        "RuntimeError",
        "subprocess.Popen",
        "self.check",
        "self.child.poll",
        "self.child.stdin.close",
        "self.child.wait",
        "self.child.terminate",
        "self.child.kill",
        "time.sleep",
    }
    if any(ast.unparse(n.func) not in allowed for n in calls):
        errors.append("unexpected action in window supervisor")
    if not any(ast.unparse(n.func) == "self.child.stdin.close" for n in calls):
        errors.append("supervisor must close the pipe")
    # Keep evidence references in exactly two statements. No read, write or fallback from station logs.
    expected = {
        "segments": 'if args.source != "script":\n    row["evidence"] = str(run / "evidence" / f"{i:02d}.json")',
        "execute": 'if args.source != "script":\n    (run / "evidence").mkdir()',
    }
    for function, snippet in expected.items():
        statements = [
            n
            for fn in tree.body
            if isinstance(fn, ast.FunctionDef) and fn.name == function
            for n in ast.walk(fn)
            if isinstance(n, ast.If) and structure(n) == structure(ast.parse(snippet).body[0])
        ]
        if len(statements) != 1:
            errors.append(f"{function}: expected independent per-segment evidence reservation")
        for stmt in statements:
            stmt.body.clear()
    for node in ast.walk(tree):
        if isinstance(node, ast.Constant) and isinstance(node.value, str) and "evidence" in node.value.lower():
            errors.append(f"line {node.lineno}: runner must not produce evidence")
        if isinstance(node, ast.keyword) and node.arg == "evidence":
            errors.append(f"line {node.lineno}: unexpected evidence argument")
    return errors


def replay_errors(source):
    """Keep the only integration loop command-driven even when the source pin is renewed."""
    tree = ast.parse(source)
    functions = [n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name == "integrate"]
    if len(functions) != 1:
        return ["expected one mixed-feed integrator"]
    fn = functions[0]
    loops = [n for n in fn.body if isinstance(n, ast.For) and ast.unparse(n.iter) == "range(n)"]
    if len(loops) != 1:
        return ["expected one uninterrupted step loop"]
    loop = loops[0]
    errors = []
    calls = [
        ast.unparse(n)
        for n in sorted((n for n in ast.walk(tree) if isinstance(n, ast.Call)), key=lambda n: n.lineno)
        if ast.unparse(n.func).startswith("mj.")
    ]
    if calls != ["mj.MjModel.from_xml_string(xml.decode())", "mj.MjData(m)", "mj.mj_forward(m, d)", "mj.mj_step(m, d)"]:
        errors.append("only XML initialization, one forward and one step site permitted")
    setup = [ast.unparse(n) for n in fn.body[: fn.body.index(loop)]]
    if not {"d = mj.MjData(m)", "mj.mj_forward(m, d)", "belt = m.geom('belt').id", "m.flg_surfacevel = 1"} <= set(
        setup
    ):
        errors.append("missing XML-only initialization or belt selection")
    writes = [
        ast.unparse(n)
        for n in ast.walk(fn)
        if isinstance(n, (ast.Attribute, ast.Subscript)) and isinstance(n.ctx, (ast.Store, ast.Del))
    ]
    if sorted(writes) != ["d.ctrl[0]", "m.flg_surfacevel", "m.geom_surfacevel[belt, 0]"]:
        errors.append("unexpected replay write")
    body = [ast.unparse(n) for n in loop.body]
    required = [
        "equal(k, 'qpos', d.qpos, z['qpos'][k])",
        "equal(k, 'qvel', d.qvel, z['qvel'][k])",
        "m.geom_surfacevel[belt, 0] = z['speed'][k]",
        "if m.nu:\n    d.ctrl[0] = z['stroke'][k]",
        "mj.mj_step(m, d)",
        "offset = compare_contacts(k, d, z['contacts'], offset)",
    ]
    if [stmt for stmt in body if stmt in required] != required:
        errors.append("compare state before the two commands, then step and compare contacts")
    return errors


# Re-review the complete verifier, including the paths before and after integrate().
MIXED_REPLAY_SHA = "f95ba33efd520aad69325c763a094f70ed110f8105591331d94361095555aebf"


# These experiments must remain isolated from the normal decoder and the direct byte codec.
EXPERIMENTS = {
    "perception/drum_pair.py": "77836bf52cf97020c937d899ac5335b079d3c2ffe6e96bf374ad09b0c7db7dee",
    "perception/drum_unwrap.py": "d731f8ecffc2bb3a1afc2a894b577b8e11e83c20a7da41816493da0c1a779cb5",
    "perception/test_drum_unwrap.py": "6e8c073f411acdde905b27afd0760946c36c8dbe78743f0505300afef6920f54",
    "validation/enclosure/matrix_pb01_base.json": "94e82da9fbfb9dd06e6ba4599e6f0726c1e1142fd4e1a9db5799941cdf67438a",
    "validation/enclosure/matrix_pb01_cg.json": "89ee1132bd03515e4d439257f55fa0cd91ae7c596fb7afc2877bd72d6714087c",
    "validation/enclosure/matrix_pb01_dense.json": "c9dd51b94bfe14352822cacea4da38697132cbab4dd8f6388de1f8803c24b646",
    "perception/drum_calibration.py": "afea8a23804c2001bb3448778e124d4429b7088195efffa8292b2a12d470de98",
    "telemetry/contact_delta.py": "a49b8f4e105aa80d1ad6051d423cae6d63ff38eee91c0396af13b5e10597b9b6",
    "telemetry/mixed_codec.py": "502df6f4696f7a002fc4ded3e35191ada105f202c2892b864fd64f50d45f3a40",
}


# Reports may append findings below the original protocol. Never rewrite the registered portion.
PROTOCOLS = {
    "validation/enclosure/GRID.md": (1392, "e009e9a6de573ff3e9ed821e2bfbc33b687892b8c47ce8df03373804e3383e0a"),
    "validation/enclosure/LOAD.md": (1426, "ec77caca9b37a3d7158c5a14922c07a0e85f0dc15f98f172a89246fed4a9f0e3"),
    "perception/DRUM_UNWRAP.md": (1855, "5ae46997fc6437155a3c4cb13a82a37e4848077f79633eb9de6a8280b572c35f"),
}


def main():
    errors = runner_errors((ROOT / "runner/batch.py").read_text(encoding="utf-8"))
    errors.extend(window_errors((ROOT / "cockpit/window.swift").read_bytes()))
    verifier = ROOT / "telemetry/mixed_replay.py"
    if verifier.resolve() != verifier or hashlib.sha256(verifier.read_bytes()).hexdigest() != MIXED_REPLAY_SHA:
        errors.append("review mixed replay initialization, command-only stepping and exact state comparisons")
    else:
        errors.extend(replay_errors(verifier.read_text()))
    for name, (size, digest) in PROTOCOLS.items():
        path = ROOT / name
        if (
            not path.is_file()
            or path.resolve() != path
            or hashlib.sha256(path.read_bytes()[:size]).hexdigest() != digest
        ):
            errors.append(f"changed preregistration: {name}")
    for name, expected in EXPERIMENTS.items():
        path = ROOT / name
        if not path.is_file() or path.resolve() != path or hashlib.sha256(path.read_bytes()).hexdigest() != expected:
            errors.append(f"review independent experiment boundaries: {name}")
    for name in WITNESS:
        path = ROOT / "evaluation" / name
        if path.is_symlink() or path.resolve() != path or not path.is_file():
            errors.append(f"expected regular file at {path}")
        else:
            errors.extend(witness_errors(name, path.read_bytes()))
    for error in errors:
        print(error, file=sys.stderr)
    return int(bool(errors))


if __name__ == "__main__":
    sys.exit(main())
