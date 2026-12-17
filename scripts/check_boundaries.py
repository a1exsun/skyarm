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
    "runner/test_nero_station.py": "e0be8970cb758caf1bbee0ccb7b5faeb31330817029540a2650ef217b7b83df6",
    "runner/nero_client.py": "c37dcec77f670671055174664037cfd8143c6b76a5dfab571e50f0a60a0bc1ad",
    "runner/nero_station.py": "affd5cb1b37a275ceeec6a7793d1c6584efed55b9133599180f4dc1a75187523",
    "validation/test_pick.py": "470ccc4df5d7d43da14c43f1add1e5b2f8a3b495404e4ec470c56078fa5e333f",
    "validation/pick.py": "ff6289f8c47ecbb390e34e5e26246fdb51a36d4e90387fd238e70284b97f4b80",
    "cockpit/native/Host.swift": "73fb9dc3bb16589227f50a8c86a9dcab9965ab8a440933f84f472a1acd6b3101",
    "cockpit/native/Checks.swift": "52ae572406e17917fc1f43293713537b65f7818e85a397462264216911969258",
    "cockpit/native/Audit.swift": "51c26ff81e86e9fc692941f3100180b11ba5b5de9831fe7f92467bb40adddaa5",
    "perception/prints/3.png": "fcfc7ea8d8fe5cdfbb1614c62bfbf9a3681a7ac6ecb6153530bf97ca2c151d4b",
    "perception/prints/2.png": "0ec2128908f50d979d3455dfdfe2c70c02776c610a24f681d7c471aafd9cb4ba",
    "perception/prints/1.png": "e939ffc5dedbf2f5ab6809b2461a72e663adb6c97f5be182d7ca2814f6ac14c9",
    "perception/prints/0.png": "1f47bc1afd84ea544742d11c9cd3b7334c3d453d793528b7824e908e9b37f6c9",
    "perception/test_nero_print.py": "4790f3fffc1bb59bd9908eb526d9bcb0155f9a6cfa6e95c4f372580d2bf95369",
    "perception/nero_bottom.py": "66743612958b9abab11fd1728057a7e153ed0d127d3fb8d6067221ddd55fc925",
    "perception/nero_scan_score.py": "b86abdfdbc5e3f2b862b138340e3c995dedfb2fccc8bb59fcad455f1a9960469",
    "perception/nero_scan_capture.py": "023f10d5c589f251789fcc70a4fd50fe0ad77f1eed9d77633c82667dce632c06",
    "perception/nero_scan.py": "c240d5ce2e1cb66096ba572678e278dca7e241ab98d4824eef7e50bff30834ef",
    "perception/nero_print.py": "f0e75166ec6dcacbd5358fbdadc1078ae315c12fdb9d2c52e3426d806b26a435",
    "telemetry/test_press_replay.py": "c364f0df0a75f17f9725a3cbe1754b9b4bcd0459991de8ffc6e63ad27c6c7727",
    "telemetry/press_replay.py": "dcc8ad05b9d83ae51ccb043ec5ca9e484aad35d4791eda0f22e62083672a3ff0",
    "sim/test_pb_live.py": "41a44f83bc698a698b91758f1689055b925e967bb109ea90b4f015eef81e2ed6",
    "sim/pb_live.py": "0d0c108b40e991b91969d21ed4193db213965a050b6d98837ef1bae0abe01b4b",
    "sim/test_nero_outfeed.py": "26d86fa2a039e1cf93bfc29e2777cbc53138d20e94c1f5675aa886e628828f34",
    "sim/nero_outfeed.py": "4868458a004fe12d0557c4d273503c33d8cc3db6390865b64c484d9987ce6513",
    "sim/test_nero_pick.py": "9d27cbcd3d0543deeeb7e78617cf7ab61c8a13236b674f7f64557fe15bae0a56",
    "sim/nero_pick_trial.py": "65a87fd472518a3ed8031370335bc12db41a5c15319d4666238692f01afbe258",
    "sim/nero_pick.py": "e2706dfd2e9b9e509cd3bffd21bc2f687475ec4b0b1947da5c86121008dd067f",
    "cockpit/test_nero.mjs": "e931f9e05baf14f647917d826abd572bcdc8aa1cbc8a50ea7a7917edd61bf0b6",
    "cockpit/test_nero_panel.py": "c47d0fe0ae8415f878b89a1219192e565ffeae505ea6be54ff249f09decbff10",
    "cockpit/nero_panel.py": "ef7547f55d1ff2f999cbb6076f0e11a7836a6c52b94a0a4914cde798b13c2d8b",
    "cockpit/nero.css": "a9f7efa1b556a599514a589619c33613551b77ae4d2facb510eb326bc1cc9d1d",
    "cockpit/nero.js": "3aa2a704e565522fe976c8a13feb2fa032379f8badfb166daef3ed330a70aec8",
    "cockpit/nero.html": "962c1083da0dd01a9e89f92e15d2a69a99b8e62b46188deaa6081c12b6aa5764",
    "perception/arrival_score.py": "087f1d07cc2a3ed54fb76e1cd66b8705106822260ff2a81765ea00bfea6a9dd9",
    "perception/arrival_predict.py": "a07f2d3c14b8ea992dd464b20bcd690434c304934ee5d605370a97c62ec3c1b5",
    "perception/arrival_capture.py": "398b0059de87fed0499b2fc6ec9b28872488075c57b080c98a68c61b29047137",
    "perception/test_belt_select.py": "22b361ba0795eb14a26511ef31fbe8c598896aa540bc8e99d5b42f9798465a21",
    "perception/belt_select.py": "ead1b66cfbc090785e077031bc46619a9a0901a187f1627ea3450c945458e804",
    "sim/nero_press.py": "82ab8aca2d0dee77c9fa4f4e7f8f3a4556b9fc4d0479686600fea97d43d84a2c",
    "validation/test_nero.py": "82eff8085a515a1c9aa9d8357c289e3f7aa86578112678cb18fe9f7390340284",
    "validation/nero.py": "7398e6f2de7c2610684478ec3bde028519c24e76ea98bb37be3353017c1b2cdf",
    "sim/test_nero_press.py": "b7354455036f0d79d6dac527a99302b046ef32247a0489681cc3f26b3d84a1ce",
    "render/nero_scene.py": "23efc0e9c212f0f56502553ae5526414c422313829e4b9876f9679ba301e327d",
    "render/test_nero_raw.py": "b255767c12d94dd86ad1e74359595f871359684988e9f04a767628724ada1e6e",
    "render/nero_raw.py": "e4f96a7ef1f211e7bd873f243e5b22602433085442aeab1733d4a2710e63f10e",
    "perception/belt_predict.py": "ddd085a7d96e3b96acd87dfb58f3df02e5bfc0aeaa3281312edc0d62fd454ecc",
    "perception/belt_score.py": "eea3228507e41897ce5f389415cfff9965b6a5033f4c8f7bf53c1c420a08e340",
    "perception/belt_capture.py": "c62cc8d6318d0d81d243cf30d5cbac486d50b0680ebe547b2198966f10ddea51",
    "perception/test_belt_pose.py": "3ed224c769a310587a76f745304e2c0ece96a580fc3437634a95b7f9c4fa22d6",
    "perception/belt_pose.py": "fef6d2a1036f677a429800756a567499e9d46514a048672f9f621bf236fdfb15",
    "telemetry/test_nero_replay.py": "adbd2f09c7c961507a37b558ca823ad7c0ba376bb1041848263402353b9bc45a",
    "telemetry/nero_replay.py": "99b6399e7b1976125204b28d638fc4e105ac6caa5932f1a360ded5bbe0861452",
    "evaluation/test_click_audit.py": "4993cb6f8a4577e95eec447ebd2b5f77ffc01619d535fc0b78d3ec8314e4eb37",
    "evaluation/click_audit.py": "54d830f7aef876edcfd950834e0232024887770d8552341771e601f82bc9ec25",
    "sim/feed_trial.py": "7dca82764a22d6841a0fd8216605841f0c13eba94114228c37179c0279e6452c",
    "sim/test_feed_cell.py": "3ba7bc2ca221c96f13e9b28c2bcfc2122f9b1f3e2be926e14f1c67fcc96175a0",
    "sim/test_feed_sense.py": "c3bc6ea8d095b08a5ff5540438ee64d9e6e0fc056cf787f3b58b535b1e1b8186",
    "sim/feed_cell.py": "79c97207b49f72dc8fcd37ef497ea673f24482d6f756218ec8c4dda9b61d33e5",
    "sim/feed_sense.py": "3a13ac8165813338d05494809361f3244d2d9cc9946b814e682d62432eb19938",
    "sim/test_nero.py": "2936d361d8b08123ab974ed87d9df4267c0ecf61fc002eb979b78ff434dacfb7",
    "sim/nero_trial.py": "f2d0cc21318232703ed428f9492c085ea718ec2b9b79d2857c2831ad44ed3dc9",
    "sim/nero.py": "2f63579376bbdfed167f1c91177fa1bad1f5e75f2dd3f825368f28c87304a1b9",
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
    "perception/NERO_SCAN.md": (2414, "bc1ccfce5d56f5409484a15ea7fdc5b87e7ab7fbf11b71b9cedfd453b372f17a"),
    "sim/NERO_PICK.md": (2259, "02e0df74dc7daaecbca2c6d723942348a277a06cf2c802789d2a2fae458d0d9a"),
    "sim/PB_LIVE.md": (1933, "c0098ffd8fabeb2b6785c55198fd1e64241326e57dad8f7f25fb7a841cf6a67d"),
    "perception/ARRIVAL.md": (2288, "f2db05461c6ed13942936096a510386473724d7c05924cb2e9ddb3d6b7e760cc"),
    "sim/NERO_PRESS.md": (9361, "468a6d5c18dff837e089d0ff8389f97e6a3448377903ff2c342113c6110fdc90"),
    "sim/FEED_CELL.md": (12942, "45e94c1fdab7b4ba86b8f3fa5f491465d6f89aa4f679500161b1417975e7c3d7"),
    "render/NERO.md": (1264, "70153f91422beb15509e64c571b58c333d93ffc8db70bb20877130bf693700f8"),
    "perception/BELT_POSE.md": (2551, "fdea1616749661638743ef82dc558463ba692243e8ac1faf931b1f6fff8b6213"),
    "validation/nero/PRESS.md": (2556, "6b6bfa321374215c2cb5ee4a1a762e53c9eacfc95ce866f5ee0e976e0a68d6b2"),
    "validation/nero/README.md": (3596, "965ff1872fccd32337a63de1b65b0d955b5ce4693e99a260e60aca0b930af2e7"),
    "sim/NERO.md": (9671, "ecbda357b1cc0d4e297d8074572bf80448c897fd030b74b579e30d117d56bbc7"),
    "validation/enclosure/GRID.md": (1392, "e009e9a6de573ff3e9ed821e2bfbc33b687892b8c47ce8df03373804e3383e0a"),
    "validation/enclosure/LOAD.md": (1426, "ec77caca9b37a3d7158c5a14922c07a0e85f0dc15f98f172a89246fed4a9f0e3"),
    "perception/DRUM_UNWRAP.md": (1855, "5ae46997fc6437155a3c4cb13a82a37e4848077f79633eb9de6a8280b572c35f"),
}


def reviewed(name, data):
    return hashlib.sha256(data).hexdigest() == EXPERIMENTS[name]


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
    for name in EXPERIMENTS:
        path = ROOT / name
        if not path.is_file() or path.resolve() != path or not reviewed(name, path.read_bytes()):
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
