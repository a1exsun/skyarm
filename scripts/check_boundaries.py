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
    "runner/test_j02_panel.py": "9a42591ec991b6ab97b177d40137e823274fa708df3c1f5e83ce2787b8da4868",
    "runner/j02_panel.py": "df3a7c75182c843c72703926698608adca104057a2886dc9f4ef62fe68512bd5",
    "cockpit/native/panel/Backdrop.swift": "f210466d25243840c0c1342442ab9fee3ec31196cc0f9c6cf5ddb0af3c1e9d31",
    "cockpit/native/panel/HostPanel.swift": "0a4d547f2e2c8c0783cb2258afcaaa06ab2f7a5dbf7f1851783f0541e8739f39",
    "runner/test_j02_compact.py": "a7bba7bbf49d19f128cb6043d5a0a503f4fe81ccd12e42e47e0214c9b40c3835",
    "runner/j02_compact.py": "9585d285ba1c3401f1a4b1ec8e41340709773f0331d9dca28751717b158e388a",
    "cockpit/native/compact/Backdrop.swift": "25ec6b520340550bac3b94cbbd9451760d3ef35c81ceac777de6796d082352b7",
    "cockpit/native/compact/HostCompact.swift": "63728d6ad849253b4ef39ebaf2ba3186c400d4ec15aee32396cb236e447f1a00",
    "runner/test_j02_preview.py": "b408a5e17ef1d763a7580698bef75d67ef2851e7c905d86ddd08891710196179",
    "runner/j02_preview.py": "4aaac3e44f56df5cc0585b4bd02a8a6a82b75811fd021bdb2f8a2a566bc18a70",
    "sim/panel_views.py": "8a5ede6a9523c6f71e2a23bf131eba1a300966ead9eaf1bdebdc0dea3bdf5e7d",
    "runner/studio.html": "dfa8a60ca8500a90a0719c6dcfdcec2fd1caf3690d4e863b177fb809074da7e5",
    "runner/studio.js": "bad54fcabf2f47bb79cbe1ce5f201bc9295a7233ef09fc5e6de7718ef7ef8b96",
    "runner/studio.css": "cdab353b1428808eac10c5a0e20e9d6dec6ce69d220aaeabaef50d1956db2cf6",
    "sim/mix_flow.py": "0dafe3ae936474fcade48d02977f7db65d3252adc070252f0a686097b59dec4c",
    "sim/test_mix_flow.py": "1eac40f607ad1e6a221c0cffa97a290367f5b621cff17a23234cb441bfc97917",
    "sim/mix_trial.py": "aca20d66a8d451bb73c013a3de798a48300a275fdf447c7e2892401cdae64557",
    "sim/mix_views.py": "81e2787e47bdb031269b7230a4edea39134a8582012e748007dd10962241e680",
    "runner/j02_preview.html": "ab191e50844760e9dee163c8c33f51701ede804c8fc2bba11224c55f5cb18567",
    "perception/flag_scores.json": "40208f728bfb145be4240112807e1d13750c1e695633a66dae06eb68e52317bf",
    "sim/test_feed_shuttle.py": "0390acc02fba6f9a66258892011eafcbf54276ecbbb3cd011c431a26ab77247b",
    "sim/feed_shuttle.py": "a0fa9c096f0597de8283a163ce59b688bad8160d7e2af2f8ff2207718a94a339",
    "cockpit/test_j02_policy.py": "287da1c1d6edd7740ae376b2a381510a24f8eef87d4b28728556b40def3b30e5",
    "cockpit/j02_policy.py": "ee525bd61e6c6b29233325213f63e27e9fcfddca396e53544a7ca2b6b0c6858e",
    "telemetry/test_three_pipe.py": "d43025dc665cd34d66dab7b7bd1754d0f8984a6b72bd43d51fcfd0e7f06efeda",
    "telemetry/three_child.py": "a138948e90016754511c3c85217a63bea17fd743f456a3336c1c29d89d8e5ff5",
    "telemetry/three_pipe.py": "2a802d778a07f64e74599568b2b8fd8a2475c4cd38059be6a0629d50bc9c8153",
    "runner/test_j02_receive.py": "c7dcc885ee04fa53f722a775d5a199254bab073737e63a07197021d51690bd9d",
    "runner/j02_receive.py": "0d39f1c0b62cf94cadcf553602505d0d0e498833ff3104da361888bba630d3b9",
    "sim/test_nero_soft_grip_capsule.py": "a55789f43adca3b04c45bbde21558f5738252604801b31c2902a24936591c968",
    "sim/nero_soft_grip_capsule.py": "b3f6a2c325960c64130c875f19993bace1cb582c13099e2fde9e43d7ab3126b0",
    "sim/nero_round_parallel_audit.py": "0796d67aa501c4f7b10b88d6d3804884643932ec57d7db4a3c6f52d55e5bbba3",
    "sim/nero_round_parallel_trial.py": "56b5f07861590b5116180d08e1867339484de31296a9b319be041e0629baef2c",
    "sim/test_nero_round_parallel.py": "89363f82047be52239d3d80474b04d925dceb6ba35668560a9451dfd15903255",
    "sim/nero_round_parallel.py": "0b2028163861efb71a5a1eebb3bb4cd89302ce38fe8df08a55e245b83edc07af",
    "perception/test_flag_trial.py": "45680e80e2a419d9cb47a55cc8034f93e6e819f2a940be4198f0602b11fe8258",
    "perception/flag_score.py": "e0f6061b95d9d2f58ec4bbb5abf7e8ec308f512bfaa228cbe5e1962dc7513660",
    "perception/flag_capture.py": "bb1359e7a913e75ac143fff1e0aa314630431a535d7c47f18a94de62d6996f2c",
    "validation/nero/offset_drum.json": "ceac09c8fdb46536b08aa01a6a2b652041d9719ec21beea7352bd8c0c34c4f70",
    "runner/test_j02_bound.py": "7c7ba3fcf2465ac7ddb0b9a28aafa8f401a00c7a2f787a047751c5637c93a591",
    "runner/j02_bound.py": "d09a44fee1019682932c1cc6eaede759ae462b6e27d50e6568ea1ec548224ba1",
    "sim/test_nero_soft_grip_branch.py": "ac4163efb0779449230a2fff18d83ff8c69d84d986a893de8aa37ca7fbe5a0f3",
    "sim/nero_soft_grip_branch.py": "c148bddfc79b569691e960011852ac760e5ac06d760a3f65c412fbcbd0b26758",
    "sim/nero_round_drift.py": "61db6631e7f7986df83691ed7d85f4476d2bf20f46da483ce602c74dae1f5dc9",
    "sim/test_nero_round_yaw.py": "de804972e8d1aa1f5a6893099dc47f7da95180bde6a0333c6944bd5845b9525d",
    "sim/nero_round_yaw.py": "343999349e23dafc1a3f80beb1e8c8317eae33356c84f3b2e95a8594114259fa",
    "telemetry/test_three_witness.py": "17911ca6e43a98ccc512ee212dddf6a71a7c4d47f1828c36d1c0939e37ac43c6",
    "telemetry/three_witness.py": "d48ed92f5d5250ac7d3e9881439aa9518c9f340000ca1b85a32430baaaedf096",
    "sim/test_feed_parallax_score.py": "bc4a12e90849390b832e7451fdf798583a81d18968db4dff0ff0d409af8abd06",
    "sim/feed_parallax_score.py": "9b19638963f9591cb487a8af23a2adbd71f59a66104fae132315a1cfd67ae112",
    "sim/feed_parallax_trial.py": "b856696fc47d152054c1def31d91eead81ce6a657ff40480211ad8958c4844f0",
    "sim/test_nero_handover_h08_run.py": "8304e431867a04e57f3a259c5e766a2532453eedc228936f9340cdb584c802a7",
    "sim/nero_handover_h08_run.py": "03487deb39066ed76932687b40390b313fc1fa1a51d044c9ecf25e8965f315b8",
    "sim/test_nero_soft_grip_impulse.py": "4c54a4a92a83315c6309333bd854a9eab812cc98f15c025a87a34776b6c2724e",
    "sim/nero_soft_grip_impulse.py": "60ef0ae52aab3d3c984837df49a38fcc12847b1644e4b7d9e66459d6b1423bfc",
    "perception/test_outline_trial.py": "ee0389b55d6a62cbae73a0210cfbad3a55ece3430aa8adcb8a64c1bf6e211234",
    "perception/outline_score.py": "fc01360e25be7496585a721750eeff3bcd472491ecf7af008d96e50e84cf0fae",
    "perception/outline_read.py": "96a0e598da8b14821d3a730eb4fe13d72f869b920c78e45f89432b5cf2b73d5d",
    "perception/outline_capture.py": "88f8e0e1191a2c79d4be03f573b9aa445010b868d943850e0753c7d0c9c638cf",
    "validation/nero/holds.json": "dc43726bfc6b9ebbd222d3d76adacb869dda91983dec76961f503f2e154237d4",
    "sim/test_nero_handover_h08.py": "6ba40b8ea1f66afc769e6ea1c1a8ddf4422e92c7ae839b0f884c38daff488c18",
    "sim/nero_handover_h08.py": "bded8f79b82ab0ca62f6ad7093ff96f2be20be9066c472280fb688ed8b768d3a",
    "sim/test_feed_parallax.py": "70c7b664d2df38a6d6d79c540e363b3ded264abff3bbc14cf98935df7e62f8a0",
    "sim/feed_parallax.py": "4aa250609a614fbc95951db9321ec1c3ff33a658712347b1eee74d6bae34d230",
    "telemetry/test_three_binding.py": "31496b9281d7e8d13f33a08d9ed9eb60e166376eeb39ea4eb26f72e6e6898bc5",
    "telemetry/three_binding.py": "517be037e7cfac51f354d4adcf8c599a4513f59c25494d090e491ccb4fbc66b3",
    "sim/test_nero_soft_grip_roll.py": "1e3817d7d610d2f09786bee1120095d8f8d1f7cadcb06cf0320cd63767667e68",
    "sim/nero_soft_grip_roll.py": "d5a2b75ba46bf63b325bb90a0bdb10da22a292e7b67794843b76dca1242408db",
    "perception/test_paper_outline.py": "2e6b99046df2611e92ac5058ddb28ac67938e5e5fce65b763c197cae0af51334",
    "perception/paper_outline.py": "d5b1fa742c95a929f9decc413e21f1f872340b549c548c68f34826447a64a5fb",
    "perception/paper_offset.py": "f76d603de456fff31143e7b9ac5c126c9c53ab6906531996c98971cbf6f94203",
    "sim/nero_round_audit.py": "0f01685d3ddd90ac9e6978cd56928dd7bcd52c24727116420686e5fac5246ea8",
    "sim/test_nero_round_motion.py": "0839e6fb2f09df59bd6e68089cb1b8a30c71bfece5e37e6f06cd3fab5f4a3e27",
    "sim/nero_round_trial.py": "4b0c89836bde4312d7260b02b9a3efbf7c6db6e1997078d460dbf96a2933020c",
    "sim/nero_round_motion.py": "c1c0ebefd6f5b0e8d1eaf9b4454ba601a616c9b6c1ab68ba9449b66e37d5dd08",
    "cockpit/test_j02_compact.mjs": "3e52137645ef75b69730d65c748d0ef5b3ae8ca5835d8f3c8db3a8a69020e1ab",
    "cockpit/j02_compact.css": "0c253fc75b1a991c74925d9f34b00e3bb6009e7821e5e3d79bde8ba24e6ccdf2",
    "runner/test_j02_layout.py": "b150ed316bdbad6aeaec41f130e7dc4eb03ed721d14989940b1a2e18e7f8c14b",
    "runner/j02_layout.py": "0521c97bff98a7efbd01f8041632c0ae102f01823b05034e4aaa51a04cc3b90e",
    "sim/test_feed_slope_score.py": "be42c00830a41069171a553efb5da92e0f3adbe4e8ee43c01fd7519d2a250acc",
    "sim/feed_slope_score.py": "80ac6a02f422c8419ef250eefacf5ab81d23d9517f790bb5c0b609131c647a9d",
    "sim/feed_slope_trial.py": "88194ea24b306d011ed63beeee11eed18d72ba511264c8a97fe6e736fc71a85a",
    "sim/test_feed_slope.py": "f0f89cdfd6596e2e5974a55f28e18f3a2879272adc0db692eabbb80e8cdc56fb",
    "sim/feed_slope.py": "d182a806f5e95d9b6064b2e64928672d79d8d901b03ee3fe801f8f01bda9c653",
    "telemetry/test_three_replay.py": "5ecb47f7c5c114f86bcc48e6afa97bf2cf8ed3096493e594b1caa08a8cfb6c50",
    "telemetry/three_replay.py": "84756d19d4963a722f7e7360cda99a0454f9c92b11a25eb744f5efcdc24e49ba",
    "perception/test_paper_mount.py": "8d89debeccbb7bcf111f9372803a63d048dec3c45920583f18fcb74c5676173d",
    "perception/paper_recheck.py": "237a375601fbd46576875d63cc346407a24e6a57e3b39a00d3d646ed0c4708d6",
    "perception/paper_mount.py": "bd7868f91e6672ece57d451fb682a94f8ad542870a0b8cd9eb59eec7f502d042",
    "sim/test_nero_handover_h07_run.py": "336f4118c240e1e1b509b7b97af4bf662db4810ef7bb161b58323ce4c05c7ad1",
    "sim/nero_handover_h07_run.py": "0665415e42fcc0394b74f0d1a46f39c3b75214ace9f7d27ada23327e87a8921b",
    "sim/test_nero_round.py": "fa85f42679b5d73dabf4c7ee2853c95a58a9fd67d83ecf322c2ae6f28f2add4b",
    "sim/nero_round.py": "71afecfc73b6ef7d5aa38ca8bf17b03eecbb66df58a67a0b9f5775e14cce6e46",
    "perception/test_paper_coverage.py": "92fbb8d959b3731540f28eb970ec07442bede4fa3805bed011b25655b7c6d12d",
    "perception/paper_coverage.py": "59e6cbe8f7d6e8106231fd770abaeb6570fed67435d5616d33381c17f5fa69b5",
    "sim/test_nero_handover_h07.py": "693dc917365d1d64944ef54534a95a91bbd19e17d840cb3cd914ae2a383c1a69",
    "sim/nero_handover_h07.py": "3df9336bb8b7220677f1ccfc0a1e4f9fb91dce26093eafe532954d2b62026245",
    "sim/test_nero_soft_grip_beads.py": "2e408ce581fafd369103fcdc5e9322349c84d40db9606eb4ea6b8fbc3d128b14",
    "sim/nero_soft_grip_beads.py": "0c8e15ac443c761dd9471d44fc55a04edac7ec99000f7add4b50c65d2c3fc4dd",
    "sim/feed_brake_score.py": "627237b7f988556ffe645b676937be19163db72f86c9599a7a114c8bb4b653f6",
    "sim/feed_brake_trial.py": "cbbafe0cb7c65f3e95da867ed44f5de689e4772c1efbacbfcab7e91512c62dc6",
    "sim/test_feed_brake.py": "095eeae3abd766dd201cf8eb972fd6ae963d785756cba80f3cdedde42f8a4f20",
    "sim/feed_brake.py": "aecfafdcbfb053835d9fa22d93f04fdb78299a88156acd3115f224a447a2a0a0",
    "runner/test_j02_supervisor.py": "8b8c9dc03b6e9e004bf21af37df76007b3b093a689e14aef80bb8dbfced1513b",
    "runner/j02_cell.py": "b61715240214f3ea6162034397b0b665a55d378c9f1c28690cea87c2035f7a85",
    "runner/j02_supervisor.py": "9543a42670a4562975e7103175145dead5ce343f7d14fec87b6cbc43558ef8e0",
    "cockpit/native/j02/Backdrop.swift": "b50e292b4de83cb85daf9870da416db1d5f02731a67b566e17fab78b033441cf",
    "cockpit/native/j02/Checks.swift": "bc01de6836033a5c0cad2cc28aadc8324a9314e0b044946a02fc9b81d924c3d2",
    "cockpit/native/j02/Audit.swift": "a8ad06f623160b6594c58683815e2795fe35d068e586e2a05999ccbb50da2ac2",
    "perception/test_paper_read.py": "de73f760a2ef0572130f2d8c656cbbd7fb1dc11b246947192e1d989dd8947ed0",
    "perception/paper_score.py": "212c1cbd2120c25ab29994af2f0cce4c882faaccf1c74239bce8a352a6fa03bc",
    "perception/paper_read.py": "5090733f0b54cfffead42525d7baa9b1b204460fc49a8d4f323cee0d88e9c3ae",
    "perception/paper_capture.py": "791370fe0cafa9a4553b41005c8cb7415ba7e0debadc8342d35889d905207f1e",
    "evaluation/test_nero_custody.py": "35bc2d3e47e45c6a1a27992ac2f2dcbb1ce756de8c5c83483ebe355d135f8ecc",
    "evaluation/nero_custody.py": "5ab968e66c2d26ec1c3e2f13805ae4629e94c739899ce93ba90fa612c4baa49e",
    "render/j02_film.py": "0c2f75a1bb0aea7606739efef37939d67243e601aeb3c18b7a27fb23c03d66c2",
    "sim/test_nero_handover_h06_run.py": "44253928211998a52485ffeb7c1ba3b33392d67421796a8cfbee7df4237d54e7",
    "sim/nero_handover_h06_run.py": "5bd2f9047ff35d99e88fc805857ca73e10ed3b7728f541056da2dffe2e3b5aff",
    "perception/test_private_fixture.py": "df5afe5a50c81d5717e6326bcf1bb7074564ff4c5d8f263f011e79ab5e9bb3c1",
    "perception/private_fixture.py": "a776d52a47d9a230679a7dab8b61bd5d63383890dfecda09e8f4731074e04d2d",
    "sim/test_nero_handover_h06.py": "e40749648b9e8e9e8bb2e71b4f398e89a16390b5f9e599b6ee7fe6e5ecfc00a2",
    "sim/nero_handover_h06_trial.py": "872c0005d803856e6fb98cf0d49884561cf6e4504f4342d5f9d2c15b2d1391e5",
    "sim/nero_handover_h06.py": "1067f9e1cf55584b5e12c021d281fe59945217c3ccae44f599f80ee9472ec970",
    "sim/test_feed_isolated.py": "cd58e79dd9d60efe3232d1894dcc4410380e6479cfeee5509aab1163afb93079",
    "sim/feed_isolated_score.py": "af8691aeb543d58a1303b30c37df9566bfe493e982612255d2fca83e0d2a06b8",
    "sim/feed_isolated_trial.py": "72b04e5c56411f505891912c07a2fb3120c449f081a919e35fd21974cf5a89fa",
    "evaluation/test_nero_three.py": "96442f6d24d27cfbb9dcb99360cd6bfdf451120d99a27484aee6b516bea512d2",
    "evaluation/nero_three.py": "98da222253a4e275f96127afc43b4e2bd3c120ac894b2e276117ed002197f13e",
    "sim/test_nero_soft_grip_hinge.py": "e90496684e7570221086036ddc057b4d0741856bf73e152d42ea0a63ae949703",
    "sim/nero_soft_grip_hinge.py": "495972cac9388b03a31f8cbfa5747ca0b12f7b44dabf16dc6a60184ce057de9b",
    "sim/test_nero_wait_more.py": "13a1d8593ea6d654417315513429b24845275efa5a2242b96cdd4683e2edf846",
    "sim/nero_wait_more.py": "138bd134ea4ee842aec78032446f823bf5e4e08418ca21d16c5a2f25904dcc7c",
    "sim/test_feed_strip.py": "2bc4fc9e6e41ee97e0306d1236073dd4cdcd353078f44953b3a509402734d327",
    "sim/feed_strip_score.py": "7d15da5a4b29f49b32931cd8975cf40633a9ac65d28554b5422a571669f3d6b7",
    "sim/feed_strip_run.py": "3a90f60bea49951f8eee2a79dfbaba07346d3e52b01dccf715acb4e3b90b0038",
    "sim/feed_strip_trial.py": "98a257109c349f11cb1a228fb3f279275a95983d02ad6f77dd6286a3c08df19e",
    "sim/feed_strip.py": "9e0f20746a50bd6e23aa1888d5ae192d4cb9de074c4c66a755a1a6abc380783a",
    "runner/test_nero_v4_observe.py": "5a6fae5745f997e749bfe6c24a401fa20d92ca6c0c1f74e3b64604b6626aa0f9",
    "runner/nero_v4_cell.py": "bc6c109d2411b2701937a6c9c857e1bf3e52adda06f20bd51aaeb995c7817cee",
    "runner/nero_v4_observe.py": "ba2d2c15e3d84b3c9a13c32117d1c63db4f0a08acb681427280e2464340b2f3f",
    "sim/nero_handover_h05_trial.py": "735642b8d5f9c0497af735b30ec74e552af25f4dab2d0520a54bb39a4fdf86a5",
    "sim/test_nero_wait.py": "1f227b962fd4bc04f0b87a85841107b01f90a86ffaf3cdf75083a08db996e510",
    "sim/nero_wait.py": "ddacf89c24ec58db2bd8e4e3b6cfc9bc35473aec8e8b47ed8118ef3c80e398ee",
    "sim/test_nero_handover_h05.py": "65bc9547f6dfafb9766b493018562941ac5aca992453554946ea36b5f51ea9b5",
    "sim/nero_handover_h05.py": "86caff13491b05c39cd679e4423b1487f8c077c3bb610503b64d6274d92b6d02",
    "runner/test_nero_v4.py": "771958757a268ddd1b5c97c67cbd78476eec7399183311b3aa78debe568fbaf5",
    "runner/nero_v4.py": "f79a31ec92966a29ffc1e5bb1cdf6d2df09774e5015a3200aaee4ee801c2324b",
    "cockpit/native/v4/HostV4.swift": "fa043a0f83128717a452e145a49ed9877b72c1888254c493bafb580c5e7b9f9c",
    "cockpit/native/v4/Backdrop.swift": "a38e9cb897d7578e5d79d92d1d56cf5ddfa48f51728a0fea716f6403fda71c05",
    "runner/test_j02_station.py": "e86a7553f5f386ef76f402b57bb7273fceb6def2cf07bc52bdd48f2a2fb4add9",
    "runner/j02_station.py": "047f04694562f15d8f560a3b9e15cda4561bdd8c8f824022ba789a8794eed939",
    "sim/test_nero_operator.py": "1bf4b58ce972a683171b7818caeab196df262df9873f89af20404081ba391570",
    "sim/nero_operator.py": "84a470e428a5b14c7a1f90369b5a4163723b4b2dbe023be357e372dc09004697",
    "cockpit/test_j02_gateway.py": "f9a3ac17191f30a2d09d6b736466765afde69852a1d56ffe391906cfb692379a",
    "cockpit/j02_gateway.py": "b54fa5182fe586fbc31caa6076c40f93d360c5dee425a22cb2f2ca9e2348c348",
    "sim/feed_pair_score.py": "7ce1fc074eb21f59c1dd0a42969e964264beec3145035e6487db3ca78a096fa8",
    "sim/feed_pair_trial.py": "8687d6655cffac69719a2d084e5ef01ed2f0242c3cd6435f9cd7d0644222287f",
    "cockpit/test_j02.mjs": "fb4a1af3c709e97676e06d1f5c685dec052558c106d4df05a4e858d3a4c5145c",
    "cockpit/j02.js": "7c496a01f2c8997df0c39e057d64d955a92d845cc9241d31f02df3557993588c",
    "cockpit/j02.html": "b1716b6ffded6f4d8e0e0be912274895d6292117cfa96f6343f3b383d3bebdc1",
    "sim/test_feed_pair.py": "c525f2f04da149d14ae3ca5a9e180dcbfd80ed06298a248eb86c86cf24d41c13",
    "sim/feed_pair.py": "5e61f89a380f40d6071d49418f205bfea91d25e428fddb5a3c731329b9cc7ce2",
    "sim/test_nero_handover_h04.py": "0f5c83c3418e9246485fe8daba5176911dc700b5ed993401dfe5925e9c87cf57",
    "sim/nero_handover_h04.py": "222ee9ef890436682d256683f1e625dcc1977ce09091346269d3101b040dae4e",
    "evaluation/nero_routes.txt": "94a48df244d9a583f89ebb591eb19089c01b0a897c902d0133b83f11d7041e41",
    "evaluation/nero_routes_v2.txt": "9ee975be8eb96ac90878ee524cec40b5bcd27504f7497945e8d113bff510db5b",
    "evaluation/test_nero_blind.py": "b90d0dc0ac973264bf5b39e574838cd0e486b95a896ae05abc5b17152c8a8e23",
    "evaluation/nero_blind.py": "bbc91999e5238c57b17dca12e7662f83dd9cdf3844b1fe378140b7bae26e407b",
    "cockpit/test_j01_gateway.py": "6039af510fefdaa81b43ca186d2b7c5f56d25d78da21a02455a808f4a127f1b5",
    "cockpit/j01_gateway.py": "defef85bed3c6c67e67c823202d239c8f2c282359457509d2745d8cff5ea7eab",
    "sim/test_nero_handover_analysis.py": "bed6c516918eae784d842dd1dbddee91bf33af4ca3b3f4188637ff66164d1aaa",
    "sim/nero_handover_analysis.py": "17c298368e1cab8f79b91708238618fd70eb4c4220a7113291c8929c1d465020",
    "sim/test_nero_soft_grip_static.py": "60ba0cf5c14cab7c58aa1a2e5badf86a017dc622655df9f6afddde670f454938",
    "sim/nero_soft_grip_static.py": "bea36b29fdc88ad814a70ebb832df1ff8a75bca738b0abd9d939e9be8df056a9",
    "sim/test_nero_soft_grip_faces.py": "dff007f87959bf90072695069916b927fa7ef54619f851ab18b79f168adb16bd",
    "sim/nero_soft_grip_faces.py": "46295f4552cc35160e915a9fba5e90c1265d8ad6e043e5c4eff1899c64151f7f",
    "sim/test_feed_dock.py": "1b0718253a83e76d5d534aaa27b7e155de8b1c5747fd109866ae8e9e71a16a83",
    "sim/feed_dock_score.py": "2fd531fddf93cb5b0d78614befd7221daed4c7ccd807edc1fb19d3b5b98b2502",
    "sim/feed_dock_trial.py": "a648de188c250d038235685c2afadb50439bc720ea06dfe703ad4b309775c17e",
    "sim/feed_dock.py": "baeb4947ceb84267233c1cd8fb1d6ab8b7abe859da3823e3db46c5634cf67a65",
    "sim/test_nero_printed.py": "932f549bda508c1d72935e00890be2f10421f86845cf4f50a241ce97389d6657",
    "sim/nero_printed_trial.py": "a3c1a5c4684afb039fea86e19ee454e1c82566c387239a82e920ab0dee71363b",
    "sim/nero_printed_score.py": "647efa8e08fc1ea9a8dfa1a381680bf73284d8106ec586421e047f47e870c254",
    "sim/nero_printed.py": "9860eade7401096f59f981a178eccefdab5d80529e7788bb1aa655c8cf6c1abe",
    "sim/test_feed_tail.py": "e80d2c140c3c8dc8c8e7faa4dc86b8df93cc99ca5527853fb98e7bb5077b128c",
    "sim/feed_tail.py": "40a27b21453006e7af8768732df8727e63dd0ceb513b930fc6d8373fbf3c15ac",
    "cockpit/test_j01.mjs": "be64dc51d2115542336a8b8f1653db708497605a38d254bc13f781c1d024fbd4",
    "cockpit/j01.js": "6e36ffd4b10be4afe9b18da93301c0c848ffb66d6505744d3f81ff990861f653",
    "cockpit/j01.html": "4d4d27d85c7ea854407fb83551c12d6e641a66be80de6e6a6b68e70aa4463cef",
    "cockpit/j01.css": "da998af7fc5f407afcf62860857057b4b298b7ba780871d42b9c6ade1c5748fb",
    "sim/nero_integrated_score.py": "4d060e3d5aaa963ac4c5ceab3e8e2665235103aee851cbfcb0feac1ca59aae65",
    "sim/test_nero_soft_grip_native.py": "a1d8d3aa302df102682236e7640a46c3c42f44675e26fdedb5aa03a882aa4000",
    "sim/nero_soft_grip_native.py": "2c1ea160a3b560c34e137e40ae2a98274a00477461d2ff034ca53b3ec975dd38",
    "sim/test_nero_integrated.py": "f048b8189411cac4ccdfe02541fe193645696c9c8e5e0549ede50c25f2a2b19e",
    "sim/nero_integrated_trial.py": "e49454c0135314b461fed43cffc17aeb5595b7386d563386e37bb066bc137e5d",
    "sim/nero_integrated.py": "547241669943de2ed146244be530d2f08af62fa6365226791a2c456d66cfa4c2",
    "sim/test_nero_soft_grip_probe.py": "690762dae01a59c16ac7ec049456b2824987474d6307ee7e3faa4fa176ae86ad",
    "sim/nero_soft_grip_probe.py": "7163a080a940312d426ab70945ac1e0ef2c41b923b82816ac204cbb809ae6891",
    "perception/f01_score.py": "d266b7d0df4768e187d697acacd29dacc4313ae36459c21024ed57a3dd943d4d",
    "perception/f01_capture.py": "19c93935437be6699a935625c661f80e93602886597f4f291665fb13a6fcf31a",
    "perception/test_feed_read.py": "c5e3d9c7f3aa7c7289f6d675f4fcaa12eb51ebd8e25550c286bb55d27cc04ba8",
    "perception/feed_read.py": "78f4431bd6f9874366085e64d25185939d381ac735ab9f0a759e500ead8759a6",
    "runner/test_nero_foreground.py": "4f5ff6ca56a9d5cfebfe94b9393e179081f16dc46575423053ee4266fb8740ab",
    "runner/nero_foreground.py": "ca605f750bd8be0adf207dc8bf498af70749afa8d3aad98979192d9ac8a47d74",
    "cockpit/native/Backdrop.swift": "226e667bb03dd02d315918e24d0020f9317fd04e3d5c9e69a1ba71002936c7fe",
    "validation/test_soft.py": "24a78b83eaf5d3c9e06d36893ea3d7018da673f6510f0453d9c85f8b9f942cf9",
    "validation/soft.py": "16ae3a25868d75a0161606c34858c9ee706d616f3343a4c8e63bebfdd0556477",
    "telemetry/test_handover_replay.py": "5aa5d6b1404ecf564e7dc714f870be1ca1a5b6f5ed2ecf5af4737955a9122a2e",
    "telemetry/handover_replay.py": "21a40f6a40b9b2a83143877ee6b09b2caa0152f6b0cbf53c224be59511d90717",
    "runner/test_nero_supervisor.py": "308a38f3db6dd5d5f3829d3831c753afa642e92721141da9b83bd2ab8cd9eb4f",
    "runner/nero_supervisor.py": "56223a07ce42df55076993b6db6739d22d5a2573ab1bac77f7ba3bac9583b3c0",
    "runner/nero_session.py": "c4ba73b30ae969648502d6c8d02d28187c84889fa58ee25e324eb11fe4eb2e87",
    "sim/test_nero_index.py": "d10bf9afc508e7bc4f1a1bef8d27af42bf6c9918427e39f15653673c3420c753",
    "sim/nero_index.py": "5ea05bb404d57bddfd01d6a03e770b3589717f5e0b72956a39c9b1cec9586d30",
    "perception/h03_score.py": "fe9854ee57fe85d4aae202a0fcafd30e25e0654fbfb7eafd19c7ed01a208b6c6",
    "perception/h03_predict.py": "5f974df6cae22421ceda87353d62ae6ea7daec9fd1cfc77d26254fdf53d0e7c8",
    "perception/h03_capture.py": "c555bd753f004e09d90ef8154988ef5a47bc20aacf4dda6a66b561a31dade252",
    "perception/test_top_read.py": "bb16c9e17a934fa8dc768abcb22d257c4d113ad20865c602629aa493a53aad99",
    "perception/top_read.py": "201929a3e4112490fa8b6d076b50adfe86920fbeadffdb1b0569a0f8169f36aa",
    "sim/test_feed_transfer.py": "34a20f36a83beaf636460d3d4851b4e097328a231e75820294e512e19e925199",
    "sim/feed_transfer_score.py": "f98ebb84a09e2264d15dcff5bb327d60de8ff215efc2557523f86387a5248b06",
    "sim/feed_transfer_trial.py": "628c62a93625bb97f7a05ea33bdb73ce1592b9e786d2083b9d0663eaca4db09f",
    "sim/feed_transfer.py": "01342386617f68af748d55232644bb387c193e1601af291f3f5364ae092435da",
    "sim/test_nero_soft_grip_trial.py": "d2ecee373bf15c3fcb4ca16dc8831dd59aab049c081d03a7e2a36e87a577a902",
    "sim/nero_soft_grip_score.py": "f774a928585905f65bc5aece8c54cd4ff116d481b92a39acfe9d0800c6beea36",
    "sim/nero_soft_grip_trial.py": "637c2305291d2ed485093223b5991a659b12356602ad8dc47a6ba39ebb794988",
    "telemetry/test_transfer_replay.py": "8f9f507586eeadcba45b7fe41b922ec5acf899c8d7144a8b41c19b3760e3e9a4",
    "telemetry/transfer_replay.py": "6ae0c9e2d0a3018b6fb6db15698965213c1adae16eed7c2a4ef6550bb072706d",
    "sim/test_nero_handover_trial.py": "1fecd1346b65c5fe325f2491b5276be012d5310eb0bab4d7fc9051aee9f6e997",
    "sim/nero_handover_trial.py": "428b36a99a146bdd59efba43a6ab626d351b3a1c0cc536296c8e5acbd8a012e4",
    "sim/test_nero_soft_grip.py": "0bc51cca4598dc03f768d6e375dd87fa42bf8029fa873c23346e04ef740bcf50",
    "sim/nero_soft_grip.py": "10c0983decc5aa1b80d5ccec90b02fc6c7ec74bcce59d3557daa481f3253f0ac",
    "runner/test_nero_interactive.py": "855e9a79087344129f1ccb92626678eaae6174c6d74e1ef29c4c3cad94efe14b",
    "runner/nero_interactive.py": "186c8bdea08b26e4e76cbeb287b88f72b8b41e4583f6030a7e7035f73ab6e64a",
    "sim/test_nero_transfer.py": "5ee4d22c7f6503a6bc9a94cf5def8e040a20f266fddf2cccd58b0449c6312646",
    "sim/nero_transfer.py": "54d8f55c00475bd95965c1bc31429046898c65e0174a6af032ce277cc27cec4e",
    "telemetry/test_realtime_replay.py": "a136aeeca699953d927ef1857a14fc31d284ffbf30c09622220369b0d3eff0f6",
    "telemetry/realtime_replay.py": "8c18edaccdfda4939653a49e3c78624dfdac3f7c4f9f69f5825e2e976d093615",
    "sim/feed_rail_score.py": "0b93d9b760782e559148851c55aeefb815fee4a4dfd7694de0b5e1416bc70f42",
    "sim/test_nero_handover.py": "0045e13dee47a7028b20ee1538db0c4135941dd79591d798cbabb4da335d73e1",
    "sim/nero_handover.py": "f6c0632ecd22aff56883560e5c4edec746e32f1bbc10fe483786d5054c3a6c53",
    "sim/test_feed_rail.py": "e72bcccb3704141ebff7272a51f5232d7673ce8bda152e2b856c431e5a037f9f",
    "sim/feed_rail.py": "c19adacaa32f38a98116edb331caca4ad2494ae8972f63e8799b12c2b5ad80c2",
    "sim/nero_pick_p03.py": "7d4832762d883440f9ccc229157e455c9e7b8a445d92655491d56c3eac896ae1",
    "sim/test_nero_pick_layers.py": "b153dbaeba7d7c8afd63ef5c7db64c4b6ec0828ba7a45dfbfeef33a57f9613cd",
    "sim/nero_pick_layers.py": "5977803ffb661d16850a018222ae86ecb83b47f5e696cddaa1621663d69b05c4",
    "sim/mixed_feed.py": "5ab1b0e12c8dd7414427a2046d1c409c0d65f72ace4c56a463f979a366337947",
    "sim/feed_drum_score.py": "f597d995f25aa33f7faf74f45b06350877ad88898f1813ad65161d3ac4623864",
    "perception/under_rectify_score.py": "963d48bcb13f2918d840fc0f85d9fd9cc6986bef78c16a829c472b60afce3ac9",
    "perception/test_under_rectify.py": "c0251149cb638083b2c04b0b14cf91b8d89b6295caf60994b5897777c7f58747",
    "perception/under_rectify.py": "8f2a96e04903583bd2cb7401470c7009babaf071faa1d746a4150920966ad1e5",
    "sim/test_feed_drum.py": "254bf566392a14f24797a7a12e7db95ca4770af889cc90c20a4a40f31b398448",
    "sim/feed_drum.py": "3ee8b100f6279bf4a2cc92e881106cb11ba5cec518009960e29b88aa5930d0cd",
    "telemetry/test_pick_replay.py": "6f5a79bc97588d23b7c7eb52870b42c16872e89a33552bfb578670a3461c5fc1",
    "telemetry/pick_replay.py": "5c3be732e0af7acab3436622891d97b6c1f9fcafecaedc8f97a4c3fd00a38c38",
    "cockpit/native/Offscreen.swift": "3993c40bcba94f6efaee23ec1b19baf01e7b944d20f20173723bce23f197877d",
    "perception/under_score.py": "189c0b8f27590db1d3e9a6e8c00d44cf2b250dc30ef1670d6879e17bbe6f892a",
    "perception/under_scan.py": "ecca76ee7c2bfdc553e847eefc9b736b3629f1374022310266ebf9e3e4632227",
    "perception/under_capture.py": "d7115794dd7fabaa7f142623d08a9f6be970b3c2f555209f0829cd5568ed77de",
    "perception/test_under_optics.py": "7ea4c85137cd5ca0bc519ab29726daa4ad382599fd38544e30def666897b6e62",
    "perception/under_optics.py": "c758cc23523a7a3297191f5914e758d61d70018be63787652fd25db787adb6e8",
    "cockpit/test_nero_live.py": "ecd70b515193804fb4ead0c3b8c05aa6d8713a64d11a9f1ffe2201a6809e965f",
    "cockpit/nero_live.py": "423b7336f117552052a7d710f9bee40092b2b468fc87e9d5f419277d2257d648",
    "runner/test_nero_station.py": "7b12ac845deb883bc36b42e313bfab613eea004790e39919e287c5dc3d0bc88f",
    "runner/nero_client.py": "9d69eeec2d3f2166f4cfb5545a71d35fe1421fc3a6da87d6d72a6408d2c7bc38",
    "runner/nero_station.py": "63b5d447c214a1832cbae73b46fdb237000dfebb0fb928172757795fc7a5a601",
    "validation/test_pick.py": "911b5cac5bf5de1f256216779ff7987966555ab655b16d6ed5780db007fd6516",
    "validation/pick.py": "ef10c496e173887a9361a538d5e44fdeb245c3d8474b434b248d269c53e75875",
    "cockpit/native/Host.swift": "dab49719474e56f4e63a6a96710111066c16adacc9a21f99b0b126bbd13c3248",
    "cockpit/native/Checks.swift": "958bf8f95e80f04b26609f6e3e69a97bdfe92fdd3263b5435374d67072a7b10a",
    "cockpit/native/Audit.swift": "c183be3c11ea62338a06726b3aea25dbbd1ec83146876a0a03049ab48b43e306",
    "perception/prints/3.png": "fcfc7ea8d8fe5cdfbb1614c62bfbf9a3681a7ac6ecb6153530bf97ca2c151d4b",
    "perception/prints/2.png": "0ec2128908f50d979d3455dfdfe2c70c02776c610a24f681d7c471aafd9cb4ba",
    "perception/prints/1.png": "e939ffc5dedbf2f5ab6809b2461a72e663adb6c97f5be182d7ca2814f6ac14c9",
    "perception/prints/0.png": "1f47bc1afd84ea544742d11c9cd3b7334c3d453d793528b7824e908e9b37f6c9",
    "perception/prints/4.png": "f59e7f9a9f3ad0a5accd8b19fbfd4cd020c330dd50e0a19e59f4d2f531166aa8",
    "perception/prints/5.png": "e7b42b7af06d4a86f25d07e112b083a6886b606b99e9448a11f8254d51325364",
    "perception/prints/6.png": "05d2190072a021ac72f5a94ccace54af493d8f72b43502890b796db475079ab2",
    "perception/prints/7.png": "41bf516c42a4c7fd0d3a3e8f90cfb259063993b457cbd5e0a10042d52f8efb97",
    "perception/prints/8.png": "ec525dcf6557d6c362ab07570875ff4ecc1c23eecd36e641b9fd7b4b75c97bdd",
    "perception/prints/9.png": "aa0dd20284b5e56c89797b55cafa2a6348a9e62785c19649059865fe0ad3574e",
    "perception/prints/10.png": "099797cc9310a872c26549b8783f596e582faeaccc21d60ef68bcc40cd5ac73d",
    "perception/prints/11.png": "3824b0f133fd46930c00f9df3cbe2e857c3ad29fea130158e7f5a23830653653",
    "perception/prints/12.png": "3685d337bc987037cae8b63ef891d357d598151accf928168068498134548bd3",
    "perception/prints/13.png": "90108da0c547a1f66b92149993b2897b2c3ffa6ee7cbd9b52ed7cc0985915428",
    "perception/prints/14.png": "e9265692c6177ca5687623eefef77225a877864fde128e67c02695aeebabbebb",
    "perception/prints/15.png": "f6772a186dd5d4ef607349b9bcfbcb1f48608777c10cebf26bc629769cd8e01b",
    "perception/prints/16.png": "ecc06eb9d80ccd8a5f65c22c90aa24ccb9b5c33c8139cab54320116438561904",
    "perception/prints/17.png": "479c69a9ff4b2d8eee8166e8b71ebc4cb08a47143bb7b22ae3f941f1ea98349d",
    "perception/prints/18.png": "bb4b3f5a9f1d1a02cf34479db00a8d5948f5d07f87b6133e31e5acbc7f768c43",
    "perception/prints/19.png": "7008cb2be4a7aea8e14659125c102dcabff5adde58064ec6b2c7bdafabb32e0a",
    "perception/prints/20.png": "a405026c54d253af1421b3b71fef98d0d8333db62b5ce70d250b5f76f0d1a93b",
    "perception/prints/21.png": "a5395617298e65c0608aa53ef9e29ed3deb8099a107d3c9166e7af1f29759282",
    "perception/prints/22.png": "1c8a7891b2eda5b4a867c64ae16c89ed87949fd7f26ab92ad390bd822269f904",
    "perception/prints/23.png": "98ada3a7f1aea00b345cc5198dea2fb146b1f8e000772b1bf02ece49e5a66399",
    "perception/prints/24.png": "4078d648714e9464e05c047a93a370e5100fb51269d20d109d275bde85c6bf9d",
    "perception/prints/25.png": "359f0f1acc1b2b8a597960ac4282047fdb160be21c1a3460dfde7b5d4bcd687c",
    "perception/test_nero_print.py": "4790f3fffc1bb59bd9908eb526d9bcb0155f9a6cfa6e95c4f372580d2bf95369",
    "perception/nero_bottom.py": "66743612958b9abab11fd1728057a7e153ed0d127d3fb8d6067221ddd55fc925",
    "perception/nero_scan_score.py": "b86abdfdbc5e3f2b862b138340e3c995dedfb2fccc8bb59fcad455f1a9960469",
    "perception/nero_scan_capture.py": "023f10d5c589f251789fcc70a4fd50fe0ad77f1eed9d77633c82667dce632c06",
    "perception/nero_scan.py": "c240d5ce2e1cb66096ba572678e278dca7e241ab98d4824eef7e50bff30834ef",
    "perception/nero_print.py": "da40d393f8a302d6374dfa1632d62f1b3be3379bfcf1653f757a6ea819010733",
    "telemetry/test_press_replay.py": "c364f0df0a75f17f9725a3cbe1754b9b4bcd0459991de8ffc6e63ad27c6c7727",
    "telemetry/press_replay.py": "dcc8ad05b9d83ae51ccb043ec5ca9e484aad35d4791eda0f22e62083672a3ff0",
    "sim/test_pb_live.py": "41a44f83bc698a698b91758f1689055b925e967bb109ea90b4f015eef81e2ed6",
    "sim/pb_live.py": "0d0c108b40e991b91969d21ed4193db213965a050b6d98837ef1bae0abe01b4b",
    "sim/test_nero_outfeed.py": "26d86fa2a039e1cf93bfc29e2777cbc53138d20e94c1f5675aa886e628828f34",
    "sim/nero_outfeed.py": "e637c136678b15673cbaee61ee163f9dedf8e7ab8fb96a571f0a240bf2a5cbdf",
    "sim/test_nero_pick.py": "9d27cbcd3d0543deeeb7e78617cf7ab61c8a13236b674f7f64557fe15bae0a56",
    "sim/nero_pick_trial.py": "00b0a614d46fa0e67ca5d4df7628ef113ac18ac70332ba172aee690118bae090",
    "sim/nero_pick.py": "08dc967fe798401ba1c13811efa8d1d1aa9a11d36235c7f2977e3645848c2654",
    "cockpit/test_nero.mjs": "e6c81c57de1c3375a10d95f9805b7bba1ab3a4b9cf8abfefd39df397187ff678",
    "cockpit/test_nero_panel.py": "daeb659f5fdd7f52e62de7d487b18f5208173c7a0b0f907dd0b582f0eb3d7c10",
    "cockpit/nero_panel.py": "25ef7a97ae1e93c407d03b023d65ff809363a23362d060c6f1b6e4047732066e",
    "cockpit/nero.css": "3bdc22cb270c1bb00bcdd13a40d1930476f05f10b37fd07d1edd4c23eabd8bce",
    "cockpit/nero.js": "2454584fe8a4a1c2fb11355939c4037b58b9035dc2824fc732c578a95b4fab39",
    "cockpit/nero.html": "ffe65039d2129ecafc987e917cf1a97791d576b960f7c5b669884f4e35fa1521",
    "perception/arrival_score.py": "087f1d07cc2a3ed54fb76e1cd66b8705106822260ff2a81765ea00bfea6a9dd9",
    "perception/arrival_predict.py": "a07f2d3c14b8ea992dd464b20bcd690434c304934ee5d605370a97c62ec3c1b5",
    "perception/arrival_capture.py": "398b0059de87fed0499b2fc6ec9b28872488075c57b080c98a68c61b29047137",
    "perception/test_belt_select.py": "22b361ba0795eb14a26511ef31fbe8c598896aa540bc8e99d5b42f9798465a21",
    "perception/belt_select.py": "ead1b66cfbc090785e077031bc46619a9a0901a187f1627ea3450c945458e804",
    "sim/nero_press.py": "82ab8aca2d0dee77c9fa4f4e7f8f3a4556b9fc4d0479686600fea97d43d84a2c",
    "validation/test_nero.py": "82eff8085a515a1c9aa9d8357c289e3f7aa86578112678cb18fe9f7390340284",
    "validation/nero.py": "3591ad21aae419d19caa8d888a4c28aa40c65642b063ba026b1e71b2ed0a1af9",
    "sim/test_nero_press.py": "b7354455036f0d79d6dac527a99302b046ef32247a0489681cc3f26b3d84a1ce",
    "render/nero_scene.py": "7a1727f0b991397570fe319a1cc7bd67b3710e0f2c387107c23aa2bc14a2f7fc",
    "render/test_nero_raw.py": "b5e033ebcfddf9f5e2fde7bc740665cd77669768bfa037bec7a86714949c4a3e",
    "render/nero_raw.py": "d67877f3d001bdd8f0ae98f6ca594f4aa26e92ad7619530e8677b41aa83a0529",
    "perception/belt_predict.py": "ddd085a7d96e3b96acd87dfb58f3df02e5bfc0aeaa3281312edc0d62fd454ecc",
    "perception/belt_score.py": "eea3228507e41897ce5f389415cfff9965b6a5033f4c8f7bf53c1c420a08e340",
    "perception/belt_capture.py": "c62cc8d6318d0d81d243cf30d5cbac486d50b0680ebe547b2198966f10ddea51",
    "perception/test_belt_pose.py": "3ed224c769a310587a76f745304e2c0ece96a580fc3437634a95b7f9c4fa22d6",
    "perception/belt_pose.py": "fef6d2a1036f677a429800756a567499e9d46514a048672f9f621bf236fdfb15",
    "telemetry/test_nero_replay.py": "adbd2f09c7c961507a37b558ca823ad7c0ba376bb1041848263402353b9bc45a",
    "telemetry/nero_replay.py": "99b6399e7b1976125204b28d638fc4e105ac6caa5932f1a360ded5bbe0861452",
    "evaluation/test_click_audit.py": "398a03406f99d9070b6731b38f30d6e64026501ab2ccd55291ffc511673d8679",
    "evaluation/click_audit.py": "0887892e9df081b29431aecf5a16b10e5ff050493ea1240b4fe49c6cab1bee9d",
    "sim/feed_trial.py": "1ebf6b76d647bfdc33d59102d4752f09d51365511dbafdc0f17ff231b01e18ce",
    "sim/test_feed_cell.py": "3ba7bc2ca221c96f13e9b28c2bcfc2122f9b1f3e2be926e14f1c67fcc96175a0",
    "sim/test_feed_sense.py": "a2bd21ce5586b85e85576d686524ffe104bc63b3f17fa541aea6e78bb67297f8",
    "sim/feed_cell.py": "79c97207b49f72dc8fcd37ef497ea673f24482d6f756218ec8c4dda9b61d33e5",
    "sim/feed_sense.py": "0c2416a0035c9ec464116e929e5b240a5b9c35741210801a6188c48481cf3c9c",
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
    "perception/PAPER_FLAG_RESULTS.md": (2442, "ac2c820704985bbde72c97fbf7f32fc68d773bfabc1a0f06d04d6ebbe91556f7"),
    "sim/NERO_ROUND_R02_RESULTS.md": (4155, "c2186e92300ca5acc39c5a93a1831ce373e5732c69492ce99cf25a343c39b146"),
    "telemetry/THREE_PIPE.md": (4075, "df9f0388010a3385fbd16b64db150d614312e08c2dd44a2edd116966ae850355"),
    "render/FOLLOW.md": (11161, "4b6081e342f6abf18e054f27db7ee9867b9c52c0d6fc38844ec557865638fe77"),
    "cockpit/J02_POLICY.md": (3664, "1bac8b070c27f27dbd77ddb834870e86b71a3ef15fad19658c03361d67c85ce9"),
    "sim/NERO_HANDOVER_H09.md": (13268, "0dfde0a1348c6b9e8f7c2a930c7fd7f70b18f7de9df08cc04b64f899638075ff"),
    "sim/FEED_SHUTTLE.md": (8206, "502e3e2f5cd7e1bb5227b13ea809eb76a8d432bda56061c0ac2ca8e00dc21fde"),
    "sim/NERO_SOFT_GRIP_CAPSULE.md": (1830, "b2756dfc17b167ce6d794efd5fffd4b3c48690fe80101cbd235e8e8ee269aeda"),
    "sim/NERO_ROUND_R02.md": (1478, "3758e34a65e16bfa4db026c5261dc49bf40681d3c0a6bc95f0c43afec015fa68"),
    "perception/PAPER_FLAG.md": (2978, "cf692b497d88966b3bd8c9dfd60bbc70ef5d78702efedd724b66a7cd098651b1"),
    "sim/NERO_SOFT_GRIP_BRANCH.md": (1125, "5e0df5cfae2cdc4052b57c6ef03832e2b7822cdc0053432ae24130f70d63786f"),
    "sim/NERO_ROUND_YAW.md": (979, "5243c81d92f41bbb2812bb3988b240018105d442bfd8f9aff8aba1c983ce371b"),
    "sim/FEED_PARALLAX_CAPTURE.md": (1486, "0a8e962a840d9122412d8455ee107f57db102d6198f98173d75a5286ca8956a6"),
    "sim/NERO_SOFT_GRIP_IMPULSE.md": (2148, "c6e57b5627cae34e72fc992605f4a37b5c7b298cd699d14c34ae9284e8c85b31"),
    "sim/NERO_HANDOVER_H08.md": (7352, "36ac1a3bbdfa4f4350850c6b5f7b10355d9e50321b96c165db92241a8e818bcd"),
    "sim/FEED_PARALLAX.md": (5191, "de12d4dcebf44d40371186bd4767c162a21736d886c8f83dd00d138aef027360"),
    "sim/NERO_SOFT_GRIP_ROLL.md": (3364, "222c181355e1e7005ed8d40433e21362e8175178958e9de957ffe5d219f9b1d6"),
    "perception/PAPER_OUTLINE.md": (4206, "9c825516d9c6c8213d2d9e19d9c46bffad8e1ccdf1237f72a13315adefff8762"),
    "sim/NERO_ROUND_TRIAL.md": (1834, "8d03a75ccee032383a831093a2db5d58e553466f975819e55ac286933e828948"),
    "sim/FEED_SLOPE.md": (3946, "a3a0244a60a3adc4472c8759308719aaecec83a022b3d94808b83910c543ce3d"),
    "sim/NERO_ROUND.md": (1461, "ea50d8095c3129fd5ccf9f28158ded3537349b60b0d7c62e6f799d444b3da476"),
    "perception/PAPER_COVERAGE.md": (4620, "e4f80d4cd3ebed4c87cafbe16ef31e394b4f38411620355a618ae3c09cd719f4"),
    "sim/NERO_HANDOVER_H07.md": (7139, "8e573a976f0890a574377a7318764f630f83c3761ea8e33287d83d05482225e3"),
    "sim/FEED_BRAKE.md": (3084, "58a520d310fc40647a96e65cf311db0c5ae5663ae76e95a9c1196677c7632d28"),
    "sim/NERO_SOFT_GRIP_BEADS.md": (1833, "11a7e0d57b322e7cb68ba67324263f34acc318f2e785f8d5ce8ca6667a91ed05"),
    "perception/PAPER_PAIR.md": (2512, "44aac2087dadb185c87c624bcd9363b1504bcb1ae13d0be350389ecc2d2137f4"),
    "perception/PRIVATE_FIXTURE.md": (4882, "61feb5bdb5acb9df30eed00f432cb78f7b682033976fe1b244aa8e870b18860a"),
    "sim/NERO_HANDOVER_H06.md": (3822, "2bc4a26b89ffb9729653cabaafec497b0cbb889d719f3fcdc2c3df20cd406bfd"),
    "sim/FEED_ISOLATED.md": (1878, "5ac5507ff72a47f5db2c9a2cc0ce59928654b5ff79f5651dccaa5199634119c0"),
    "sim/NERO_SOFT_GRIP_HINGE.md": (4085, "0fcad81adfaad9911fe7e6ab1bc81d9a0136293aed0010b504a2c3b0dcbf85ed"),
    "render/J02.md": (14713, "f68ab60337a7845054f568ef22f62356bfef48bf97baf72d79e592ce0d11f128"),
    "sim/FEED_STRIP.md": (2820, "c467813b8ef8e4e6c9410b82bb4a85ce7b2e9f3750c45e129ad9e82a2080aec3"),
    "sim/NERO_WAIT.md": (2664, "7d72e6bd9a350e40f2a7a8e1e3e120db73fd5cbc3c382d3e15e3230cf40fbf82"),
    "sim/NERO_HANDOVER_H05.md": (2125, "fc36c4074cf4c9223ed2c43778fa30f112091c41baf1f0816c5928c81fa80a96"),
    "sim/FEED_PAIR.md": (5791, "d25e5656a710d82d90591c5216368351e753612d5a9af924f56364dd89a016ce"),
    "sim/NERO_HANDOVER_H04.md": (1347, "41d9f579e73e0701162899950bbe85442241f5ea9e9fea2ed67ddf9113e539b8"),
    "sim/NERO_HANDOVER_ANALYSIS.md": (502, "c2d8476b60e73c147e9cae2f2de6e764bc0b92fc43601db52b71486e9b7a4d22"),
    "sim/NERO_SOFT_GRIP_STATIC.md": (1523, "314ce8b71346fdd63255256e77f2bae6de24960f9a8e6b085438e4021da7a1f7"),
    "sim/FEED_DOCK.md": (4100, "11d3bade15c1f21e979d786cfff10b3cec4915f179885b32c671c2388c85653e"),
    "sim/NERO_PRINTED_REFERENCE.md": (916, "fcb7e4b1fafe6105ab3a79e45f747b2132bd4919ad183dae7c81fd37f9a5e20c"),
    "sim/NERO_PRINTED.md": (1900, "a0e6c8fce82c248c870e0712ab6e8ad00dc195d838810c95c8b63abda32837c1"),
    "validation/nero/J01.md": (1486, "ccac4b9fdb24bd823c6a865441997b3d1c54d51f97e89d04764c93e18bcf8f50"),
    "sim/NERO_SOFT_GRIP_NATIVE.md": (1741, "731400776d383d62c3e109bd99986df481a5dbb1d88b43abbac1a8418678c643"),
    "sim/NERO_INTEGRATED.md": (2686, "65ee68a084d2bc44a71ea6533858c546822d429ad385830da10991f212ab56ae"),
    "perception/F01_READ.md": (2584, "9292c4e5b0514791f08277b92996eeecd0254a19b5dd7b8b6a0da4ad2c9e2f1e"),
    "cockpit/native/SCHEDULING.md": (2295, "1236903b031573ea8cb889694bea46e30964fd5b99759feec11234cc6ebc12b8"),
    "validation/nero/S01.md": (1906, "e4675dca3bf8c18790148b2e249be499507815b4873b45bcea285226a73af2a4"),
    "sim/NERO_INDEX.md": (4508, "bf8ec248f4b0727e14ce49f619d40f0c09b2d361ec1a5566303396ff52dbde7d"),
    "perception/H03_READ.md": (2196, "2080507a6f02baa85959478b2bef796bda0f76d13f5baf15ddabf77187796d89"),
    "sim/FEED_TRANSFER.md": (1809, "fcacc12e25e54ab964da454fe7f1126e3e3f6b35bb1baad7c9a710e792c96f9f"),
    "sim/NERO_SOFT_GRIP_TRIAL.md": (3004, "b938bf0b206dc8e0beee2f476bef0f554bf84b838646257bd614bfd5dcc2f079"),
    "cockpit/native/OBSERVE.md": (1640, "373c07bd58e2e1f8ed20dcad021bea190a0348ab01a465c6399ea4d74e7b3781"),
    "validation/nero/H03.md": (1764, "a72671464fc9453ff34b87af6fd9ecf912a7d61a384d989bcfc85425494380ac"),
    "sim/NERO_TRANSFER.md": (9908, "4fb08f3d9afb79708509d1964df4cbfd0700b4520900eadf9b76de3b76ac34e9"),
    "sim/NERO_HANDOVER.md": (10968, "7da189715f597da1384b908522798481e2a76cff5662e618bf9bf85fbc93136e"),
    "sim/FEED_RAIL.md": (1596, "174fc98b19f1c5208df56bfe40dfbb7fbeb44af242539c48ec51b96ae45e2ad8"),
    "sim/NERO_PICK_P03.md": (2905, "37ef9fa2c7a54d69230cb0ffbfc65f9d7341de0dfa4422d30a2a382877fabeb6"),
    "perception/UNDER_RECTIFY.md": (2182, "2f61ddaa7bb934647057d14524dee2c20252c3c2f2a9729966da01271ea2ddf0"),
    "sim/FEED_DRUM.md": (2145, "c345b128a59ef4c55c1a4cdf4cce9882af793ddf641d6b1a18e737306f107a6d"),
    "perception/UNDER_SCAN.md": (1776, "0c22f15a2d48c19c8041aa723697b3681c6ff1dcc381e3831dc8e1c4dde2ba09"),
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
