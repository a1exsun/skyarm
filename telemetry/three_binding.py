"""Custodian-only bridge for new J02 batches. No service, sampler, controller or page access."""

import hashlib
import json
from pathlib import Path

import numpy as np

import three_replay as replay

ROOT = Path(__file__).resolve().parents[1]
BUILDER = "a776d52a47d9a230679a7dab8b61bd5d63383890dfecda09e8f4731074e04d2d"
STOCK = "127e4032d2743a9cae5b79f5de3b3f25ff024d5eaa429e086d38b2ae4670b979"
REQUIRED = {
    directory + "/" + name
    for directory, names in {
        "sim": (
            "nero.py nero_trial.py nero_press.py nero_transfer.py nero_index.py nero_operator.py "
            "nero_integrated_trial.py nero_integrated.py nero_printed_trial.py nero_printed.py "
            "feed_transfer.py feed_transfer_trial.py feed_trial.py"
        ),
        "perception": "private_fixture.py feed_read.py top_read.py nero_print.py labels.py decoder.py belt_pose.py",
        "runner": "j02_station.py j02_cell.py",
        "cockpit": "j01_gateway.py j02_gateway.py j02.html j02.js j01.css",
        "research": "nero.sha256",
        "evaluation": "nero_three.py nero_blind.py nero_custody.py nero_routes.txt",
        "telemetry": "three_replay.py three_binding.py",
    }.items()
    for name in names.split()
}


def digest(value):
    return replay.sha(json.dumps(value, sort_keys=True, separators=(",", ":"), allow_nan=False).encode())


def file_hash(path):
    replay.need(path.resolve() == path and path.is_file(), "missing or redirected file")
    with path.open("rb") as f:
        return hashlib.file_digest(f, "sha256").hexdigest()


def sources(pins):
    replay.need(
        REQUIRED <= pins.keys()
        and pins["perception/private_fixture.py"] == BUILDER
        and pins["research/nero.sha256"] == STOCK,
        "source inventory",
    )
    for name, want in pins.items():
        path = ROOT / name
        replay.need(
            path.is_relative_to(ROOT) and str(path.relative_to(ROOT)) == name and file_hash(path) == want, "source pin"
        )
    return {Path(k).name: pins[k] for k in REQUIRED if k.endswith(".py")}


def station_snapshot(folder, pins):
    folder = Path(folder)
    replay.need(folder.is_absolute() and folder.resolve() == folder and folder.is_dir(), "station snapshot")
    for name, want in pins.items():
        if name.startswith(("evaluation/", "telemetry/")) and name != "evaluation/nero_routes.txt":
            continue
        if name == "perception/private_fixture.py":
            continue
        replay.need(file_hash(folder / name) == want, "station source")


def entity(key, manifest, originals):
    replay.need(
        digest(manifest) == key and manifest["version"] == "nero-private-v1" and manifest["stock"] == STOCK,
        "wrong entity",
    )
    replay.need(
        type(originals) is tuple
        and len(originals) == 2
        and all(type(b) is bytes for b in originals)
        and [replay.sha(b) for b in originals] == manifest["raw_sha256"],
        "paper bytes",
    )


def array_pin(a):
    replay.need(not a.dtype.hasobject, "object field")
    return [a.dtype.str, a.shape, replay.sha(a.tobytes())]


def assembly(initial, model, home):
    """Fingerprint both sides before any surface velocity changes."""
    arrays = {}
    for prefix, obj in (("", model), ("opt.", model.opt)):
        for name in dir(obj):
            if name.startswith("_"):
                continue
            value = getattr(obj, name)
            if isinstance(value, np.ndarray):
                arrays[prefix + name] = array_pin(value)
            elif isinstance(value, (float, int)):
                arrays[prefix + name] = value
    replay.need(home.shape == (16,) and home.dtype == np.float64 and np.isfinite(home).all(), "home")
    return digest([replay.sha(initial.encode()), arrays, array_pin(home)])


def origin(fn, module, name, pins):
    file = module.replace(".", "/") + ".py"
    replay.need(
        fn.__module__ == module
        and fn.__qualname__ == name
        and Path(fn.__code__.co_filename) == ROOT / file
        and file_hash(ROOT / file) == pins[file],
        "callback origin",
    )


def rebuild(key, manifest, originals, build, arm_type, pins):
    origin(build, "perception.private_fixture", "build", pins)
    origin(arm_type.__init__, "sim.nero_press", "Arm.__init__", pins)
    origin(arm_type.pose, "sim.nero_press", "Arm.pose", pins)

    entity(key, manifest, originals)
    initial, model = build(key, manifest, originals)
    arm = arm_type()
    bias = arm.pose(np.zeros(7))[3]
    home = np.tile(np.r_[bias / arm.gain, 0.0], 2)
    return initial, model, home


def match_release(events, run, session, stamp, release, issued):
    roots = [event for event in events if event["kind"] == "root"]
    replay.need(
        len(roots) == 1
        and events[0]["session"] == session == run["session"]
        and events[0]["ns"] <= issued < roots[0]["ns"]
        and roots[0]["release_sha256"] == run["release_sha256"] == release
        and run["assembly_sha256"] == stamp,
        "unbound or late release",
    )


class Chain:
    """An external compare-and-append must return its durable same-clock receipt time."""

    def __init__(self, commit, append):
        self.commit = commit
        self.append = append
        self.previous = None
        self.last = 0
        self.phase = "new"
        self.private_log = []

    def sign(self, phase, payload):
        allowed = {
            "new": "freeze",
            "freeze": "draw",
            "draw": "begin",
            "begin": "release",
            "release": "archive",
            "archive": "proof",
            "proof": "record",
            "record": "begin",
        }
        close = phase == "close" and self.phase in ("draw", "record", "begin", "release", "archive", "proof")
        replay.need(close or (phase is not None and allowed.get(self.phase) == phase), "signature order")
        self.phase = "blocked"
        pin = digest(["nero-three-custody-v1", self.commit, self.previous, phase, payload])
        ns = self.append(self.commit, self.previous, phase, pin)
        replay.need(type(ns) is int and ns > self.last, "external receipt")
        self.private_log.append((phase, json.loads(json.dumps(payload)), pin, ns))
        self.last, self.previous, self.phase = ns, pin, phase
        return pin


class Batch:
    """Construct immediately after Journal.register, before the seed exists."""

    def __init__(self, journal, plan, pins, append, *, build, arm_type, binding, receipt, verify):
        replay.need(
            journal.new
            and journal.log == [dict(freeze=digest(plan), total=plan["total"])]
            and plan["commit"] == journal.commit
            and plan["version"] == "nero-dev-three-v1",
            "late registration",
        )
        self.journal = journal
        self.plan = json.loads(json.dumps(plan))
        self.pins = dict(pins)
        replay.need(Path(replay.__file__) == ROOT / "telemetry/three_replay.py", "replay origin")
        self.source = sources(self.pins)
        self.frozen = digest(self.pins)
        replay.need(self.pins["evaluation/nero_routes.txt"] == plan["rules_sha256"], "rules")
        origin(journal.checkpoint, "evaluation.nero_custody", "Journal.checkpoint", pins)
        for fn, name in ((binding, "binding"), (receipt, "receipt"), (verify, "verify")):
            origin(fn, "evaluation.nero_three", name, pins)
        self.binding, self.receipt, self.verify = binding, receipt, verify
        self.build, self.arm_type = build, arm_type
        self.chain = Chain(journal.commit, append)
        self.chain.sign("freeze", [plan, self.pins, journal.checkpoint()])
        self.sessions = set()
        self.identities = set()
        self.head = None

    def drawn(self, head):
        j = self.journal
        replay.need(len(j.log) == 3 and digest(j.log) == head, "draw checkpoint")
        self.chain.sign("draw", [head, j.checkpoint()])
        self.head = head

    def prepare(self, seed, candidates, rules, store):
        j = self.journal
        replay.need(self.chain.phase in ("draw", "record") and self.head == digest(j.log), "slot order")
        self.head = j.book.begin(j.commit, self.head)
        self.stamp = None
        self.chain.sign("begin", [self.head, j.checkpoint()])
        key = j.book.fixture(self.plan, self.head, seed, candidates, rules)
        manifest, originals = store[key]
        entity(key, manifest, originals)
        replay.need(manifest["identity"] not in self.identities, "reused entity")
        self.identities.add(manifest["identity"])
        self.key = key
        self.manifest = json.loads(json.dumps(manifest))
        self.originals = originals
        initial, model, home = self._fresh()
        self.stamp = assembly(initial, model, home)
        self.initial_sha = replay.sha(initial.encode())
        # The model crosses only to the trusted plant. A distinct instance is compiled for replay.
        return initial, model

    def _fresh(self):
        replay.need(digest(self.pins) == self.frozen and sources(self.pins) == self.source, "changed snapshot")
        return rebuild(self.key, self.manifest, self.originals, self.build, self.arm_type, self.pins)

    def authorize(self, session, station_stamp, snapshot):
        replay.need(self.chain.phase == "begin" and session not in self.sessions, "duplicate session")
        self.sessions.add(session)
        stamp, self.stamp = self.stamp, None
        replay.need(stamp is not None and stamp == station_stamp, "assembly substitution")
        replay.need(digest(self.pins) == self.frozen, "changed pins")
        self.snapshot = Path(snapshot)
        station_snapshot(self.snapshot, self.pins)
        self.bound = self.binding(self.plan, self.head, self.key, session)
        self.session = session
        self.release = self.chain.sign("release", [self.journal.checkpoint(), self.bound, stamp])
        self.stamp = stamp
        self.issued = self.chain.last
        return self.release

    def complete(self, folder):
        replay.need(self.chain.phase == "release" and self.release is not None, "no prior authorization")
        release, self.release = self.release, None
        folder = Path(folder)
        replay.need(
            folder.resolve() == folder and folder.name == "trial" and folder.parent.name == self.session, "archive path"
        )
        replay.need(folder == self.snapshot / "sim/out/nero_operator" / self.session / "trial", "snapshot path")
        files = {p.name: file_hash(p) for p in folder.iterdir()}
        self.chain.sign("archive", [self.bound, files])
        station_snapshot(self.snapshot, self.pins)
        replay.need(files["initial.xml"] == self.initial_sha and files["rack.xml"] == self.manifest["scene"], "scene")
        replay.need(not self.source.keys() & files.keys(), "source shadow")
        pins = self.source | files
        events, run = [
            json.loads(replay.load(folder, pins, name), object_pairs_hook=replay.unique)
            for name in ("events.json", "runner.json")
        ]
        match_release(events, run, self.session, self.stamp, release, self.issued)
        replay.need(run["sealed_ns"] < self.chain.last, "archive clock")
        initial, model, home = self._fresh()
        replay.need(assembly(initial, model, home) == self.stamp, "rebuild drift")
        raw, physical = replay.project(folder, pins, model, home, 0, self.key, self.manifest, self.originals)
        pin = self.receipt(raw, physical)
        self.verify(raw, physical, pin)
        self.chain.sign("proof", [self.bound, pin])
        j = self.journal
        self.head = j.book.record(j.commit, self.head, "completed", pin)
        self.chain.sign("record", [self.head, j.checkpoint()])
        return pin, (raw, physical), self.bound

    def close(self):
        """Seal all outstanding slots as failures, including an interrupted active slot."""
        j = self.journal
        self.head = j.book.close_batch(j.commit, self.head)
        self.chain.sign("close", [self.head, j.checkpoint()])
        return self.head
