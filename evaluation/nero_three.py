"""Offline J02 three-pair protocol. No device access or operator authentication."""

import json
import re

if __package__:
    from . import nero_blind as base
else:
    import nero_blind as base

VERSION = "nero-dev-three-v1"
SECOND = 1_000_000_000
FILES = ("events.json", "report.json", "runner.json")
SEQUENCE = (
    "session root publish command command command command dequeue renew index_permit recheck motion_permit terminal"
).split()
DURATIONS = dict(
    check=500,
    index=2000,
    lock=500,
    approach=1500,
    near=1000,
    close=750,
    raise_=625,
    hold=0,
    transfer=800,
    lower=875,
    release=750,
    settle=250,
    leave=1000,
    retreat=1500,
    convey=1250,
    stop=250,
)


def need(ok, reason):
    if not ok:
        raise ValueError(reason)


def integer(x):
    need(type(x) is int and 0 <= x < 2**63, "integer")
    return x


def unique(pairs):
    obj = dict(pairs)
    need(len(obj) == len(pairs), "duplicate key")
    return obj


def freeze(commit, rules, candidates, quotas):
    need("reject" not in quotas, "no J02 refusal tail")
    return dict(base.freeze(commit, rules, candidates, quotas), version=VERSION)


def binding(plan, started_head, fixture_sha256, session):
    """Custodian pins this before opening the page. It contains no raw session."""
    need(base.token(session, 32), "session")
    return _binding(plan, started_head, fixture_sha256, base.sha(session.encode("ascii")))


def _binding(plan, started_head, fixture_sha256, session_hash):
    need(
        plan["version"] == VERSION and base.token(started_head) and base.token(fixture_sha256),
        "binding",
    )
    return base.digest([plan, started_head, fixture_sha256, session_hash])


def receipt(raw, physical):
    """Only digest commitments go into the independent ledger."""
    need(type(raw) is dict and raw.keys() == set(FILES) and all(type(v) is bytes for v in raw.values()), "archive")
    return dict(files={k: base.sha(raw[k]) for k in FILES}, physical_sha256=base.digest(physical))


def _timeline(events, station, run):
    need(1 <= len(events) <= 4096, "event count")
    ns = step = 0
    beats = []
    main = []
    previews = set()
    reads = None
    for e in events:
        kind = e["kind"]
        need(ns < integer(e["ns"]) and step <= integer(e["step"]) <= station["steps"], "clock")
        ns, step = e["ns"], e["step"]
        if kind == "state":
            beats.append(ns)
        elif kind == "preview":
            shot = integer(e["shot"])
            need(shot in (1, 2, 3, 4, 5, 6) and shot in (e["frame"], e["frame"] + 1), "preview")
            previews.add(shot)
        elif kind == "public_reads":
            need({1, 2} <= previews and (reads is None or reads == e["texts"]), "history")
            reads = e["texts"]
        else:
            if kind == "command":
                need(reads is not None and beats and ns - beats[-1] < 2 * SECOND, "not delivered")
            main.append(e)
    need([e["kind"] for e in main] == SEQUENCE and events[0] == main[0], "incomplete protocol")
    need(reads == station["public_reads"] == run["public_reads"], "reads")
    start, end = integer(run["epoch_ns"]), integer(run["end_ns"])
    need(
        beats and 0 <= start - beats[0] < 2 * SECOND and 0 <= start - integer(run["waiting_ns"]) < 15 * SECOND,
        "connection",
    )
    need(start <= main[2]["captured_ns"] < main[-1]["ns"] <= end < run["waiting_ns"] + 260 * SECOND, "deadline")
    need(ns <= integer(run["sealed_ns"]) and end <= run["sealed_ns"], "seal clock")
    need(end - start >= (station["steps"] - 1) * 2_000_000, "accelerated")
    live = [b for b in beats if b <= main[-1]["ns"]] + [main[-1]["ns"]]
    need(all(b - a < 2 * SECOND for a, b in zip(live, live[1:], strict=False)), "signal lost")
    return main


def _commands(rows, station):
    cmd = station["command"]
    point, lane = cmd["point"], cmd["lane"]
    need(
        lane in tuple(base.LANES) and len(point) == 2 and integer(point[0]) < 1280 and integer(point[1]) < 800, "target"
    )
    previous = None
    ids = set()
    stamp = -1
    for i, (action, e) in enumerate(zip(("select", "confirm", "route", "execute"), rows, strict=True), 1):
        c, r, m = e["command"], e["reply"], e["click"]
        key = c["id"]
        need(
            base.token(key, 32) and key not in ids and c["previous"] == previous and c["session"] == station["session"],
            "chain",
        )
        ids.add(key)
        previous = key
        need(
            c["action"] == action
            and base.digest(c["point"]) == base.digest(point)
            and c["lane"] == (lane if i >= 3 else None),
            "changed intent",
        )
        need(e["mapping"] == "matched" and e["attempt"] == m["seq"] == i and m["at_ms"] > stamp, "mapping")
        stamp = m["at_ms"]
        need(m["target"] == ("rgb", "confirm", lane, "execute")[i - 1], "button")
        x, y = m["client"]
        left, t, w, h = m["rect"]
        width, height = m["viewport"]
        need(
            m["visual"] == [0, 0, width, height, 1]
            and 0 <= x < width
            and 0 <= y < height
            and left <= x < left + w
            and t <= y < t + h,
            "geometry",
        )
        if i == 1:
            need(point == [int((x - left) * 1280 / w), int((y - t) * 800 / h)], "pixel")
        need(
            c["frame"] == e["frame"] == r["frame"] == m["visible_frame"] == 1
            and e["observed_ack"] == c["ack"] == r["request_ack"] == i,
            "frame",
        )
        need(
            r["id"] == key
            and r["ack"] == i + 1
            and r["result"] == ("queued" if i == 4 else "done")
            and r["reason"] == ("intent_only", "intent_only", "accepted", "await_station")[i - 1],
            "reply",
        )
        need(
            integer(e["received_ns"]) <= integer(e["sampled_ns"]) <= e["ns"]
            and e["sampled_ns"] - e["received_ns"] <= 1_000_000,
            "clock sample",
        )
    need(base.digest(cmd) == base.digest(rows[-1]["command"]), "execute")
    return previous


def _pairs(events, station, physical):
    captures = station["exposures"]
    need(len(captures) == 3 and len(physical["rgb_sha256"]) == 6, "three pairs")
    seen = []
    poses = []
    for i, (e, obs) in enumerate(zip(events, captures, strict=True)):
        result = obs["result"]
        k = integer(obs["step"])
        wide = result["wide"]
        pose = result["pose"]
        need(
            wide["matched"] is True and wide["geometry_step"] == k and wide["pose"] == pose and pose["period"] == 90,
            "pose",
        )
        coords = [pose[key] for key in ("x", "y", "height", "length", "width", "yaw")]
        need(
            all(type(v) in (int, float) for v in coords)
            and max(map(abs, coords[:2])) <= 0.025
            and max(abs(v - 0.06) for v in coords[2:5]) <= 0.005,
            "envelope",
        )
        poses.append(coords)
        need(k % 10 == 0 and e["step"] == k + 1 and obs["captured_ns"] == e["captured_ns"] <= e["ns"], "capture")
        need(e["frame"] == (1, 1, 3)[i] and (not i or e["accepted"] is True), "approval")
        stop = e["receipt"]
        need(stop == obs["receipt"] and stop["status"] == "stopped" and stop["speed"] == 0, "stop")
        a, b, c, d = stop["bounds"]
        need(
            a < b
            and c < d
            and abs(stop["velocity"]) <= 0.01
            and stop["target"] in (0, -0.3)
            and abs(stop["center"] - stop["target"]) <= 0.02
            and abs(stop["center"] - (a + b) / 2) < 1e-7,
            "stop geometry",
        )
        first = events[0]["receipt"]
        need(
            all(stop[key] == first[key] for key in ("target", "speed", "center", "velocity", "status"))
            and len(stop["bounds"]) == 4
            and all(abs(a - b) <= 1e-9 for a, b in zip(stop["bounds"], first["bounds"], strict=True)),
            "curtain",
        )
        need(
            result["lens"] == captures[0]["result"]["lens"] and re.fullmatch("scan_[01]_[012]", result["lens"]), "lens"
        )
        for j, name in enumerate(("wide", "narrow")):
            frame = e[name]
            read = result["wide"] if j == 0 else result
            shot = 2 * i + j + 1
            need(
                frame["shot"] == read["shot"] == shot
                and frame["geometry_step"] == k
                and abs(frame["t"] - (k + 1) * 0.002) < 1e-8,
                "shot",
            )
            need(frame["camera"] == ("feed_top" if not j else result["lens"]), "camera")
            decoded = read["read"]
            status = "none" if not decoded["texts"] else "ok" if len(decoded["texts"]) == 1 else "conflict"
            need(
                decoded["status"] == status
                and decoded["errors"] == []
                and read["reasons"] == ([] if status == "ok" else [status]),
                "decoder status",
            )
            need(len(read["inside"]) == len(decoded["codes"]) and all(v is True for v in read["inside"]), "ownership")
            codes = [{key: c[key] for key in ("text", "format", "corners")} for c in read["read"]["codes"]]
            need(
                frame["codes"] == codes and sorted({c["text"] for c in codes}) == sorted(read["read"]["texts"]),
                "decode",
            )
            need(
                base.token(station["sha256"][f"frame{shot}.npz"])
                and base.token(e["hashes"][j])
                and e["hashes"][j] == physical["rgb_sha256"][shot - 1],
                "image",
            )
        texts = sorted(result["read"]["texts"])
        need(set(result["wide"]["read"]["texts"]) <= set(texts) and texts == station["public_reads"], "public read")
        reasons = ["none"] if not texts else ["conflict"] if len(texts) > 1 else []
        need(result["reasons"] == reasons and result["associated"] == (texts if len(texts) == 1 else []), "association")
        seen.append(texts)
    need(
        events[0]["hashes"] == events[1]["hashes"] and captures[0]["result"]["pose"] == captures[1]["result"]["pose"],
        "static pair",
    )
    delta = [a - b for a, b in zip(poses[1], poses[2], strict=True)]
    need(
        delta[0] ** 2 + delta[1] ** 2 <= 0.002**2
        and max(map(abs, delta[2:5])) <= 0.002
        and abs((delta[5] + 45) % 90 - 45) <= 2,
        "changed pose",
    )
    for name in ("wide", "narrow"):
        need(events[0][name]["codes"] == events[1][name]["codes"], "static decode")
    lanes = list(base.LANES) if len(seen[0]) == 1 else ["Q"]
    need(events[0]["available"] == lanes and station["command"]["lane"] in lanes, "available")
    return seen[0]


def _permissions(main, station):
    first, queue, renew, index, third, motion, end = main[2], *main[7:]
    key = _commands(main[3:7], station)
    need(end["ack"] == 8 and first["step"] <= 3581, "terminal ack or late first pair")
    need(all(e["id"] == key for e in main[7:]), "permit key")
    need(queue["ns"] - main[6]["received_ns"] < 2 * SECOND and queue["ns"] < renew["captured_ns"], "dequeue")
    step = queue["next_capture"]
    need(
        step == ((queue["step"] + 9) // 10) * 10 + 1 == renew["step"] == index["step"]
        and third["step"] == motion["step"] == step + 3000,
        "capture step",
    )
    need(
        renew["intent_frame"] == 1
        and renew["ns"] - first["captured_ns"] < 180 * SECOND
        and step - first["step"] + 1 < 90000,
        "intent expired",
    )
    need(index["frame"] == 3 and motion["frame"] == 5 and end["frame"] == 5, "permit frame")
    for exposure, permit in ((renew, index), (third, motion)):
        need(0 <= permit["ns"] - exposure["captured_ns"] < 5 * SECOND, "permit expired")
    need(index["ns"] < third["captured_ns"], "third clock")
    need(first["captured_ns"] <= first["ns"] < main[3]["received_ns"], "intent clock")
    expected = dict(feed=[0, first["step"]], wait=[first["step"], step])
    for name, n in DURATIONS.items():
        expected[name.rstrip("_")] = [step, step + n]
        step += n
    need(station["phases"] == expected and step == station["steps"] == end["step"], "phases")
    terminal = dict(id=key, status="done", reason="completed", verified=False, actual_lane=None)
    need(
        station["terminal"] == terminal and all(end[k] == v for k, v in terminal.items()) and station["error"] is None,
        "terminal",
    )


def _delivery(p, steps):
    fields = "min_vertical_N min_load_N margin_mm last_mm depth_mm moved_mm end_speed_mm_s dp dh"
    values = [p[k] for k in fields.split()] + [p["full"]["max_mm"], *p["rail_mm"]]
    need(len(p["rail_mm"]) == 2 and all(type(v) in (int, float) for v in values), "measurement")
    counts = base._vector(p["positive_steps"])
    need(all(n <= steps for n in counts), "load count")
    lanes = [lane for lane, n in zip(base.LANES, counts, strict=True) if n]
    actual = lanes[0] if len(lanes) == 1 else None
    ok = (
        actual is not None
        and max(counts) >= 4250
        and integer(p["settle"]) == integer(p["stop"]) == 250
        and all(integer(p[k]) == 0 for k in ("post_faults", "airborne_loss", "invalid", "warnings"))
        and all(p[k] is True for k in ("permit", "locked", "empty"))
        and 0 <= p["full"]["max_mm"] <= 1
        and p["min_vertical_N"] > 0
        and p["min_load_N"] > 0
        and p["margin_mm"] >= 0
        and p["last_mm"] <= 10
        and 0 <= p["depth_mm"] <= 1
        and integer(p["iterations"]) < 100
        and 290 <= p["moved_mm"] <= 310
        and 0 <= p["end_speed_mm_s"] <= 10
        and 0 <= p["rail_mm"][0] <= p["rail_mm"][1] <= 50
        and 0 <= p["dp"] <= 1e-6
        and 0 <= p["dh"] <= 1e-5
    )
    return actual, ok


def verify(raw, physical, pinned_receipt):
    """Input is a sealed raw triple plus a separately pinned independent physical projection."""
    need(receipt(raw, physical) == pinned_receipt, "receipt")
    events, station, run = (json.loads(raw[k], object_pairs_hook=unique) for k in FILES)
    base.digest([events, station, run])  # Reject nonfinite numbers, including JSON exponent overflow.
    need(
        physical["files"] == pinned_receipt["files"]
        and physical["checks"]
        == dict.fromkeys(("trace", "clock", "controls", "curtain", "frames", "depth", "pose", "ownership"), True)
        and all(v is True for v in physical["checks"].values()),
        "independent checks",
    )
    need(
        run["report_sha256"] == base.sha(raw["report.json"])
        and station["sha256"]["events.json"] == base.sha(raw["events.json"]),
        "hash chain",
    )
    need(
        integer(station["fixture"]) == integer(physical["fixture"]) < 4 and base.token(physical["fixture_sha256"]),
        "fixture",
    )
    session = station["session"]
    need(base.token(session, 32) and session == run["session"] == events[0]["session"], "session")
    for item in (station, run, events[0]):
        need(item["source"] == "unverified" and item["rules_sha256"] == base.RULES_SHA256, "origin")
    need(
        run["score"] is False and run["dt_ns"] == 2_000_000 and run["steps"] == integer(station["steps"]) <= 115000,
        "runner",
    )
    need(integer(run["peak"]["lag_ns"]) <= 500_000_000, "lag")
    start = 0
    for block in station["blocks"]:
        name = f"trace_{start:06d}.npz"
        stop = min(start + 500, station["steps"])
        need(start < stop and block == [start, stop, name] and base.token(station["sha256"][name]), "trace block")
        start = stop
    need(start == station["steps"], "trace tail")
    main = _timeline(events, station, run)
    _permissions(main, station)
    texts = _pairs([main[2], main[8], main[10]], station, physical)
    actual, delivered = _delivery(physical, station["steps"])
    return dict(
        session_sha256=base.sha(session.encode("ascii")),
        prior=events[0]["prior_reads"],
        texts=texts,
        requested=station["command"]["lane"],
        actual=actual,
        physical_delivery=delivered,
        operator="unverified",
        formal=False,
    )


class Ledger(base.Ledger):
    version = VERSION

    def reserve(self, plan):
        need("reject" not in plan["quotas"], "no J02 refusal tail")
        return super().reserve(plan)

    def reveal(self, plan, seed, candidates, rules, records, pinned_head, *, archives, bindings):
        entries = self._verified(plan, seed, candidates, rules, records, pinned_head)
        need(len(archives) == len(bindings) == len(entries), "slot count")
        table = base.routes(rules)
        rows = []
        sessions = set()
        log = self.entries[plan["commit"]]
        starts = iter(base.digest(log[: i + 1]) for i, e in enumerate(log) if "started" in e)
        for (case, index), entry, pin, archive, bound in zip(
            base._draw(plan, seed, candidates, rules, self.version), entries, records, archives, bindings, strict=True
        ):
            kind = base._kind(case, index)
            if not index:
                prior = []
            head = next(starts) if entry["status"] != "not_started" else None
            if archive is None:
                need(pin is None, "missing archive")
                rows.append(dict(status=entry["status"], kind=kind, correct=False))
                prior.append([])
                continue
            raw, physical = archive
            r = verify(raw, physical, pin)
            session = r.pop("session_sha256")
            fixture = case["fixtures"][index]
            need(
                session not in sessions
                and _binding(plan, head, fixture, session) == bound
                and physical["fixture_sha256"] == fixture,
                "slot binding",
            )
            sessions.add(session)
            need(r.pop("prior") == prior, "prior history")
            texts = r.pop("texts")
            match = texts == case["texts"]
            observable = not index or (prior == [case["texts"]] and rows[-1].get("read_match") is True)
            expected = base.route(table, case["texts"], prior)
            valid = match and observable and r["physical_delivery"] and r["requested"] == r["actual"]
            rows.append(
                dict(
                    r,
                    status="completed",
                    kind=kind,
                    read_match=match,
                    observable=observable,
                    deliberate_wrong=kind == "wrong"
                    and valid
                    and r["actual"] in tuple("ABCD")
                    and r["actual"] != expected,
                    wrong_lane=r["actual"] is not None and r["actual"] != expected,
                    correct=valid and r["actual"] == expected and kind != "wrong",
                )
            )
            prior.append(texts)
        return dict(
            rows=rows, total=len(rows), correct=sum(r["correct"] for r in rows), operator="unverified", formal=False
        )
