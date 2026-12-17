"""Offline comparison of minimized synthetic records. No input collection or scoring."""

import hashlib
import json
import re

MAX_DELAY_NS = 2_000_000_000
REASONS = {
    "done": ("completed",),
    "rejected": ("busy", "stale", "interlock", "invalid"),
    "failed": ("timeout", "interlock", "execution"),
    "dropped": ("closed", "cancelled", "interlock"),
    "no_action": ("disabled", "outside", "selection", "cancelled", "debounced"),
}


class _Issue(ValueError):
    pass


def require(condition, reason):
    if not condition:
        raise _Issue(reason)


def fields(value, names):
    require(type(value) is dict and value.keys() == set(names.split()), "schema")


def number(value, limit=2**63 - 1):
    require(type(value) is int and 0 <= value <= limit, "integer")
    return value


def token(value, size=64):
    require(type(value) is str and len(value) == size and re.fullmatch("[0-9a-f]+", value), "token")
    return value


def target(value):
    if type(value) is list:
        require(len(value) == 2, "local_point")
        return tuple(number(axis, 1023) for axis in value)
    return number(value, 255)


def digest(value):
    return hashlib.sha256(json.dumps(value, sort_keys=True, separators=(",", ":")).encode()).hexdigest()


def commitment(window, session, item, challenge_sha256):
    """Only the session has the inner digest. The station sees the outer commitment."""
    return digest(["skyarm-click-v1", token(window, 16), token(session, 16), number(item), token(challenge_sha256)])


def compare(registration, pinned_sha256, clicks, commands, session):
    """Compare three ordered extracts; never infer an operator. Errors contain no submitted data."""
    report = {"operator": "unverified", "alignment": "incomplete", "rows": []}
    try:
        _compare(registration, pinned_sha256, clicks, commands, session, report["rows"])
    except ValueError as exc:
        report["issue"] = str(exc)
    else:
        report["alignment"] = "consistent"
    return report


def _compare(reg, pin, clicks, commands, app, rows):
    fields(reg, "window session registered_ns expires_ns commitments")
    window, session = token(reg["window"], 16), token(reg["session"], 16)
    require(window != session, "shared_origin")
    previous, expires = number(reg["registered_ns"]), number(reg["expires_ns"])
    commitments = reg["commitments"]
    require(type(commitments) is list and 1 <= len(commitments) <= 30, "item_count")
    require(len({token(c) for c in commitments}) == len(commitments), "duplicate_commitment")
    require(digest(reg) == token(pin), "registration_changed")
    require(type(clicks) is list and type(commands) is list, "missing_station_stream")
    require(app is not None, "missing_session")
    fields(app, "session takeover items")
    require(app["session"] == session, "session_changed")
    require(app["takeover"] is False, "takeover_or_unknown")
    items = app["items"]
    require(type(items) is list and len(items) == len(commitments), "missing_item")
    proofs = set()
    ids = set()
    last_command = 0
    for item, segment in enumerate(items, 1):
        fields(segment, "opened_ns closed_ns challenge_sha256 actions")
        opened, closed = number(segment["opened_ns"]), number(segment["closed_ns"])
        require(previous < opened < closed <= expires, "item_clock")
        proof = token(segment["challenge_sha256"])
        require(proof not in proofs, "challenge_reused")
        proofs.add(proof)
        expected = commitments[item - 1]
        require(commitment(window, session, item, proof) == expected, "challenge_mismatch")
        actions = segment["actions"]
        require(type(actions) is list and actions, "missing_actions")
        previous = opened
        last_click = opened
        for action in actions:
            index = len(rows)
            require(index < len(clicks) and index < len(commands), "missing_station_row")
            click, cmd = clicks[index], commands[index]
            fields(action, "ns target")
            require(type(click) is dict, "schema")
            fields(click, "seq ns window item commitment target" + (" os_match" if "os_match" in click else ""))
            fields(cmd, "click_seq ns window item commitment target cmd_sha256 result reason")
            require(number(click["seq"]) == number(cmd["click_seq"]) == index + 1, "click_reused_or_missing")
            for event in (click, cmd):
                require(event["window"] == window and number(event["item"]) == item, "window_or_item_changed")
                require(event["commitment"] == expected, "station_commitment")
            require(target(action["target"]) == target(click["target"]) == target(cmd["target"]), "target_mismatch")
            sent, received, issued = number(action["ns"]), number(click["ns"]), number(cmd["ns"])
            require(
                previous < sent < received <= issued < closed and last_click < received and last_command < issued,
                "event_clock",
            )
            require(issued - sent <= MAX_DELAY_NS, "delay")
            previous, last_click, last_command = sent, received, issued
            os_match = click.get("os_match")
            require(os_match is None or type(os_match) is bool, "os_flag")
            require(os_match is not False, "os_mismatch")
            result, reason = cmd["result"], cmd["reason"]
            require(
                type(result) is str and result in REASONS and type(reason) is str and reason in REASONS[result],
                "outcome",
            )
            if result == "no_action":
                require(cmd["cmd_sha256"] is None, "unexpected_command")
            else:
                key = token(cmd["cmd_sha256"])
                require(key not in ids, "command_reused")
                ids.add(key)
            rows.append(dict(seq=index + 1, item=item, result=result, reason=reason, os_match=os_match))
        previous = closed
    require(len(clicks) == len(commands) == len(rows), "extra_station_row")


def compare_nero(public, native=None, binding_sha256=None):
    """Check station records only. Neither stream supplies an independent application record."""
    report = dict(operator="unverified", alignment="incomplete")
    try:
        attempts = _timeline(public, report)
        require(attempts, "empty_stream")
        _receipts(public, attempts)
        require(native is not None, "missing_native")
        _edges(native, attempts, public["session"], binding_sha256)
        report["paired"] = len(attempts)
        report["rejected"] = sum(r["result"] == "rejected" for r in public["receipts"])
        report["no_action"] = sum(r["result"] == "no_action" for r in public["receipts"])
        report["issue"] = "missing_independent_session"
    except _Issue as exc:
        report["issue"] = str(exc)
    except (KeyError, TypeError, IndexError, OverflowError, ValueError, RecursionError, AttributeError):
        report["issue"] = "schema"
    return report


def _timeline(p, report):
    require(p["identity"] == p["source"] == "unverified" and p["score"] is p["certified"] is False, "source")
    require(p["source_consistent"] is True, "source_changed")
    events, beats = p["timeline"], p["heartbeat_ns"]
    require(type(events) is list and 1 <= len(events) <= 4096 and events[0]["kind"] == "root", "root")
    require(type(beats) is list and type(p["receipts"]) is list, "schema")
    attempts = []
    previews = {}
    frame = last = step = states = 0
    terminal = stop = ack = None
    min_ack = ready_ns = 0
    for index, e in enumerate(events):
        ns, kind = number(e["ns"]), e["kind"]
        require(ns > last and number(e["step"]) >= step, "timeline_clock")
        last, step = ns, e["step"]
        current = number(e["frame"])
        if kind == "published":
            require(not terminal and not stop and current > frame, "frame_replay")
            frame, ack, previews = current, None, {}
        require(current == frame, "frame_replay")
        if kind == "root":
            require(index == 0, "takeover")
        elif kind == "state":
            require(number(e["served_frame"]) == frame, "frame_replay")
            beat = number(beats[states])
            require((beats[states - 1] if states else events[0]["ns"]) < beat <= ns, "heartbeat_clock")
            states += 1
            if frame:
                require(number(e["ack"]) >= min_ack, "stale_ack")
                min_ack = e["ack"]
                if len(previews) == 2:
                    ack, ready_ns = min_ack, ns
        elif kind == "preview":
            channel = e["channel"]
            require(frame and number(e["served_frame"]) == frame and channel in ("rgb", "depth"), "frame_replay")
            require(previews.setdefault(channel, token(e["sha256"])) == e["sha256"], "preview_changed")
        elif kind == "command":
            require(not terminal and not stop and len(previews) == 2 and ack is not None, "command_phase")
            require(number(e["command"]["frame"]) == frame and number(e["command"]["ack"]) == ack, "stale_command")
            require(ready_ns < number(e["received_ns"]) < beats[states - 1] + MAX_DELAY_NS, "stale_request")
            if e["reply"].get("result") == "rejected" and "seq" not in e["reply"]:
                raise _Issue("rejected_without_receipt")
            min_ack = number(e["reply"]["ack"])
            attempts.append(e)
            ack = None
        elif kind == "outcome":
            require(not terminal and not stop and attempts, "outcome_phase")
        elif kind == "stop":
            require(not stop and e["reason"], "stop")
            stop = e
        elif kind == "terminal":
            require(not terminal and e["status"] == p["terminal"], "terminal")
            terminal = e
        else:
            require(kind == "published", "unexpected_event")
    require(terminal and states == len(beats) and states and number(p["closed_ns"]) > last, "incomplete_timeline")
    require(
        p["close_reason"] == (stop and stop["reason"]) and p["status"] == (p["close_reason"] or p["terminal"]), "close"
    )
    report.update(commands=len(attempts), receipts=len(p["receipts"]), heartbeats=states)
    require(attempts or (not p["receipts"] and p["first_control"] is None), "orphan_activity")
    if stop:
        require(stop["reason"] != "takeover", "takeover")
        if stop["reason"] == "signal_lost":
            report["heartbeat_gap_ns"] = stop["ns"] - beats[-1]
            raise _Issue("signal_lost")
        raise _Issue("stopped")
    require(p["terminal"] not in ("takeover", "signal_lost", "source_changed"), "terminal_failure")
    require(all(b - a < MAX_DELAY_NS for a, b in zip(beats, beats[1:], strict=False)), "heartbeat_gap")
    return attempts


def _receipts(p, attempts):
    session = token(p["session"], 32)
    require(
        number(p["attempts"]) == len(attempts)
        and p["clock_domains"]
        == dict(ns="time.monotonic_ns", uptime_ns="CLOCK_UPTIME_RAW", at_ms="event.timeStamp", poll="performance.now"),
        "domains",
    )
    require(
        type(p["transport"]) is list and all(e["kind"] in ("poll", "connection") for e in p["transport"]), "transport"
    )
    outcomes = [e for e in p["timeline"] if e["kind"] == "outcome"]
    pending = {}
    executed = reviewed = False
    previous = 0
    for seq, e in enumerate(attempts, 1):
        cmd = e["command"]
        fields(cmd, "session frame id ack action point")
        key = token(cmd["id"], 32)
        require(cmd["session"] == session and key not in pending, "session_or_reuse")
        require(
            number(e["attempt"]) == seq and e["mapping"] == "matched" and number(e["observed_ack"]) == cmd["ack"],
            "mapping",
        )
        start, end = number(e["received_ns"]), number(e["sampled_ns"])
        require(previous < start <= end <= number(e["reply"]["ns"]) <= e["ns"] and end - start <= 1_000_000, "sampling")
        previous = e["ns"]
        pending[key] = [e, False]
    previous = 0
    for seq, r in enumerate(p["receipts"], 1):
        require(number(r["seq"]) == seq and previous < number(r["ns"]) < p["closed_ns"], "receipt_order")
        previous = r["ns"]
        key = token(r["id"], 32)
        require(key in pending, "orphan_receipt")
        e, queued = pending[key]
        cmd = e["command"]
        require(
            r["action"] == cmd["action"]
            and number(r["frame"]) == cmd["frame"]
            and number(r["request_ack"]) == cmd["ack"],
            "receipt_command",
        )
        require(queued or digest(r) == digest(e["reply"]), "reply_changed")
        require(
            number(r["ack"]) >= cmd["ack"] and (queued or number(r["observed_frame"]) == cmd["frame"]), "receipt_frame"
        )
        if queued:
            require(outcomes, "missing_outcome")
            outcome = outcomes.pop(0)
            require(
                number(outcome["attempt"]) == e["attempt"]
                and outcome["id"] == key
                and number(outcome["receipt_seq"]) == seq
                and outcome["result"] == r["result"]
                and outcome["reason"] == r["reason"]
                and e["ns"] < r["ns"] <= outcome["ns"]
                and number(r["observed_frame"]) == outcome["frame"],
                "outcome_mismatch",
            )
            if cmd["action"] == "pick_place" and p["first_control"] is not None:
                control = p["execution"]
                require(
                    not executed
                    and control["id"] == key
                    and number(control["attempt"]) == e["attempt"]
                    and number(control["step"]) == number(p["first_control"])
                    and number(control["ns"]) == number(p["first_control_ns"])
                    and e["ns"] < control["ns"] < r["ns"]
                    and digest(control["point"]) == digest(cmd["point"])
                    and digest(p["request"]) == digest(cmd),
                    "execution",
                )
                executed = True
            if r["reason"] == "reviewed":
                require(executed and cmd["action"] == "pick_place", "missing_execution")
                reviewed = True
        result, reason = r["result"], r["reason"]
        if not queued and result == "no_action":
            require(
                (cmd["action"], reason) in (("select", "selection"), ("select", "outside"), ("clear", "cancelled")),
                "no_action",
            )
        if result == "done":
            require(
                (queued and cmd["action"] in ("pick_place", "estop")) or (not queued and cmd["action"] == "confirm"),
                "done",
            )
        if queued:
            require(result in ("done", "failed", "dropped", "rejected"), "terminal_result")
        expected = hashlib.sha256(json.dumps(cmd, sort_keys=True).encode()).hexdigest()
        require(r["cmd_sha256"] == (None if result == "no_action" else expected), "command_digest")
        require(
            digest(r["point"]) == digest(None if reason in ("invalid", "stale", "interlock") else cmd["point"]),
            "receipt_point",
        )
        if result == "queued":
            require(not queued and reason == "accepted" and cmd["action"] in ("pick_place", "estop"), "queue")
            pending[key][1] = True
        else:
            require(
                result in REASONS
                and (
                    reason in REASONS[result]
                    or (
                        queued
                        and result in ("failed", "rejected")
                        and reason
                        in (
                            "unreachable",
                            "tracking",
                            "signal_lost",
                            "empty_or_lost",
                            "interrupted",
                            "review_rejected",
                            "stale",
                        )
                    )
                    or (queued and (result, reason) in (("done", "reviewed"), ("dropped", "interrupted")))
                ),
                "outcome",
            )
            del pending[key]
    require(not pending and not outcomes, "missing_receipt")
    require((p["terminal"] == "reviewed") == reviewed, "terminal_mismatch")
    require(executed or (p["first_control"] is None and "execution" not in p), "orphan_control")


def _edges(native, attempts, session, pin):
    fields(native, "registration operator edges clicks item stopped")
    require(native["operator"] == "unverified" and native["stopped"] is False, "native_stopped")
    reg = native["registration"]
    fields(reg, "window session registered_ns expires_ns commitments")
    require(token(reg["window"], 16) != token(reg["session"], 16), "shared_origin")
    page_hash = hashlib.sha256(session.encode("ascii")).hexdigest()
    require(pin is not None, "missing_binding")
    require(digest(dict(registration_sha256=digest(reg), page_session_sha256=page_hash)) == token(pin), "binding")
    require(
        number(native["item"]) == 1 and type(reg["commitments"]) is list and len(reg["commitments"]) == 1, "single_item"
    )
    expected = token(reg["commitments"][0])
    last, expiry = number(reg["registered_ns"]), number(reg["expires_ns"])
    clicks, edges = native["clicks"], native["edges"]
    require(
        type(clicks) is list and type(edges) is list and len(edges) == 2 * len(clicks) == 2 * len(attempts),
        "edge_count",
    )
    stamp = -1
    selection = None
    confirmed = False
    for seq, (event, click) in enumerate(zip(attempts, clicks, strict=True), 1):
        fields(click, "seq ns window item commitment target")
        require(
            number(click["seq"]) == seq
            and number(click["item"]) == 1
            and click["window"] == reg["window"]
            and click["commitment"] == expected,
            "native_click",
        )
        page = event["click"]
        stamp = _geometry(page, event["command"], seq, stamp)
        cmd = event["command"]
        if event["reply"]["result"] == "rejected":
            # A refused request does not establish a new selection or confirmation.
            if cmd["action"] == "select":
                selection = None
                confirmed = False
        elif cmd["action"] == "select":
            confirmed = False
            selection = (cmd["frame"], cmd["point"]) if event["reply"]["reason"] == "selection" else None
        elif cmd["action"] == "clear":
            selection = None
        elif cmd["action"] == "pick_place":
            require(confirmed and selection == (cmd["frame"], cmd["point"]), "selection")
            confirmed = False
        elif cmd["action"] == "confirm":
            confirmed = event["reply"]["result"] == "done"
        for order in (2 * seq - 1, 2 * seq):
            edge = edges[order - 1]
            fields(edge, "order click_seq down ns target item viewport")
            require(
                number(edge["order"]) == order
                and number(edge["click_seq"]) == seq
                and number(edge["item"]) == 1
                and edge["down"] is bool(order % 2),
                "edge_order",
            )
            require(last < number(edge["ns"]) < expiry, "edge_clock")
            last = edge["ns"]
            require(edge["viewport"] == page["viewport"] and type(edge["target"]) is list, "viewport")
            for axis, size, x in zip(target(edge["target"]), edge["viewport"], page["client"], strict=True):
                require(axis * number(size) / 1024 - 1 <= x <= (axis + 1) * size / 1024 + 1, "edge_position")
        require(number(click["ns"]) == last and target(click["target"]) == target(edge["target"]), "release")
        require(last <= number(event["uptime_ns"]) <= last + MAX_DELAY_NS and event["uptime_ns"] < expiry, "uptime")
        last = event["uptime_ns"]


def _geometry(c, cmd, seq, stamp):
    fields(c, "seq target client rect viewport visual scroll dpr at_ms visible_frame")
    actions = dict(
        rgb="select",
        depth="select",
        confirm="confirm",
        clear="clear",
        pick="pick_place",
        refresh="refresh",
        stop="estop",
    )
    require(
        actions[c["target"]] == cmd["action"]
        and number(c["seq"]) == seq
        and number(c["visible_frame"]) == cmd["frame"],
        "page_target",
    )
    for key, length in dict(client=2, rect=4, viewport=2, visual=5, scroll=2).items():
        values = c[key]
        require(
            type(values) is list
            and len(values) == length
            and all(type(v) in (int, float) and -65536 <= v <= 65536 for v in values),
            "geometry",
        )
    require(
        type(c["at_ms"]) in (int, float)
        and stamp < c["at_ms"] <= 86400000
        and type(c["dpr"]) in (int, float)
        and 0 < c["dpr"] <= 32,
        "page_clock",
    )
    x, y = c["client"]
    left, top, w, h = c["rect"]
    width, height = c["viewport"]
    require(
        c["visual"] == [0, 0, width, height, 1]
        and 0 <= x < width
        and 0 <= y < height
        and left <= x < left + w
        and top <= y < top + h,
        "geometry",
    )
    point = cmd["point"]
    if cmd["action"] in ("select", "pick_place"):
        require(type(point) is list and len(point) == 2, "image_point")
        number(point[0], 1279)
        number(point[1], 799)
        if cmd["action"] == "select":
            require(point == [int((x - left) * 1280 / w), int((y - top) * 800 / h)], "image_point")
    else:
        require(point is None, "button_point")
    return c["at_ms"]


STATION_REPORT = "snapshot/runner/out/session/report.json"
FOREGROUND_FILES = (
    "registration.json",
    "binding.json",
    "snapshot/page.sha256",
    "native.json",
    STATION_REPORT,
    "result.json",
    "release.json",
)


def _unique(pairs):
    obj = dict(pairs)
    require(len(obj) == len(pairs), "duplicate_key")
    return obj


def _invalid_constant(_):
    raise _Issue("invalid_number")


def compare_foreground(raw):
    """Compare only the seven named byte strings. No paths, control tokens or application inputs."""
    report = dict(operator="unverified", alignment="incomplete", score=False)
    try:
        require(type(raw) is dict and raw.keys() == set(FOREGROUND_FILES), "archive_files")
        require(all(type(value) is bytes for value in raw.values()), "archive_bytes")
        data = {
            name: json.loads(value, object_pairs_hook=_unique, parse_constant=_invalid_constant)
            for name, value in raw.items()
            if name.endswith(".json")
        }
        result = data["result.json"]
        fields(result, "status operator score events station_exit host_exit ended_ns evidence")
        require(result["operator"] == "unverified" and result["score"] is False, "source")
        require(
            result["status"] not in ("takeover", "stop", "invalid_control", "control_eof", "background_closed"),
            "interrupted",
        )
        evidence = {
            name: hashlib.sha256(raw[name]).hexdigest() for name in ("binding.json", "native.json", STATION_REPORT)
        }
        require(result["evidence"] == evidence, "archive_digest")
        station, native = data[STATION_REPORT], data["native.json"]
        registration, binding = data["registration.json"], data["binding.json"]
        fields(registration, "registration registration_sha256 policy_sha256 files source case score")
        fields(binding, "registration_sha256 page_session_sha256 binding_sha256 bound_ns")
        reg = registration["registration"]
        require(
            registration["source"] == "unverified"
            and registration["case"] == "cube"
            and registration["score"] is False,
            "source",
        )
        require(
            digest(reg)
            == registration["registration_sha256"]
            == binding["registration_sha256"]
            == digest(native["registration"]),
            "registration_changed",
        )
        page = hashlib.sha256(token(station["session"], 32).encode("ascii")).hexdigest()
        require(
            page == binding["page_session_sha256"] and raw["snapshot/page.sha256"] == page.encode("ascii"),
            "page_digest",
        )
        pin = digest(dict(registration_sha256=digest(reg), page_session_sha256=page))
        require(pin == binding["binding_sha256"], "binding")
        _supervision(reg, binding, native, result, data["release.json"])
        require(
            result["status"] == station["status"]
            and number(result["host_exit"]) == 0
            and number(result["station_exit"]) == int(station["status"] != "reviewed"),
            "station_status",
        )
        report.update(compare_nero(station, native, pin))
    except _Issue as exc:
        report["issue"] = str(exc)
    except (KeyError, TypeError, IndexError, OverflowError, ValueError, RecursionError, AttributeError):
        report["issue"] = "schema"
    return report


def _supervision(reg, binding, native, result, release):
    fields(release, "release ns")
    require(release["release"] == "confirmed", "release")
    phases = "background enable port online closed window_exit archive".split()
    events = result["events"]
    require(type(events) is list and len(events) == len(phases), "phases")
    stamps = []
    for phase, event in zip(phases, events, strict=True):
        fields(event, "phase uptime_ns")
        require(event["phase"] == phase, "phases")
        stamps.append(number(event["uptime_ns"]))
    background, enable, port, online, closed, window_exit, archive = stamps
    bound = number(binding["bound_ns"])
    require(
        background
        < enable
        < number(reg["registered_ns"])
        < port
        < bound
        < online
        < closed
        < window_exit
        < archive
        < number(result["ended_ns"])
        < number(reg["expires_ns"]),
        "supervision_clock",
    )
    require(result["ended_ns"] < number(release["ns"]), "release_clock")
    if native["edges"]:
        require(
            bound < number(native["edges"][0]["ns"]) <= number(native["edges"][-1]["ns"]) < window_exit, "edge_seal"
        )
