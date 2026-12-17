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


def require(condition, reason):
    if not condition:
        raise ValueError(reason)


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
