"""Cockpit wire protocol v1: the only shapes that cross between the browser, the gateway and the station bridge.

Standard library only (policy role). Commands are validated against exact field sets: unknown, missing or mistyped
fields, out-of-range values, a foreign session token, a reused cmd_id, a command addressed to another item and a frame
that is unknown, from another item or too old are all rejected with a reason before anything moves.
Observations are checked against an exact whitelist before they leave the gateway (0001 B3): no score, no truth,
no remaining-count, no "correct" hint can be added without failing check_obs.
"""

import math
import re

VERSION = 1
OUTLETS = ("A", "B", "C", "D", "Q")  # Q = quarantine; always offered together, never filtered by the gateway
ARMS = ("left", "right")
CAMERAS = ("top", "closeup", "overview", "left_wrist", "right_wrist", "scan_bottom", "scan_side")
FRAME_MAX_AGE_S = 1.0  # sim seconds between the frame the operator saw and the command arriving
CMD_ID = re.compile(r"[A-Za-z0-9_-]{8,64}")
TOKEN = re.compile(r"[0-9a-f]{32}")


def _num(lo, hi):
    return ("num", lo, hi)


def _int(lo, hi):
    return ("int", lo, hi)


def _one(*choices):
    return ("one", choices)


# skill -> exact argument schema. Every skill is offered in every state; the bridge refuses only for physical or
# timing reasons (unreachable, nothing held, busy arm, emergency stop), never because a choice is "wrong".
SKILLS = {
    "pick": {"cam": _one("top"), "u": _num(0.0, 1.0), "v": _num(0.0, 1.0), "yaw_deg": _num(-90.0, 90.0)},
    "pick_aligned": {"cam": _one("top"), "u": _num(0.0, 1.0), "v": _num(0.0, 1.0)},
    "release": {},
    "scan": {"yaw_deg": _one(-90, 0, 90, 180)},  # tool yaw at the scan pose: the side camera sees another face
    "place": {"arm": _one(*ARMS), "outlet": _one(*OUTLETS)},
    "handover": {},
    "grip": {"opening_mm": _num(0.0, 140.0)},
    "rotate": {"deg": _one(-90, 90)},
    "flip": {},
    "jog": {"arm": _one(*ARMS), "dx_mm": _num(-50.0, 50.0), "dy_mm": _num(-50.0, 50.0), "dz_mm": _num(-50.0, 50.0)},
    "home": {"arm": _one(*ARMS)},
    "item_done": {},
    "estop": {},
    "start": {},  # standby only: let the infeed bring the first parcel
    "reset": {},
}
IMMEDIATE = {"estop", "start"}  # handled at once, never refused for a stale view (estop also interrupts)
ENVELOPE = {"v", "session", "cmd_id", "item_seq", "frame_id", "skill", "args", "client_ms"}

RECEIPT_STATUS = ("rejected", "queued", "running", "done", "failed", "dropped")


def _check_value(spec, x):
    kind = spec[0]
    if kind == "one":
        return x in spec[1] and type(x) is not bool
    if type(x) is bool or not isinstance(x, int | float) or not math.isfinite(x):
        return False
    if kind == "int" and not isinstance(x, int):
        return False
    return spec[1] <= x <= spec[2]


def parse_command(obj, *, session, item_seq, frames, now_sim, seen):
    """Return (cmd, None) or (None, reason). `frames` maps frame_id -> (item_seq, t_sim) for frames actually sent;
    `seen` is the set of cmd_ids already received this session (any outcome). Order of checks: shape first, then
    identity, then time, so a malformed message never reaches the replay or staleness logic."""
    if not isinstance(obj, dict):
        return None, "not_object"
    extra, missing = set(obj) - ENVELOPE, ENVELOPE - set(obj)
    if extra:
        return None, "unknown_field:" + ",".join(sorted(extra))
    if missing:
        return None, "missing_field:" + ",".join(sorted(missing))
    if obj["v"] != VERSION or type(obj["v"]) is not int:
        return None, "bad_version"
    if not isinstance(obj["session"], str) or obj["session"] != session:
        return None, "bad_session"
    if not isinstance(obj["cmd_id"], str) or not CMD_ID.fullmatch(obj["cmd_id"]):
        return None, "bad_type:cmd_id"
    for k in ("item_seq", "frame_id", "client_ms"):
        if type(obj[k]) is not int or obj[k] < 0:
            return None, "bad_type:" + k
    skill = obj["skill"]
    if not isinstance(skill, str) or skill not in SKILLS:
        return None, "unknown_skill"
    args, schema = obj["args"], SKILLS[skill]
    if not isinstance(args, dict):
        return None, "bad_type:args"
    if set(args) - set(schema):
        return None, "unknown_field:args." + ",".join(sorted(set(args) - set(schema)))
    if set(schema) - set(args):
        return None, "missing_field:args." + ",".join(sorted(set(schema) - set(args)))
    for k, spec in schema.items():
        if not _check_value(spec, args[k]):
            return None, "out_of_range:args." + k
    if obj["cmd_id"] in seen:
        return None, "duplicate"
    if skill not in IMMEDIATE:  # an emergency stop is never refused for a stale view
        if obj["item_seq"] != item_seq:
            return None, "wrong_item"
        f = frames.get(obj["frame_id"])
        if f is None:
            return None, "unknown_frame"
        if f[0] != item_seq:
            return None, "frame_from_other_item"
        if now_sim - f[1] > FRAME_MAX_AGE_S:
            return None, "stale_frame"
    return {k: obj[k] for k in ENVELOPE}, None


# Observation whitelist. Leaves are types; dicts are exact key sets; one-element lists are homogeneous lists.
_STR, _NUM, _INT, _BOOL = str, float, int, bool
_SCAN = {"frame_id": _INT, "item_seq": _INT, "camera": _STR, "status": _STR, "texts": [_STR], "t_sim": _NUM}
_RECEIPT = {
    "seq": _INT,
    "cmd_id": _STR,
    "item_seq": _INT,
    "skill": _STR,
    "status": _STR,
    "reason": _STR,
    "step": _INT,
    "t_sim": _NUM,
}
OBS = {
    "v": _INT,
    "session": _STR,  # echoes the challenge so a stale tab can tell it is talking to a restarted gateway
    "source": _STR,
    "clock": _STR,
    "running": _BOOL,
    "paused": _BOOL,
    "estop": _BOOL,
    "standby": _BOOL,  # waiting for the operator's start before the infeed runs
    "step": _INT,
    "t_sim": _NUM,
    "lag_ms": _NUM,
    "frame_id": _INT,
    "frame_t_sim": _NUM,
    "item_seq": _INT,
    "item_open": _BOOL,
    "item_t": _NUM,
    "belt": {"state": _STR, "speed": [_NUM]},
    "proximity": {"eye_z1": _BOOL, "eye_z2": _BOOL, "eye_stop": _BOOL},
    "vacuum_kpa": [_NUM],
    "finger_opening_mm": _NUM,
    "grip_force_n": _NUM,
    "support": {"enabled": _BOOL, "stage": _STR, "position_mm": [_NUM], "loads_n": [_NUM]},
    "arms": {"left": _STR, "right": _STR},
    "busy": _BOOL,
    "alarms": [_STR],  # sensor-only: drop_left, drop_right, vacuum_low
    "queue": [_STR],
    "receipts": [_RECEIPT],
    "scans": [_SCAN],
    "prior_codes": [_STR],
    "routes": {"table": {}, "outlets": [_STR]},
}


def check_obs(obs, schema=OBS, path="obs"):
    """Raise ValueError unless `obs` matches the whitelist exactly (keys, nesting and leaf types)."""
    if isinstance(schema, dict):
        if not isinstance(obs, dict):
            raise ValueError(f"{path}: expected object")
        if not schema:  # free-form string->string map (the public route table)
            if not all(isinstance(k, str) and isinstance(x, str) for k, x in obs.items()):
                raise ValueError(f"{path}: expected string map")
            return
        if set(obs) != set(schema):
            raise ValueError(f"{path}: keys {sorted(set(obs) ^ set(schema))} differ from the whitelist")
        for k, s in schema.items():
            check_obs(obs[k], s, f"{path}.{k}")
    elif isinstance(schema, list):
        if not isinstance(obs, list):
            raise ValueError(f"{path}: expected list")
        for i, x in enumerate(obs):
            check_obs(x, schema[0], f"{path}[{i}]")
    elif schema is float:
        if type(obs) not in (int, float) or not math.isfinite(obs):
            raise ValueError(f"{path}: expected finite number")
    elif type(obs) is not schema:
        raise ValueError(f"{path}: expected {schema.__name__}")
