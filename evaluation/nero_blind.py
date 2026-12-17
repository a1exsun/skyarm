"""Offline NERO development protocol. No generator, plant, operator or formal grading imports."""

import hashlib
import json
import re

RULES_SHA256 = "94a48df244d9a583f89ebb591eb19089c01b0a897c902d0133b83f11d7041e41"
VERSION = "nero-dev-v1"
LANES = "ABCDQ"
KINDS = ("normal", "wrong", "reject", "blank", "conflict", "unlisted", "repeat")


def check(ok):
    if not ok:
        raise ValueError("invalid development record")


def sha(data):
    return hashlib.sha256(data).hexdigest()


def digest(value):
    return sha(json.dumps(value, sort_keys=True, separators=(",", ":"), allow_nan=False).encode())


def token(value, n=64):
    return type(value) is str and len(value) == n and re.fullmatch("[0-9a-f]+", value) is not None


def code(value):
    return type(value) is str and re.fullmatch("SA[0-9]{8}", value) is not None


def routes(raw):
    check(type(raw) is bytes and sha(raw) == RULES_SHA256)
    return dict(re.findall(r"^(SA[0-9]{8}) ([A-D])$", raw.decode(), re.M))


def route(table, texts, prior_reads):
    """Prior rows are completed, different items only. Repeated shots stay in texts."""
    unique = set(texts)
    if len(unique) != 1:
        return "Q"
    text = next(iter(unique))
    if not code(text) or any(text in row for row in prior_reads):
        return "Q"
    return table.get(text, "Q")


def _domain(table, candidates, quotas):
    check(type(candidates) is list and candidates and type(quotas) is dict and quotas and quotas.keys() <= set(KINDS))
    groups = {k: [] for k in quotas}
    ids = set()
    for c in candidates:
        check(type(c) is dict and c.keys() == {"kind", "fixtures", "texts"})
        kind, fixtures, texts = c["kind"], c["fixtures"], c["texts"]
        check(kind in groups and type(fixtures) is list and len(fixtures) == 1 + (kind == "repeat"))
        for key in fixtures:
            check(token(key) and key not in ids)
            ids.add(key)
        check(type(texts) is list and all(code(t) for t in texts) and texts == sorted(set(texts)))
        check(len(texts) == {"conflict": 2, "blank": 0}.get(kind, 1))
        if len(texts) == 1:
            check((texts[0] in table) == (kind != "unlisted"))
        groups[kind].append(c)
    for kind, n in quotas.items():
        check(type(n) is int and 1 <= n <= len(groups[kind]))
    return groups


def freeze(commit, rules, candidates, quotas):
    """Pin the private domain before receiving randomness. Return commitments only."""
    check(token(commit, 40))
    _domain(routes(rules), candidates, quotas)
    return dict(
        version=VERSION,
        commit=commit,
        rules_sha256=RULES_SHA256,
        domain_sha256=digest(candidates),
        quotas=dict(quotas),
        total=sum(quotas.values()) + quotas.get("repeat", 0),
    )


def _draw(plan, seed, candidates, rules, version=VERSION):
    check(type(seed) is bytes and len(seed) == 32)
    check(plan == dict(freeze(plan["commit"], rules, candidates, plan["quotas"]), version=version))
    groups = _domain(routes(rules), candidates, plan["quotas"])

    def rank(tag, c):
        return sha(seed + digest([plan, tag, c]).encode())

    blocks = []
    for kind, n in plan["quotas"].items():
        blocks.extend(sorted(groups[kind], key=lambda c: rank("sample", c))[:n])
    return [(c, i) for c in sorted(blocks, key=lambda c: rank("order", c)) for i in range(len(c["fixtures"]))]


class Ledger:
    """Private custodian state. Persist each transition by exclusive compare-and-append before dispatch."""

    version = VERSION

    def __init__(self, append_once=None):
        self.entries = {}
        self.append_once = append_once

    def _append(self, key, event):
        log = self.entries.setdefault(key, [])
        if self.append_once is not None:
            check(
                self.append_once(
                    key, len(log), digest(log), json.dumps(event, sort_keys=True, separators=(",", ":")).encode()
                )
                is True
            )
        log.append(event)
        return digest(log)

    def reserve(self, plan):
        key = plan["commit"]
        check(key not in self.entries and token(key, 40) and plan["version"] == self.version)
        return self._append(key, dict(freeze=digest(plan), total=plan["total"]))

    def start(self, plan, seed, candidates, rules):
        log = self.entries[plan["commit"]]
        check(len(log) == 1 and log[0]["freeze"] == digest(plan))
        self._append(plan["commit"], dict(running=True))
        order = _draw(plan, seed, candidates, rules, self.version)
        return self._append(
            plan["commit"],
            dict(seed_sha256=sha(plan["commit"].encode() + seed), order_sha256=sha(seed + digest(order).encode())),
        )

    def begin(self, commit, head):
        log = self.entries[commit]
        check(len(log) >= 3 and head == digest(log) and "sealed" not in log[-1] and "started" not in log[-1])
        index = sum("status" in e for e in log)
        check(index < log[0]["total"])
        return self._append(commit, dict(previous=head, started=index))

    def fixture(self, plan, head, seed, candidates, rules):
        """Only the trusted scene builder may resolve this private key. No gateway access."""
        log = self.entries[plan["commit"]]
        check(digest(log) == head and "started" in log[-1] and log[0]["freeze"] == digest(plan))
        order = _draw(plan, seed, candidates, rules, self.version)
        check(log[2]["order_sha256"] == sha(seed + digest(order).encode()))
        case, index = order[log[-1]["started"]]
        return case["fixtures"][index]

    def record(self, commit, head, status, evidence=None):
        log = self.entries[commit]
        check(len(log) >= 3 and head == digest(log) and "sealed" not in log[-1])
        check(sum("status" in e for e in log) < log[0]["total"] and status in ("failed", "not_started", "completed"))
        check(("started" in log[-1]) == (status != "not_started"))
        check((status == "completed") == (evidence is not None))
        return self._append(commit, dict(previous=head, status=status, evidence_sha256=digest(evidence)))

    def close_batch(self, commit, head):
        log = self.entries[commit]
        check(len(log) >= 3 and head == digest(log) and "sealed" not in log[-1])
        if "started" in log[-1]:
            head = self.record(commit, head, "failed")
        while sum("status" in e for e in log) < log[0]["total"]:
            head = self.record(commit, head, "not_started")
        return self._append(commit, dict(previous=head, sealed=True))

    def _verified(self, plan, seed, candidates, rules, records, pinned_head):
        """Recompute the full draw and chain only after final seal. Never output seed or private cases."""
        log = self.entries[plan["commit"]]
        check(digest(log) == pinned_head and log[-1].get("sealed") is True)
        entries = [e for e in log if "status" in e]
        check(len(records) == plan["total"] == len(entries))
        rebuilt = type(self)()
        rebuilt.reserve(plan)
        head = rebuilt.start(plan, seed, candidates, rules)
        for entry, row in zip(entries, records, strict=True):
            if entry["status"] != "not_started":
                head = rebuilt.begin(plan["commit"], head)
            head = rebuilt.record(plan["commit"], head, entry["status"], row)
        check(rebuilt.close_batch(plan["commit"], head) == pinned_head)
        return entries

    def reveal(self, plan, seed, candidates, rules, records, pinned_head):
        entries = self._verified(plan, seed, candidates, rules, records, pinned_head)
        table = routes(rules)
        rows = []
        prior = []
        for (case, index), entry, row in zip(
            _draw(plan, seed, candidates, rules, self.version), entries, records, strict=True
        ):
            if index == 0:
                prior = []
            if row is None:
                rows.append(dict(status=entry["status"], kind=_kind(case, index), correct=False))
                prior.append([])
                continue
            result = _score(table, case, index, row, prior)
            if index and (not rows[-1].get("read_match") or not result["observable"]):
                result.update(correct=False, observable=False)
            rows.append(result)
            prior.append(row["public_reads"])
        return dict(
            total=len(rows), rows=rows, correct=sum(r["correct"] for r in rows), formal=False, operator="unverified"
        )


def _kind(case, index):
    return "repeat_first" if case["kind"] == "repeat" and index == 0 else case["kind"]


def _vector(values):
    check(type(values) is list and len(values) == 5 and all(type(n) is int and n >= 0 for n in values))
    return values


def _physical(p):
    """Use independent J02 contact columns in ABCDQ order. Never infer arrival from lane."""
    counts = _vector(p["support_steps"])
    settle, stop = _vector(p["settle"]), _vector(p["stop"])
    check(all(a + b <= n for a, b, n in zip(settle, stop, counts, strict=True)))
    lanes = [i for i, n in enumerate(counts) if n]
    if len(lanes) != 1:
        return None, False
    i = lanes[0]
    for key in ("travel_mm", "end_m_s", "full_mm"):
        check(type(p[key]) in (int, float))
    valid = (
        settle[i] == stop[i] == 250
        and 290 <= p["travel_mm"] <= 310
        and 0 <= p["end_m_s"] <= 0.01
        and 0 <= p["full_mm"] <= 1
        and p["error"] is None
        and type(p["bad_rows"]) is type(p["unexpected"]) is int
        and p["bad_rows"] == p["unexpected"] == 0
    )
    return LANES[i], valid


def _score(table, case, index, row, prior):
    check(
        type(row) is dict
        and row.keys() == set("fixture_sha256 rules_sha256 source requested prior_reads public_reads physical".split())
    )
    check(row["fixture_sha256"] == case["fixtures"][index] and row["rules_sha256"] == RULES_SHA256)
    check(row["source"] in ("script", "human", "skydive", "unverified"))
    check(row["prior_reads"] == prior)
    requested = row["requested"]
    check(requested in tuple(LANES))
    texts = case["texts"]
    p = row["physical"]
    reject = case["kind"] == "reject"
    seen = p["seen"]
    check(type(seen) is list)
    reasons = ["none"] if not texts else ["conflict"] if len(texts) > 1 else []
    check(type(row["public_reads"]) is list and all(code(t) for t in row["public_reads"]))
    match = (
        len(seen) == (1 if reject else 2)
        and row["public_reads"] == texts
        and all(
            type(s) is dict
            and sorted(s["texts"]) == texts
            and s["associated"] == (texts if len(texts) == 1 else [])
            and s["reasons"] == reasons
            for s in seen
        )
    )
    expected = route(table, texts, prior)
    observable = index == 0 or prior == [texts]
    warnings = p["warnings"]
    clean = type(warnings) is list and bool(warnings) and all(type(w) is int and w == 0 for w in warnings)
    safe_stop = (
        reject
        and match
        and type(p["error"]) is list
        and len(p["error"]) == 2
        and p["error"][1] == "invalid pair or point"
        and p.get("tail") == 250
        and p["point"] == [0, 0]
        and clean
    )
    actual, moved = (None, False) if p["error"] is not None else _physical(p)
    valid = match and observable and moved and clean and requested == actual == p["lane"]
    kind = _kind(case, index)
    return dict(
        status="completed",
        kind=kind,
        declared_source=row["source"],
        read_match=match,
        observable=observable,
        actual=actual,
        requested=requested,
        physical_delivery=moved,
        wrong_lane=actual is not None and actual != expected,
        deliberate_wrong=kind == "wrong" and valid and requested != "Q" and requested != expected,
        safe_stop=bool(safe_stop),
        correct=valid and actual == expected and kind not in ("wrong", "reject"),
    )
