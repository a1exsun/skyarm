"""Script-baseline routing. The table is a separate public file; the decoder never receives it."""

import json


def load(path):
    return json.loads(open(path, encoding="utf-8").read())


def route(merged, table):
    """Exit for a merged read, or ("quarantine", reason). Never infers a number the decoder did not report."""
    if merged["status"] != "ok":
        return "quarantine", merged["status"]
    exit_ = table.get(merged["texts"][0])
    return (exit_, "routed") if exit_ else ("quarantine", "unknown_route")
