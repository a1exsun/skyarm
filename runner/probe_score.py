"""Offline scorer for one capability probe run folder (runner/out/probe-*/events.jsonl from cockpit/probe.py).

Usage: python3 -I runner/probe_score.py RUN_DIR [--json]
Prints, per capability: attempted, succeeded, error, time from the task appearing to the scored event.
Ground truth is only the geometry the page logged with each event; nothing else is consulted.
"""

import json
import math
import sys
from pathlib import Path

LANE_W = 1000  # cockpit/probe.js LANE.w
POINTER = {"pointerdown", "pointerup", "click", "dblclick", "contextmenu"}


def miss(row, task):
    return round(math.hypot(row["x"] - task["tx"], row["y"] - task["ty"]), 1)


def result(attempted, succeeded=False, error=None, time_s=None, **detail):
    return dict(attempted=attempted, succeeded=bool(attempted and succeeded), error=error, time_s=time_s) | detail


def score(rows):
    shows = {r["task"]: r for r in rows if r["type"] == "show"}
    out = {}

    def since(task, row):
        return round((row["t"] - shows[task]["t"]) / 1000, 2) if row else None

    for task_id, task in shows.items():
        kind = task_id.split("-")[0]
        mine = [r for r in rows if r.get("task") == task_id and r["type"] != "show"]
        touched = any(r["type"] in POINTER | {"keydown", "input", "wheel"} for r in mine)
        if kind in ("click", "double", "right", "move"):
            scored = {"click": "click", "move": "click", "double": "dblclick", "right": "contextmenu"}[kind]
            hit = next((r for r in mine if r["type"] == scored), None)
            name = {"click": f"click_{task['size']}px", "move": f"moving_{task.get('speed')}mps"}.get(kind, kind)
            if hit is None:
                out[name] = result(touched, clicks=sum(r["type"] == "click" for r in mine))
                continue
            err = miss(hit, hit)  # the row carries the target centre at its own time stamp
            extra = {}
            if kind == "move":
                along = (hit["x"] - hit["tx"] + LANE_W / 2) % LANE_W - LANE_W / 2
                extra = dict(along_px=round(along, 1), lag_ms=round(-along / hit["v"] * 1000))
            out[name] = result(True, err <= task["size"] / 2, err, since(task_id, hit), trusted=hit["trusted"], **extra)
        elif kind == "drag":
            down = next((r for r in mine if r["type"] == "pointerdown"), None)
            up = down and next((r for r in mine if r["type"] == "pointerup" and r["t"] >= down["t"]), None)
            if not up:
                out["drag"] = result(touched)
                continue
            grabbed = math.hypot(down["x"] - task["ax"], down["y"] - task["ay"]) <= 20
            end = (task["ax"] + up["x"] - down["x"], task["ay"] + up["y"] - down["y"])
            err = round(math.hypot(end[0] - task["tx"], end[1] - task["ty"]), 1)
            out["drag"] = result(
                True, grabbed and err <= task["size"] / 2, err, since(task_id, up), start=[down["x"], down["y"]],
                end=[up["x"], up["y"]], grabbed=grabbed, moves=sum(r["type"] == "pointermove" for r in mine),
            )  # fmt: skip
        elif kind == "line":
            pairs = [
                (d, next((u for u in mine if u["type"] == "pointerup" and u["t"] >= d["t"]), None))
                for d in mine
                if d["type"] == "pointerdown"
            ]
            pairs = [(d, u) for d, u in pairs if u and math.hypot(u["x"] - d["x"], u["y"] - d["y"]) > 10]
            if not pairs:
                out["grasp_line"] = result(touched)
                continue
            d, u = pairs[0]
            dx, dy = u["x"] - d["x"], u["y"] - d["y"]
            angle = math.degrees(math.atan2(-dy, dx))  # screen y points down; the page rotates the parcel by -angle
            angle_err = abs((angle - task["angle"] + 90) % 180 - 90)
            offset = abs(dx * (task["ty"] - d["y"]) - dy * (task["tx"] - d["x"])) / math.hypot(dx, dy)
            out["grasp_line"] = result(
                True, angle_err <= 10 and offset <= 20, round(angle_err, 1), since(task_id, u), start=[d["x"], d["y"]],
                end=[u["x"], u["y"]], angle_deg=round(angle % 180, 1), centre_offset_px=round(offset, 1),
            )  # fmt: skip
        elif kind == "scroll":
            target = next(r["target"] for r in rows if r["type"] == "show_list")
            picked = next((r for r in mine if r["type"] == "click" and "value" in r and r.get("id") != "skip"), None)
            scrolls = sum(r["type"] in ("wheel", "scroll") for r in mine)
            out["scroll_find"] = result(
                touched or scrolls > 0, bool(picked) and picked["value"] == target, None,
                since(task_id, picked), scroll_events=scrolls, picked=picked["value"] if picked else None,
            )  # fmt: skip
        elif kind == "key":
            down = [r for r in mine if r["type"] == "keydown"]
            out[f"key_{task['key']}"] = result(
                bool(down), bool(down) and down[0]["key"] == task["key"], None,
                since(task_id, down[0] if down else None), pressed=[r["key"] for r in down],
                trusted=bool(down) and down[0]["trusted"],
            )  # fmt: skip
        elif kind in ("type", "read"):
            expected = task["texts"] if kind == "type" else [r["text"] for r in task["rows"]]
            ids = (
                [f"type-{i}" for i in range(len(expected))]
                if kind == "type"
                else [f"read-{r['size']}" for r in task["rows"]]
            )
            for field, want in zip(ids, expected, strict=True):
                typed = [r for r in rows if r.get("task") == field and r["type"] in ("input", "compositionend")]
                got = typed[-1]["value"] if typed else None
                same = got is not None and got.strip().upper() == want.upper() if kind == "read" else got == want
                name = f"type_{want}" if kind == "type" else f"read_{field.split('-')[1]}px"
                out[name] = result(
                    bool(typed), same, None, since(task_id, typed[-1] if typed else None), got=got,
                    keydowns=sum(r["type"] == "keydown" and r.get("task") == field for r in rows),
                )  # fmt: skip
    return out


def stations(rows):
    marks = [r for r in rows if r["type"] in ("station", "end")]
    skipped = {r["station"] for r in rows if r["type"] == "skip"}
    return [
        dict(station=a["station"], seconds=round((b["t"] - a["t"]) / 1000, 1), skipped=a["station"] in skipped)
        for a, b in zip(marks, marks[1:], strict=False)
        if a["type"] == "station"
    ]


def load(run):
    rows = [json.loads(line) for line in (Path(run) / "events.jsonl").read_text(encoding="utf-8").splitlines()]
    head = json.loads((Path(run) / "run.json").read_text())
    return head, rows


def report(run):
    head, rows = load(run)
    caps = score(rows)
    marks = [r["t"] for r in rows if r["type"] in ("station", "end")]
    return dict(
        run=head["run"],
        prompt_sha256=head["prompt_sha256"],
        loads=sum(r["type"] == "load" for r in rows),
        ended=any(r["type"] == "end" for r in rows),
        events=len(rows),
        untrusted=sum(r.get("trusted") is False for r in rows),
        seconds=round((marks[-1] - marks[0]) / 1000, 1) if marks else None,
        capabilities=caps,
        stations=stations(rows),
    )


def main(argv):
    if len(argv) not in (1, 2) or argv[1:] not in ([], ["--json"]):
        raise SystemExit(__doc__)
    rep = report(argv[0])
    if argv[1:]:
        print(json.dumps(rep, ensure_ascii=False, indent=1))
        return
    print(f"{rep['run']}  prompt {rep['prompt_sha256'][:12]}  {rep['events']} events, {rep['untrusted']} untrusted")
    print(f"page loads {rep['loads']}, reached end {rep['ended']}, {rep['seconds']} s station 1 to end\n")
    print(f"{'capability':<22}{'attempted':<11}{'succeeded':<11}{'error':>8}{'time s':>9}  detail")
    for name, r in rep["capabilities"].items():
        detail = {k: v for k, v in r.items() if k not in ("attempted", "succeeded", "error", "time_s")}
        err = "" if r["error"] is None else r["error"]
        t = "" if r["time_s"] is None else r["time_s"]
        print(f"{name:<22}{str(r['attempted']):<11}{str(r['succeeded']):<11}{err!s:>8}{t!s:>9}  "
              f"{json.dumps(detail, ensure_ascii=False)}")  # fmt: skip
    caps = rep["capabilities"].values()
    print(f"\n{sum(r['succeeded'] for r in caps)}/{len(rep['capabilities'])} succeeded, "
          f"{sum(r['attempted'] for r in caps)} attempted")  # fmt: skip
    for s in rep["stations"]:
        print(f"station {s['station']:<8}{s['seconds']:>7} s{'  skipped' if s['skipped'] else ''}")


if __name__ == "__main__":
    main(sys.argv[1:])
