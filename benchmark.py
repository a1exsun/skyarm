import argparse
import json
import statistics
from pathlib import Path
from time import perf_counter

from expected import EXPECTED
from qwen_policy import MODEL, REV, SHA, Qwen
from station import BIN, CASES, run
from vision import baseline


def elapsed(start):
    return round((perf_counter() - start) * 1000, 3)


def measure(policy, parcel):
    calls = []

    def logged(views, allowed):
        entry = {"allowed": allowed, "valid": False}
        calls.append(entry)
        start = perf_counter()
        try:
            reply = policy(views, allowed)
            if (
                isinstance(reply, dict)
                and set(reply) == {"skill"}
                and reply["skill"] in allowed
            ):
                entry.update(skill=reply["skill"], valid=True)
            return reply
        except Exception as exc:
            entry["error"] = type(exc).__name__
            raise
        finally:
            entry["ms"] = elapsed(start)

    start = perf_counter()
    trace = run(parcel, logged)
    return trace, {
        "ms": elapsed(start),
        "calls": calls,
        "result": trace["result"],
        "reason": trace["reason"],
    }


def passed(row, expected):
    ok = expected in ("传送带 A", "货位 B3")
    return (
        bool(row["calls"])
        and all(c["valid"] for c in row["calls"])
        and (row["result"], row["reason"])
        == ((expected, "正常") if ok else (BIN, expected))
    )


def stats(samples):
    return {
        "n": len(samples),
        "median_ms": statistics.median(samples),
        "max_ms": max(samples),
        "mean_ms": round(statistics.mean(samples), 3),
    }


def evaluate(policy):
    data, rows = {}, {}
    for name, p in CASES.items():
        trace, row = measure(policy, p)
        row["pass"] = passed(row, EXPECTED[name])
        print(name, row, flush=True)
        data[name] = trace
        rows[name] = row
    calls = [c for row in rows.values() for c in row["calls"]]
    summary = {
        "passed": sum(r["pass"] for r in rows.values()),
        "episodes": stats([r["ms"] for r in rows.values()]),
        "decisions": stats([c["ms"] for c in calls]),
        "valid": sum(c["valid"] for c in calls),
        "forced": sum(len(c["allowed"]) == 1 for c in calls),
    }
    print(summary, flush=True)
    return data, {"summary": summary, "rows": rows}


def replay(data, report):
    # Store each PNG only once in the portable artifact.
    images = {}
    for name, trace in data.items():
        for step in trace["steps"]:
            step["images"] = {
                k: images.setdefault(v, len(images)) for k, v in step["images"].items()
            }
        row = report["qwen"]["rows"][name]
        base = report["baseline"]["rows"][name]
        trace["audit"] = (
            "通过" if row["pass"] else "失败"
        ) + f" · 模型闭环 {row['ms']:.1f} ms · 基线 {base['ms']:.1f} ms"
        trace["audit"] += " ｜ " + " → ".join(
            f"{c.get('skill', '拒绝')} ({c['ms']:.0f} ms)" for c in row["calls"]
        )
    script = "const png=" + json.dumps(list(images)) + ";\nconst data="
    page = Path(__file__).with_name("player.html").read_text()
    return (
        page.replace("const data=", script)
        .replace(".src=s.images[key]", ".src=png[s.images[key]]")
        .replace("<nav>", '<p id="audit"></p><nav>')
        .replace("steps=r.steps", "steps=r.steps; el('audit').textContent=r.audit")
        .replace("@MODE@", "Qwen2.5-VL-3B · MLX 4bit 实测回放")
        .replace("@DATA@", json.dumps(data, ensure_ascii=False))
    )


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--initial", action="store_true")
    args = parser.parse_args()
    _, base = evaluate(baseline)
    start = perf_counter()
    model = Qwen("out/qwen", initial=args.initial)
    init = elapsed(start)
    data, qwen = evaluate(model)
    report = {
        "model": MODEL,
        "revision": REV,
        "sha256": SHA,
        "init_ms": init,
        "baseline": base,
        "qwen": qwen,
    }
    destination = Path("out/initial" if args.initial else "out/benchmark")
    destination.mkdir(parents=True, exist_ok=True)
    (destination / "metrics.json").write_text(
        json.dumps(report, ensure_ascii=False, indent=2)
    )
    (destination / "index.html").write_text(replay(data, report))
