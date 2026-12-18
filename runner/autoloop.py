"""Unattended Skydive test loop on the second Mac: desk batches, Skydive started and kept going by voice, grades summarised.

  sim/.venv/bin/python -m runner.autoloop [--items 6] [--idle 90] [--batches 0]

Launch it once, in a terminal Orca opened on the second Mac. Orca holds Accessibility, and runner/skyctl.swift needs it to read
and choose Skydive's own menus. Skydive ignores synthetic key presses in its launcher, so its input is voice: Session >
Start Voice, then `say` plays the frozen prompt through the speakers.

Each batch fast-forwards to the 'live' branch, starts runner.desk with a new seed and starts Skydive with
runner/skydive_mixed_prompt.txt. When no desk command arrives for --idle seconds while a parcel is up, it says the fixed
line 继续. After two such nudges with no command in between, it stops Skydive and speaks the full prompt again. When the
desk exits, it stops Skydive and summarises each item's grade.json and history.json. Everything lands in
runner/out/autoloop/: autoloop.log (events), batches.jsonl (one record per batch), summary.json (rolling totals).
"""

import hashlib
import json
import os
import re
import subprocess
import sys
import time
import urllib.error
import urllib.request
from collections import Counter
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "runner/out/autoloop"
DESK = ROOT / "runner/out/desk"
PROMPT = ROOT / "runner/skydive_mixed_prompt.txt"
NUDGE = "继续"
STATE = "http://127.0.0.1:8790/state.json"
POLL = 2.0  # s between desk polls
LOOK = 10.0  # s between reads of Skydive's own status
WAIT = 20.0  # s of silence after which a Skydive that shows it is waiting for input gets nudged: it ends most turns
# after a few commands, and a longer wait spent half of each item idle
GRIP = 0.5  # N; a peak gripper force above this counts as holding something
FIRST_SEED = 5000
# Skydive pauses at usage checkpoints, e.g. "Paused · 50% of weekly limit left" with a Continue button. Continuing
# spends the plan's included quota, so the loop presses Continue only while some quota is left. Any other text about
# limits, usage or credits means wait; the loop never presses anything near it.
PAUSED = re.compile(r"Paused · ([1-9]\d*)% of \w+ limit left")
LIMIT = re.compile(r"limit|credit|usage|额度|上限|用量", re.I)
# An informational banner ("Weekly limit · 40% left", closed by "Dismiss usage notice") only reports quota; with some
# left and no word about pausing, reaching or buying, the loop carries on with its voice nudges and presses nothing.
NOTICE = re.compile(r"\w+ limit · ([1-9]\d*)% left")
BLOCKING = re.compile(r"paused|reached|credit|purchase|upgrade|buy|额度|购买|升级", re.I)
# Any text about credits, "Using credits" included, may mean paid use beyond the plan: the loop stops Skydive and the
# desk and ends for good (coordinator, 2026-12-19 07:28, after "Using credits" showed at 05:17).
CREDIT = re.compile(r"credit", re.I)


class Halt(Exception):
    """Skydive showed a credits text; the loop must end."""


def log(event, **fields):
    line = json.dumps(dict(t=time.strftime("%Y-%m-%dT%H:%M:%S"), event=event, **fields), ensure_ascii=False)
    with open(OUT / "autoloop.log", "a", encoding="utf-8") as f:
        f.write(line + "\n")


class Watch:
    """Idle detection over desk states. feed() answers "nudge", "restart" or None, and keeps each item's peak
    gripper force per arm. Silence counts after `idle` seconds, or after WAIT when Skydive shows it has ended its
    turn and waits for input."""

    def __init__(self, idle):
        self.idle = idle
        self.key = None
        self.since = None
        self.nudges = 0
        self.forces = {}  # item seed -> {arm: peak N}

    def feed(self, state, now, waiting=False):
        if state is None:  # no parcel up (between items, or the desk is gone): nothing to wait for
            self.since = None
            return None
        item = state.get("item")
        peak = self.forces.setdefault(item, {})
        for side, arm in state.get("arms", {}).items():
            peak[side] = max(peak.get(side, 0.0), min(arm.get("finger_n", [0.0])))  # a squeeze needs both fingers
        # Only Skydive's commands count as activity; a contact stop changes the message but is not Skydive acting.
        key = (item, state["commands"]) if "commands" in state else (item, tuple(state.get("history", ())))
        if key != self.key:
            if self.key is not None and key[0] == self.key[0]:
                self.nudges = 0  # Skydive did something on this parcel
            self.key, self.since = key, now
            return None
        if self.since is None:
            self.since = now
        if now - self.since < (WAIT if waiting else self.idle):
            return None
        self.since = now
        self.nudges += 1
        return "restart" if self.nudges > 2 else "nudge"


def summarise(records):
    """One batch from its items: each record holds grade (grade.json), history (history.json) and forces (peak N)."""
    # ab_*: parcels coded A or B; q_*: parcels whose rules give Q. A correct Q shows nothing was read, so the two are
    # kept apart.
    s = dict(items=len(records), correct=0, wrong_lane=0, no_lane=0, grader_errors=0, untouched=0, commands=0)
    s |= dict(ab_items=0, ab_correct=0, q_items=0, q_correct=0)
    refusals, stops, peaks = Counter(), Counter(), []
    for r in records:
        grade = r["grade"]
        for line in r.get("history", []):
            if line.startswith("refused: "):
                refusals[line[9:]] += 1
            elif line.startswith("stopped: "):
                stops[line[9:]] += 1
        peaks.append(round(max(r.get("forces", {}).values(), default=0.0), 1))
        if "error" in grade:
            s["grader_errors"] += 1
            continue
        s["commands"] += grade.get("commands", 0)
        s["untouched"] += grade.get("commands", 0) == 0
        kind = "q" if grade.get("expected") == "Q" else "ab"
        s[f"{kind}_items"] += 1
        s[f"{kind}_correct"] += bool(grade.get("correct"))
        if grade.get("correct"):
            s["correct"] += 1
        elif grade.get("actual") is None:
            s["no_lane"] += 1
        else:
            s["wrong_lane"] += 1
    s |= dict(refusals=dict(refusals), stops=dict(stops), peak_force_n=peaks, gripped=sum(p > GRIP for p in peaks))
    return s


def total(batches):
    """Rolling totals over batch summaries."""
    t = dict(batches=len(batches))
    for b in batches:
        for k, v in b.items():
            if k in ("n", "seed", "desk_exit"):
                continue
            if isinstance(v, int) and not isinstance(v, bool):
                t[k] = t.get(k, 0) + v
            elif isinstance(v, dict):
                t[k] = dict(Counter(t.get(k, {})) + Counter(v))
    return t


def line(n, seed, s):
    return (
        f"batch {n} seed {seed}: {s['correct']}/{s['items']} correct (A/B-coded {s.get('ab_correct', 0)}/"
        f"{s.get('ab_items', 0)}, Q-coded {s.get('q_correct', 0)}/{s.get('q_items', 0)}), "
        f"{s['wrong_lane']} wrong lane, "
        f"{s['no_lane']} in no lane, {s['untouched']} untouched, {s['commands']} commands, "
        f"refusals {sum(s['refusals'].values())}, gripped {s['gripped']}, nudges {s.get('nudges', 0)}, "
        f"restarts {s.get('restarts', 0)}"
    )


# --- Remote side effects ------------------------------------------------------------------------------------------


def skyctl(*args):
    run = subprocess.run([str(OUT / "skyctl"), *args], capture_output=True, text=True, timeout=60)
    try:
        return json.loads(run.stdout.strip().splitlines()[-1])
    except (IndexError, ValueError):
        return dict(error=(run.stdout + run.stderr)[-300:])


def speak(text):
    """Play text through the speakers for Skydive's microphone, then put the volume back as it was."""
    before = subprocess.run(["osascript", "-e", "get volume settings"], capture_output=True, text=True).stdout
    volume = re.search(r"output volume:(\d+)", before)
    muted = "output muted:true" in before
    subprocess.run(["osascript", "-e", "set volume output volume 60 without output muted"], check=False)
    subprocess.run(["say", "-v", "Tingting", "-r", "230", text], check=False)
    if volume:
        mute = "with" if muted else "without"
        subprocess.run(["osascript", "-e", f"set volume output volume {volume[1]} {mute} output muted"], check=False)


def listen():
    menu = skyctl("status").get("menu", [])
    if "Show Composer" in menu:
        skyctl("menu", "Show Composer")
        time.sleep(1)
    if "Start Voice" in menu:
        skyctl("menu", "Start Voice")
        time.sleep(3)
    return "Stop Voice" in skyctl("status").get("menu", [])


def start(prompt):
    """A fresh Skydive session given the prompt by voice."""
    status = skyctl("status")
    if not status.get("running"):
        skyctl("open")
        time.sleep(5)
    elif "Stop Skydive" in status.get("menu", []):
        skyctl("menu", "Stop Skydive")
        time.sleep(3)
    heard = listen()
    speak(prompt)
    log("start", listening=heard, prompt_chars=len(prompt))


def nudge():
    heard = listen()
    speak(NUDGE)
    log("nudge", listening=heard, line=NUDGE)


def stop():
    log("stop", **skyctl("menu", "Stop Skydive"))


def waiting(shown):
    """Skydive shows its microphone button, not a running task, while it waits for the next instruction."""
    return any(s.startswith("Mute microphone") for s in shown or [])


def usage(shown):
    """What Skydive's usage texts ask for: "halt" for any text about credits, "continue" at a checkpoint with quota
    left, "wait" for anything else about limits, or None."""
    texts = [s for s in shown or [] if s != "Usage"]  # "Usage" alone is the label of the usage line
    if any(CREDIT.search(s) for s in texts):
        return "halt"
    if any(PAUSED.search(s) for s in texts) and not any(re.search(r"credit|额度", s, re.I) for s in texts):
        return "continue"
    if not any(BLOCKING.search(s) for s in texts):
        texts = [s for s in texts if s != "Dismiss usage notice" and not NOTICE.fullmatch(s)]
    return "wait" if any(LIMIT.search(s) for s in texts) else None


def fetch():
    """The desk's state; None while it serves no parcel; False when no desk answers."""
    try:
        with urllib.request.urlopen(STATE, timeout=3) as r:
            return json.load(r)
    except urllib.error.HTTPError:
        return None
    except OSError:
        return False


def update():
    """Fast-forward to 'live'. True when this script itself changed, so the caller restarts into the new one."""
    head = subprocess.run(["git", "rev-parse", "HEAD"], cwd=ROOT, capture_output=True, text=True).stdout.strip()
    merge = subprocess.run(["git", "merge", "--ff-only", "live"], cwd=ROOT, capture_output=True, text=True)
    new = subprocess.run(["git", "rev-parse", "HEAD"], cwd=ROOT, capture_output=True, text=True).stdout.strip()
    log("update", before=head, after=new, ok=merge.returncode == 0, note=(merge.stdout + merge.stderr)[-200:])
    if new == head:
        return False
    changed = subprocess.run(["git", "diff", "--name-only", head, new], cwd=ROOT, capture_output=True, text=True)
    return "runner/autoloop.py" in changed.stdout.split()


def monitor(alive, watch, counts):
    """Keep Skydive going while the desk runs."""
    looked, shown, waits = 0.0, None, 0  # waits: consecutive status reads in which Skydive waited for input
    while alive():
        state = fetch()
        act = watch.feed(state or None, time.monotonic(), waits >= 2)  # one read can catch a turn mid-change
        if act:
            counts[act + "s"] += 1
            log(act, item=(state or {}).get("item"), idle_s=watch.idle)
            waits = 0
            if act == "nudge":
                nudge()
            else:
                stop()
                start(PROMPT.read_text(encoding="utf-8"))
        if time.monotonic() - looked > LOOK:
            looked = time.monotonic()
            status = skyctl("status")
            waits = waits + 1 if waiting(status.get("shown")) else 0
            if status.get("shown") != shown:
                shown = status.get("shown")
                log("skydive", shown=shown, error=status.get("error"))
            ask = usage(status.get("shown"))
            if ask == "halt":
                log("halt", note="Skydive shows a credits text; stopping Skydive and the desk, ending the loop")
                raise Halt
            if ask == "continue":
                log("continue", **skyctl("press", "Continue"))
            elif ask == "wait":
                log("quota", note="Skydive shows a limit or credits text; waiting 30 min, pressing nothing")
                time.sleep(1800)
        time.sleep(POLL)


def collect(seed, items, since, forces):
    records = []
    for s in range(seed, seed + items):
        folders = [f for f in sorted(DESK.glob(f"*-seed{s}")) if f.stat().st_mtime >= since]
        if not folders:
            records.append(dict(grade=dict(error="no sealed folder"), forces=forces.get(s, {})))
            continue
        folder = folders[-1]
        grade = json.loads((folder / "grade.json").read_text())
        history = folder / "history.json"
        history = json.loads(history.read_text(encoding="utf-8")) if history.exists() else []
        records.append(dict(trial=folder.name, grade=grade, history=history, forces=forces.get(s, {})))
    return records


def main(items, idle, limit):
    OUT.mkdir(parents=True, exist_ok=True)
    src, exe = ROOT / "runner/skyctl.swift", OUT / "skyctl"
    if not exe.exists() or exe.stat().st_mtime < src.stat().st_mtime:
        subprocess.run(["swiftc", "-O", "-o", str(exe), str(src)], check=True)
    if "error" in (status := skyctl("status")):
        raise SystemExit(f"skyctl: {status['error']}")
    log("launch", pid=os.getpid(), items=items, idle=idle, prompt_sha256=sha(PROMPT))
    if fetch() is not False:  # a desk someone else started: keep Skydive going on it, then begin our own batches
        log("adopt", note="a desk already answers on 8790; watching it until it exits")
        try:
            monitor(lambda: fetch() is not False, Watch(idle), Counter())
        except Halt:
            stop()  # a desk we did not start moves nothing without Skydive
            raise SystemExit("halted: Skydive showed a credits text") from None
        stop()  # its session must not act on our first parcel
    record = OUT / "batches.jsonl"
    done = [json.loads(x) for x in record.read_text().splitlines()] if record.exists() else []
    while not limit or len(done) < limit:
        if update():
            log("reexec", note="runner/autoloop.py changed on live")
            os.execv(sys.executable, [sys.executable, "-m", "runner.autoloop", *sys.argv[1:]])
        n = len(done) + 1
        seed = max([b["seed"] + b["items"] for b in done], default=FIRST_SEED)
        since = time.time()
        with open(OUT / f"desk-{n:04d}.log", "w") as out:
            desk = subprocess.Popen(
                [sys.executable, "-m", "runner.desk", "--items", str(items), "--seed", str(seed)],
                cwd=ROOT, stdout=out, stderr=subprocess.STDOUT,
            )  # fmt: skip
        log("batch", n=n, seed=seed, items=items, head=git_head(), desk_pid=desk.pid)
        for _ in range(120):
            if fetch() or desk.poll() is not None:
                break
            time.sleep(1)
        start(PROMPT.read_text(encoding="utf-8"))
        watch, counts = Watch(idle), Counter()
        try:
            monitor(lambda d=desk: d.poll() is None, watch, counts)
        except Halt:
            stop()
            desk.terminate()
            desk.wait()
            raise SystemExit("halted: Skydive showed a credits text") from None
        stop()
        records = collect(seed, items, since, watch.forces)
        summary = summarise(records) | dict(counts) | dict(n=n, seed=seed, head=git_head(), desk_exit=desk.returncode)
        summary["trials"] = [r.get("trial") for r in records]
        done.append(summary)
        with open(record, "a", encoding="utf-8") as f:
            f.write(json.dumps(summary, ensure_ascii=False) + "\n")
        (OUT / "summary.json").write_text(json.dumps(total(done), ensure_ascii=False, indent=1))
        text = line(n, seed, summary)
        with open(OUT / "summary.txt", "a", encoding="utf-8") as f:
            f.write(time.strftime("%Y-%m-%d %H:%M ") + text + "\n")
        print(text, flush=True)


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def git_head():
    head = subprocess.run(["git", "rev-parse", "--short", "HEAD"], cwd=ROOT, capture_output=True, text=True)
    return head.stdout.strip()


if __name__ == "__main__":
    args = dict(zip(sys.argv[1::2], sys.argv[2::2], strict=True))
    if set(args) - {"--items", "--idle", "--batches"}:
        raise SystemExit(__doc__)
    main(int(args.get("--items", 6)), float(args.get("--idle", 90)), int(args.get("--batches", 0)))
