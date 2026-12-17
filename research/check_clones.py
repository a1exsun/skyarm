"""Check research/clones against research/clones.manifest.json.

Third-party clones are read as data only: this runs git and reads files, never their code.
Exit 1 with one line per problem. --write-triage regenerates the per-entry index triage table.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import re
import subprocess
import sys
from collections import Counter
from pathlib import Path

HERE = Path(__file__).resolve().parent
MIN_CLONES = 10
REQUIRED = {"hexafuture/skyrua"}
MIN_CODE_FILES = 5  # below this a repo counts as an empty shell
CODE = (".py", ".js", ".mjs", ".ts", ".go", ".rs", ".c", ".cc", ".cpp", ".h")
GITHUB = re.compile(r"https://github\.com/([A-Za-z0-9_.-]+)/([A-Za-z0-9_.-]+)")
SHA = re.compile(r"[0-9a-f]{40}")


def git(path: Path, *args: str) -> str:
    cmd = ["git", "-c", "core.fsmonitor=false", "-c", "core.hooksPath=/dev/null", "-C", str(path), *args]
    return subprocess.run(cmd, capture_output=True, text=True, check=True).stdout.strip()


def key(repo: str) -> str:
    return repo.lower().removesuffix(".git")


def check_manifest(m: dict) -> list[str]:
    """Problems visible in the manifest alone."""
    errors = []
    clones = m["clones"]
    if len(clones) < MIN_CLONES:
        errors.append(f"only {len(clones)} clones, need {MIN_CLONES}")
    for field in ("repo", "dir", "sha", "url"):
        counts = Counter(key(c[field]) for c in clones)
        errors += [f"duplicate {field}: {v}" for v, n in counts.items() if n > 1]
    names = {key(c["repo"]) for c in clones}
    errors += [f"required clone missing from manifest: {r}" for r in sorted(REQUIRED - names)]
    if key(m["index"]["repo"]) in names:
        errors.append("the index itself is listed as a clone")
    for c in [m["index"], *clones]:
        if not SHA.fullmatch(c["sha"]):
            errors.append(f"{c['repo']}: sha is not 40 hex digits")
        if c["url"] != f"https://github.com/{c['repo']}":
            errors.append(f"{c['repo']}: url does not match repo")
    errors += [f"{c['repo']}: is a fork, forks do not count" for c in clones if c.get("fork")]
    excluded = {key(e["repo"]) for e in m["excluded"]}
    errors += [f"both cloned and excluded: {r}" for r in sorted(names & excluded)]
    return errors


def check_disk(m: dict, clones_dir: Path) -> list[str]:
    """Each clone is on disk, clean, at its pinned commit, from its pinned origin."""
    errors = []
    entries = [m["index"], *m["clones"]]
    for c in entries:
        d = clones_dir / c["dir"]
        if not (d / ".git").exists():
            errors.append(f"{c['repo']}: missing clone {d}")
            continue
        try:
            head = git(d, "rev-parse", "HEAD")
            origin = git(d, "remote", "get-url", "origin")
            dirty = git(d, "status", "--porcelain", "--untracked-files=no")
            files = git(d, "ls-files").splitlines()
        except subprocess.CalledProcessError as exc:
            errors.append(f"{c['repo']}: git failed: {exc.stderr.strip()}")
            continue
        if head != c["sha"]:
            errors.append(f"{c['repo']}: sha drift, HEAD {head} != pinned {c['sha']}")
        if origin.removesuffix(".git") != c["url"]:
            errors.append(f"{c['repo']}: origin {origin} != {c['url']}")
        if dirty:
            errors.append(f"{c['repo']}: working tree modified")
        if c is not m["index"] and sum(f.endswith(CODE) for f in files) < MIN_CODE_FILES:
            errors.append(f"{c['repo']}: fewer than {MIN_CODE_FILES} code files, empty shell")
        lic = c.get("license_file")
        if lic:
            path = d / lic
            if not path.is_file():
                errors.append(f"{c['repo']}: license file {lic} missing")
            elif hashlib.sha256(path.read_bytes()).hexdigest() != c["license_sha256"]:
                errors.append(f"{c['repo']}: license file {lic} changed")
    known = {c["dir"] for c in entries}
    stray = sorted(p.name for p in clones_dir.iterdir() if p.is_dir() and p.name not in known)
    errors += [f"unlisted directory in clones: {s}" for s in stray]
    return errors


def index_resources(m: dict, clones_dir: Path) -> list[dict]:
    path = clones_dir / m["index"]["dir"] / "data" / "resources.json"
    return json.loads(path.read_text(encoding="utf-8"))


def repos_in(value) -> set[str]:
    """Every GitHub owner/repo mentioned anywhere in a JSON value."""
    if isinstance(value, dict):
        return set().union(*(repos_in(v) for v in value.values())) if value else set()
    if isinstance(value, list):
        return set().union(*(repos_in(v) for v in value)) if value else set()
    if isinstance(value, str):
        return {key(f"{o}/{r}") for o, r in GITHUB.findall(value)}
    return set()


def decide(m: dict, repo: str) -> tuple[str, str, str]:
    """(canonical repo, decision, reason) for one referenced repo."""
    canon = key(m.get("aliases", {}).get(repo, repo))
    if canon == key(m["index"]["repo"]):
        return canon, "index", "the index itself"
    for c in m["clones"]:
        if key(c["repo"]) == canon:
            return canon, "cloned", c["lineage"]
    for e in m["excluded"]:
        if key(e["repo"]) == canon:
            return canon, "excluded", e["reason"]
    return canon, "unclassified", ""


def check_coverage(m: dict, clones_dir: Path) -> list[str]:
    """Every GitHub repo the index names is cloned or excluded with a reason, and no exclusion is stale."""
    referenced = set().union(*(repos_in(r) for r in index_resources(m, clones_dir)))
    decided = {r: decide(m, r) for r in referenced}
    errors = [f"index repo not classified: {r}" for r, d in sorted(decided.items()) if d[1] == "unclassified"]
    seen = {d[0] for d in decided.values()}
    errors += [f"excluded repo not in index: {e['repo']}" for e in m["excluded"] if key(e["repo"]) not in seen]
    errors += [f"cloned repo not in index: {c['repo']}" for c in m["clones"] if key(c["repo"]) not in seen]
    return errors


def triage_rows(m: dict, clones_dir: Path) -> list[list[str]]:
    rows = []
    for r in index_resources(m, clones_dir):
        repos = sorted(repos_in(r))
        decisions = [decide(m, x) for x in repos]
        if not decisions:
            decisions = [("", "no-repo", "no GitHub repository, nothing to clone")]
        canon = sorted({d[0] for d in decisions if d[0]})
        state = "cloned" if any(d[1] == "cloned" for d in decisions) else decisions[0][1]
        reason = next(d[2] for d in decisions if d[1] == state)
        rows.append([r["id"], r["kind"], r.get("source_platform", ""), " ".join(canon), state, reason])
    return rows


def main(argv: list[str] | None = None) -> int:
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--manifest", type=Path, default=HERE / "clones.manifest.json")
    p.add_argument("--clones", type=Path, default=HERE / "clones")
    p.add_argument("--write-triage", type=Path)
    a = p.parse_args(argv)
    m = json.loads(a.manifest.read_text(encoding="utf-8"))
    errors = check_manifest(m)
    errors += check_disk(m, a.clones)
    if not any("missing clone" in e and m["index"]["repo"] in e for e in errors):
        errors += check_coverage(m, a.clones)
    for e in errors:
        print(e, file=sys.stderr)
    if errors:
        return 1
    if a.write_triage:
        rows = triage_rows(m, a.clones)
        lines = ["\t".join(["id", "kind", "platform", "repo", "decision", "reason"])]
        lines += ["\t".join(row) for row in rows]
        a.write_triage.write_text("\n".join(lines) + "\n", encoding="utf-8")
    print(f"clones ok: {len(m['clones'])} pinned, index {m['index']['sha'][:7]}, {len(m['excluded'])} excluded")
    return 0


if __name__ == "__main__":
    sys.exit(main())
