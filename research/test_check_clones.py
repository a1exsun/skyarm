"""check_clones on throwaway local git repos: accepts a good set, rejects missing, duplicate and drifted clones."""

from __future__ import annotations

import copy
import json
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import check_clones as cc  # noqa: E402


def run(path: Path, *args: str) -> str:
    cmd = ["git", "-c", "user.name=t", "-c", "user.email=t@example.invalid", "-c", "commit.gpgsign=false", *args]
    return subprocess.run(cmd, cwd=path, capture_output=True, text=True, check=True).stdout.strip()


def make_repo(path: Path, repo: str, files: dict[str, str]) -> str:
    path.mkdir(parents=True)
    run(path, "init", "-q")
    for name, text in files.items():
        (path / name).parent.mkdir(parents=True, exist_ok=True)
        (path / name).write_text(text)
    run(path, "add", ".")
    run(path, "commit", "-q", "-m", "init")
    run(path, "remote", "add", "origin", f"https://github.com/{repo}")
    return run(path, "rev-parse", "HEAD")


class CheckClones(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.clones = Path(self.tmp.name)
        repos = ["HexaFuture/SkyRUA"] + [f"o/r{i}" for i in range(10)]
        code = {f"m{i}.py": "x = 1\n" for i in range(cc.MIN_CODE_FILES)}
        clones = []
        for repo in repos:
            d = repo.replace("/", "__")
            sha = make_repo(self.clones / d, repo, {**code, "LICENSE": "MIT\n", "README": repo})
            clones.append(
                {
                    "repo": repo,
                    "url": f"https://github.com/{repo}",
                    "dir": d,
                    "sha": sha,
                    "fork": False,
                    "license_file": "LICENSE",
                    "license_sha256": cc.hashlib.sha256(b"MIT\n").hexdigest(),
                    "lineage": "test",
                }
            )
        resources = [{"id": f"e{i}", "kind": "project", "url": c["url"]} for i, c in enumerate(clones)]
        resources.append({"id": "gone", "kind": "video", "url": "https://github.com/x/skip/blob/main/a.mp4"})
        index = make_repo(self.clones / "idx", "L/index", {"data/resources.json": json.dumps(resources)})
        self.m = {
            "index": {"repo": "L/index", "url": "https://github.com/L/index", "dir": "idx", "sha": index},
            "clones": clones,
            "excluded": [{"repo": "x/skip", "reason": "no code"}],
            "aliases": {},
        }

    def tearDown(self):
        self.tmp.cleanup()

    def errors(self, m=None):
        m = m or self.m
        return cc.check_manifest(m) + cc.check_disk(m, self.clones) + cc.check_coverage(m, self.clones)

    def assertRejects(self, fragment, m=None):
        errors = self.errors(m)
        self.assertTrue(any(fragment in e for e in errors), errors)

    def test_good_set_passes(self):
        self.assertEqual(self.errors(), [])

    def test_missing_clone_directory(self):
        subprocess.run(["rm", "-rf", str(self.clones / "o__r3")], check=True)
        self.assertRejects("o/r3: missing clone")

    def test_too_few_and_required(self):
        m = copy.deepcopy(self.m)
        m["clones"] = m["clones"][2:]
        self.assertRejects("only 9 clones, need 10", m)
        self.assertRejects("required clone missing from manifest: hexafuture/skyrua", m)

    def test_duplicate_entry(self):
        m = copy.deepcopy(self.m)
        m["clones"].append(dict(m["clones"][2]))
        self.assertRejects("duplicate repo: o/r1", m)

    def test_duplicate_case_insensitive(self):
        m = copy.deepcopy(self.m)
        dup = dict(m["clones"][2], repo="O/R1", url="https://github.com/O/R1", dir="other")
        m["clones"].append(dup)
        self.assertRejects("duplicate repo: o/r1", m)

    def test_sha_drift_on_disk(self):
        d = self.clones / "o__r5"
        (d / "m0.py").write_text("x = 2\n")
        run(d, "commit", "-q", "-am", "drift")
        self.assertRejects("o/r5: sha drift")

    def test_sha_drift_in_manifest(self):
        m = copy.deepcopy(self.m)
        m["clones"][4]["sha"] = "0" * 40
        self.assertRejects("o/r3: sha drift", m)

    def test_fork_shell_and_dirty(self):
        m = copy.deepcopy(self.m)
        m["clones"][1]["fork"] = True
        self.assertRejects("o/r0: is a fork", m)
        (self.clones / "o__r2" / "m0.py").write_text("x = 3\n")
        self.assertRejects("o/r2: working tree modified")
        for i in range(cc.MIN_CODE_FILES):
            run(self.clones / "o__r6", "rm", "-q", f"m{i}.py")
        self.assertRejects("o/r6: fewer than")

    def test_unclassified_and_stale(self):
        m = copy.deepcopy(self.m)
        m["excluded"] = [{"repo": "y/stale", "reason": "?"}]
        self.assertRejects("index repo not classified: x/skip", m)
        self.assertRejects("excluded repo not in index: y/stale", m)

    def test_license_changed(self):
        (self.clones / "o__r7" / "LICENSE").write_text("GPL\n")
        self.assertRejects("o/r7: license file LICENSE changed")


if __name__ == "__main__":
    unittest.main()
