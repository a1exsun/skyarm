#!/usr/bin/env bash
# Each gate must reject a known-bad input. Clone-manifest negatives (missing, duplicate, SHA drift) live in
# research/test_check_clones.py.
set -uo pipefail
cd "$(dirname "$0")/.."
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
fail=0
expect_fail() { if "$@" >/dev/null 2>&1; then echo "gate accepted bad input: $*" >&2; fail=1; fi; }
expect_fail npx --yes -p @commitlint/cli@21.3.0 -p @commitlint/config-conventional@21.3.0 commitlint <<<"Fixed stuff"
printf 'x = {  "a":1 }\n' >"$tmp/bad_format.py"
expect_fail uvx ruff@0.17.7 format --check --config ruff.toml "$tmp/bad_format.py"
printf 'import os\n' >"$tmp/bad_lint.py"
expect_fail uvx ruff@0.17.7 check --config ruff.toml "$tmp/bad_lint.py"
# A legacy exclusion must stay anchored at the root: a bad file with the same name one directory down is rejected.
sub=$(mktemp -d ./gate_neg_tmp.XXXXXX)
trap 'rm -rf "$tmp" "$sub"' EXIT
# Names come from the MVP tree, not from ruff.toml, so a bare entry there cannot hide itself.
for name in $(git ls-tree --name-only 55b6d55 | grep '\.py$'); do
  printf 'import os\nx = {  "a":1 }\n' >"$sub/$name"
  expect_fail uvx ruff@0.17.7 format --check --force-exclude "$sub/$name"
  expect_fail uvx ruff@0.17.7 check --force-exclude "$sub/$name"
done
exit "$fail"
