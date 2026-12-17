#!/usr/bin/env bash
# Full local gate, runnable on its own: no git hook, no global config, nothing under research/clones executed.
# Pinned tools, their caches, the MVP venv and every temp file stay inside the project root (.venv, .cache/).
#
# Usage: scripts/check.sh [--rev REV] [SECTION...]
#   SECTION   py web sh policy html mvp research commits negatives   (default: all, in this order)
#   --rev REV check the committed snapshot REV, exported to .cache/snapshot/<sha>, instead of the working tree.
#             The working tree also holds other people's uncommitted work; this separates the two results.
#   COMMITLINT_FROM  first commit to lint (default 55b6d55, the MVP tip; its own pre-convention commits are skipped)
set -euo pipefail
cd "$(dirname "$0")/.."
cache=${SKYARM_CACHE:-$PWD/.cache}
export UV_CACHE_DIR=$cache/uv UV_TOOL_DIR=$cache/uv-tools UV_PYTHON_INSTALL_DIR=$cache/uv-python
export npm_config_cache=$cache/npm npm_config_update_notifier=false npm_config_fund=false TMPDIR=$cache/tmp
mkdir -p "$TMPDIR"

if [ "${1:-}" = --rev ]; then
  rev=$(git rev-parse --verify "${2:?--rev needs a revision}^{commit}")
  shift 2
  snap=$cache/snapshot/$rev
  rm -rf "$snap" && mkdir -p "$snap"
  git archive "$rev" | tar -x -C "$snap"
  # A private index, so file lists and ignore rules see exactly the snapshot and not the outer working tree.
  git -C "$snap" init -q && git -C "$snap" add -A
  echo "snapshot $rev in $snap"
  SKYARM_CACHE=$cache SKYARM_VENV=${SKYARM_VENV:-$PWD/.venv} SKYARM_REPO=$PWD SKYARM_REV=$rev \
    exec bash "$snap/scripts/check.sh" "$@"
fi

RUFF=(uvx ruff@0.17.7)
BIOME=(npx --yes @biomejs/biome@2.6.11)
HTMLVALIDATE=(npx --yes html-validate@11.29.0)
SHELLCHECK=(uvx --from shellcheck-py==0.12.0.1 shellcheck)
SHFMT=(uvx --from shfmt-py==4.3.0 shfmt -i 2 -ci)
COMMITLINT=(npx --yes -p @commitlint/cli@21.3.0 -p @commitlint/config-conventional@21.3.0 commitlint)
TRACE_SHA=2fe6063b522e412b73d482e4cb143da9032144385c5f23f28c70faeb7fec26ea # demo trace.json, README; macOS arm64
venv=${SKYARM_VENV:-$PWD/.venv}

# Tracked plus untracked-but-not-ignored files that exist, so parallel uncommitted work is checked too.
files() { git ls-files --cached --others --exclude-standard -- "$@" | while IFS= read -r f; do [ -e "$f" ] && echo "$f"; done; }
# Run "$@" FILES... only when FILES is non-empty; FILES come from `files` with the patterns after `--`.
on_files() {
  local cmd=() list=() f
  while [ "$1" != -- ]; do cmd+=("$1") && shift; done
  shift
  while IFS= read -r f; do list+=("$f"); done < <(files "$@")
  if [ ${#list[@]} -gt 0 ]; then "${cmd[@]}" "${list[@]}"; fi
}

py() {
  "${RUFF[@]}" check --force-exclude .
  "${RUFF[@]}" format --check --force-exclude .
  # Coverage: every first-party Python file must be one ruff actually checks (no exclusion may hide one).
  local missed
  missed=$(comm -23 <(files '*.py' | sort) <("${RUFF[@]}" check --show-files --force-exclude . | sed "s|^$PWD/||" | sort))
  if [ -n "$missed" ]; then echo "ruff skips first-party files: $missed" >&2 && return 1; fi
}

web() {
  # Explicit lists, so every nested page, script or stylesheet (cockpit/ included) is covered by pattern.
  # results/ is pinned evidence; its replay checks (html, mvp) are never applied to other pages.
  on_files "${BIOME[@]}" ci --error-on-warnings -- '*.html' '*.css' '*.js' '*.mjs' '*.cjs' ':!results/'
  on_files "${HTMLVALIDATE[@]}" -- '*.html' ':!results/'
  # No first-party language may fall outside a check.
  local ungated
  ungated=$(files '*.ts' '*.tsx' '*.jsx' '*.vue' '*.svelte' '*.scss' '*.sass' '*.less' '*.go' '*.rs' '*.c' '*.cc' '*.cpp' '*.java' '*.rb' '*.lua')
  if [ -n "$ungated" ]; then echo "no gate for: $ungated" >&2 && return 1; fi
}

sh() {
  on_files "${SHELLCHECK[@]}" -- '*.sh'
  on_files "${SHFMT[@]}" -d -- '*.sh'
}

policy() {
  python3 -I scripts/test_policy_lint.py
  on_files python3 -I scripts/policy_lint.py -- '*.py' '*.xml'
  # B8 on any batch directory visible to git; batches under ignored out/ dirs are checked with --batch by hand.
  local batches
  batches=$(files '*events.jsonl' | while IFS= read -r f; do d=$(dirname "$f") && [ -f "$d/manifest.json" ] && echo "$d"; done)
  if [ -n "$batches" ]; then
    # shellcheck disable=SC2086 # batch paths come from git and contain no spaces
    python3 -I scripts/policy_lint.py --batch $batches
  fi
}

html() {
  shasum -a 256 -c --quiet scripts/evidence.sha256
  python3 -I scripts/check_html.py results/index.html --metrics results/metrics.json
  python3 -I scripts/test_check_html.py
}

mvp() {
  if [ ! -x "$venv/bin/python" ]; then
    uv venv -q "$venv" --python 3.12
    uv pip install -q --python "$venv/bin/python" -r requirements.txt
  fi
  "$venv/bin/python" -I -m unittest -q
  local run=$TMPDIR/mvp.$$ i
  rm -rf "$run"
  for i in 1 2; do
    mkdir -p "$run/$i"
    (cd "$run/$i" && "$venv/bin/python" -s -E "$OLDPWD/demo.py" >/dev/null)
  done
  cmp "$run/1/out/baseline/index.html" "$run/2/out/baseline/index.html"
  cmp "$run/1/out/baseline/trace.json" "$run/2/out/baseline/trace.json"
  echo "$TRACE_SHA  $run/1/out/baseline/trace.json" | shasum -a 256 -c --quiet
  python3 -I scripts/check_html.py "$run/1/out/baseline/index.html" --trace "$run/1/out/baseline/trace.json"
  "$venv/bin/python" -s -E -c 'import benchmark, sys, vision
d, r = benchmark.evaluate(vision.baseline)
open(sys.argv[1], "w").write(benchmark.replay(d, {"baseline": r, "qwen": r}))' "$run/replay.html" >/dev/null
  python3 -I scripts/check_html.py "$run/replay.html"
  "${HTMLVALIDATE[@]}" "$run/1/out/baseline/index.html" "$run/replay.html"
  rm -rf "$run"
}

research() {
  python3 -I research/test_check_clones.py
  if [ -d research/clones ]; then python3 -I research/check_clones.py; fi
}

commits() {
  local repo=${SKYARM_REPO:-$PWD}
  (cd "$repo" && "${COMMITLINT[@]}" --config "$OLDPWD/commitlint.config.mjs" \
    --from "${COMMITLINT_FROM:-55b6d55}" --to "${SKYARM_REV:-HEAD}")
}

# Each gate must reject a known-bad input. Policy, HTML and clone-manifest negatives are the unit tests above.
negatives() {
  local tmp fail=0
  tmp=$(mktemp -d "$TMPDIR/neg.XXXXXX") # BSD mktemp -d ignores TMPDIR without a template
  expect_fail() { if "$@" >/dev/null 2>&1; then echo "gate accepted bad input: $*" >&2 && fail=1; fi; }
  expect_fail "${COMMITLINT[@]}" <<<"Fixed stuff"
  printf 'x = {  "a":1 }\n' >"$tmp/bad_format.py"
  expect_fail "${RUFF[@]}" format --check --config ruff.toml "$tmp/bad_format.py"
  printf 'import os\n' >"$tmp/bad_lint.py"
  expect_fail "${RUFF[@]}" check --config ruff.toml "$tmp/bad_lint.py"
  printf 'const a  =1\n' >"$tmp/bad_style.js"
  expect_fail "${BIOME[@]}" ci --vcs-enabled=false "$tmp/bad_style.js"
  printf 'const a = 1;\nundeclared(a);\n' >"$tmp/bad_lint.js"
  expect_fail "${BIOME[@]}" ci --vcs-enabled=false "$tmp/bad_lint.js"
  printf 'a{color:red}\n' >"$tmp/bad_style.css"
  expect_fail "${BIOME[@]}" ci --vcs-enabled=false "$tmp/bad_style.css"
  printf '<!doctype html>\n<html lang="zh">\n  <body>\n    <button>x</button>\n  </body>\n</html>\n' >"$tmp/bad_lint.html"
  expect_fail "${BIOME[@]}" ci --vcs-enabled=false "$tmp/bad_lint.html"
  printf '<!doctype html>\n<html>\n  <body><img id="a"><img id="a"></body>\n</html>\n' >"$tmp/bad_lang.html"
  expect_fail "${HTMLVALIDATE[@]}" "$tmp/bad_lang.html"
  # A new page nested like cockpit/static/ is held to the same rules; a clean one passes without replay checks.
  mkdir -p "$tmp/cockpit/static"
  printf 'body{color:red}\n' >"$tmp/cockpit/static/app.css"
  expect_fail "${BIOME[@]}" ci --vcs-enabled=false "$tmp/cockpit/static/app.css"
  printf 'var x = 1;\nexport { x };\n' >"$tmp/cockpit/static/app.js"
  expect_fail "${BIOME[@]}" ci --vcs-enabled=false "$tmp/cockpit/static/app.js"
  printf '<!doctype html>\n<html lang="zh">\n  <head>\n    <title>t</title>\n  </head>\n  <body>\n    <script>\n    const   x=1\n    </script>\n  </body>\n</html>\n' >"$tmp/cockpit/bad.html"
  expect_fail "${BIOME[@]}" ci --vcs-enabled=false "$tmp/cockpit/bad.html"
  printf '<!doctype html>\n<html lang="zh">\n  <head>\n    <title>t</title>\n  </head>\n  <body>\n    <p>ok</p>\n  </body>\n</html>\n' >"$tmp/cockpit/index.html"
  "${BIOME[@]}" ci --vcs-enabled=false "$tmp/cockpit/index.html" >/dev/null 2>&1 || { echo "clean nested page rejected" >&2 && fail=1; }
  "${HTMLVALIDATE[@]}" "$tmp/cockpit/index.html" >/dev/null 2>&1 || { echo "clean nested page rejected by html-validate" >&2 && fail=1; }
  # shellcheck disable=SC2016 # the bad sample needs a literal unquoted $1
  printf '#!/usr/bin/env bash\necho $1\n' >"$tmp/bad_lint.sh"
  expect_fail "${SHELLCHECK[@]}" "$tmp/bad_lint.sh"
  printf '#!/usr/bin/env bash\nif true;then\necho x\nfi\n' >"$tmp/bad_style.sh"
  expect_fail "${SHFMT[@]}" -d "$tmp/bad_style.sh"
  sed 's/^./0/' scripts/evidence.sha256 >"$tmp/evidence.sha256"
  expect_fail shasum -a 256 -c "$tmp/evidence.sha256"
  rm -rf "$tmp"
  return "$fail"
}

all=(py web sh policy html mvp research commits negatives)
[ $# -gt 0 ] || set -- "${all[@]}"
for s in "$@"; do
  case " ${all[*]} " in *" $s "*) ;; *) echo "unknown section $s; use: ${all[*]}" >&2 && exit 2 ;; esac
done
failed=()
for s in "$@"; do
  echo "== $s"
  set +e
  (set -e && "$s")
  rc=$?
  set -e
  if [ $rc -ne 0 ]; then failed+=("$s") && echo "== $s: FAILED" >&2; fi
done
if [ ${#failed[@]} -gt 0 ]; then echo "gate: FAILED (${failed[*]})" >&2 && exit 1; fi
echo "gate: ok ($*)"
