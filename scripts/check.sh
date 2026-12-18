#!/usr/bin/env bash
# Local gate, runnable on its own: no git hook, no global config, nothing under research/clones executed.
# Pinned tools, their caches, the MVP venv and every temp file stay inside the project root (.cache/).
# Runs in bash.
#
# Usage: scripts/check.sh [--rev REV] [static | full | SECTION...]
#   static (default) py web sh swift text boundaries policy html research commits negatives. Linters and pure unit tests only: never
#                    starts a simulation, replay, Blender, demo.py or a server. This is the entry for the Mac.
#   full             static, then mvp (demo.py regression) and tests + render (every module's own suite, with physics and
#                    rendering). The entry for a later full re-verification; run it alone, at low priority.
#                    A suite whose runtime is missing is reported UNTESTED and the gate ends "incomplete", exit 3.
#   --rev REV        check the committed snapshot REV, exported to .cache/snapshot/<sha>, not the working tree,
#                    which also holds other people's uncommitted work; this separates the two results.
#   COMMITLINT_FROM  first commit to lint (default 55b6d55, the MVP tip; its own pre-convention commits are skipped)
#   SKYARM_TRACE_SHA demo trace.json pin for this platform (default: the macOS arm64 pin; elsewhere UNTESTED)
#   BLENDER          Blender executable for render/test_render.py (unset: UNTESTED)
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
  SKYARM_CACHE=$cache SKYARM_REPO=$PWD SKYARM_REV=$rev \
    exec bash "$snap/scripts/check.sh" "$@"
fi

RUFF=(uvx ruff@0.17.7)
BIOME=(npx --yes @biomejs/biome@2.6.11)
HTMLVALIDATE=(npx --yes html-validate@11.29.0)
SHELLCHECK=(uvx --from shellcheck-py==0.12.0.1 shellcheck)
SHFMT=(uvx --from shfmt-py==4.3.0 shfmt -i 2 -ci)
COMMITLINT=(npx --yes -p @commitlint/cli@21.3.0 -p @commitlint/config-conventional@21.3.0 commitlint)
MAC_TRACE_SHA=2fe6063b522e412b73d482e4cb143da9032144385c5f23f28c70faeb7fec26ea # demo trace.json, README
if command -v python3 >/dev/null 2>&1; then PY=python3; else PY=python; fi
UNTESTED=$TMPDIR/untested.$$
: >"$UNTESTED"
trap 'rm -f "$UNTESTED"' EXIT
untested() { echo "UNTESTED: $*" | tee -a "$UNTESTED" >&2; }
# A venv's interpreter: bin/python on macOS and Linux, Scripts/python.exe on Windows.
vpy() { if [ -x "$1/bin/python" ]; then echo "$1/bin/python"; else echo "$1/Scripts/python.exe"; fi; }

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
  missed=$(comm -23 <(files '*.py' | sort) <("${RUFF[@]}" check --show-files --force-exclude . |
    "$PY" -I -c 'import os, sys; [print(os.path.relpath(p.strip()).replace(os.sep, "/")) for p in sys.stdin]' | sort))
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

text() {
  # .gitattributes turns off end-of-line conversion so hashed evidence checks out byte-identical under any
  # core.autocrlf; LF in every text file is enforced here instead.
  [ "$(git check-attr text -- results/index.html)" = "results/index.html: text: unset" ] ||
    { echo ".gitattributes must keep '* -text'" >&2 && return 1; }
  local bad
  bad=$(git ls-files --eol --cached --others --exclude-standard | awk '$1 ~ /crlf|mixed/ || $2 ~ /crlf|mixed/' | cut -f2)
  if [ -n "$bad" ]; then echo "CR line endings in: $bad" >&2 && return 1; fi
}

sh() {
  on_files "${SHELLCHECK[@]}" -- '*.sh'
  on_files "${SHFMT[@]}" -d -- '*.sh'
}

swift() {
  local reviewed=(cockpit/native/Audit.swift cockpit/native/Backdrop.swift cockpit/native/Checks.swift cockpit/native/Host.swift cockpit/native/Offscreen.swift cockpit/native/compact/Backdrop.swift cockpit/native/compact/HostCompact.swift cockpit/native/j02/Audit.swift cockpit/native/j02/Backdrop.swift cockpit/native/j02/Checks.swift cockpit/native/panel/Backdrop.swift cockpit/native/panel/HostPanel.swift cockpit/native/v4/Backdrop.swift cockpit/native/v4/HostV4.swift cockpit/window.swift)
  local path
  [ "$(files '*.swift' | LC_ALL=C sort)" = "$(printf '%s\n' "${reviewed[@]}")" ] ||
    { echo "unexpected Swift inventory" >&2 && return 1; }
  for path in "${reviewed[@]}"; do
    [ -f "$path" ] && [ ! -L "$path" ] || return 1
  done
  xcrun swift-format lint --strict "${reviewed[@]}"
  local checker=(xcrun swiftc -j 1 -warnings-as-errors -typecheck -module-cache-path "$cache/swift")
  "${checker[@]}" cockpit/window.swift
  "${checker[@]}" -parse-as-library cockpit/native/Backdrop.swift
  "${checker[@]}" -parse-as-library -D BACKDROP_CHECKS cockpit/native/Backdrop.swift
  "${checker[@]}" cockpit/native/Audit.swift cockpit/native/Host.swift
  "${checker[@]}" cockpit/native/Audit.swift cockpit/native/Checks.swift
  "${checker[@]}" -D HOST_V3 cockpit/native/Audit.swift cockpit/native/Host.swift
  "${checker[@]}" -D HOST_V3 -D OFFSCREEN cockpit/native/Audit.swift cockpit/native/Host.swift cockpit/native/Checks.swift
  "${checker[@]}" -parse-as-library cockpit/native/v4/Backdrop.swift
  "${checker[@]}" -parse-as-library -D BACKDROP_CHECKS cockpit/native/v4/Backdrop.swift
  "${checker[@]}" -D HOST_V3 -D OFFSCREEN cockpit/native/Audit.swift cockpit/native/Host.swift cockpit/native/v4/HostV4.swift
  "${checker[@]}" -D HOST_V3 -D OFFSCREEN -D HOST_CHECKS cockpit/native/Audit.swift cockpit/native/Host.swift cockpit/native/v4/HostV4.swift
  "${checker[@]}" cockpit/native/j02/Audit.swift cockpit/native/j02/Checks.swift
  "${checker[@]}" -parse-as-library cockpit/native/j02/Backdrop.swift
  "${checker[@]}" -parse-as-library -D BACKDROP_CHECKS cockpit/native/j02/Backdrop.swift
  "${checker[@]}" -D HOST_V3 -D OFFSCREEN cockpit/native/j02/Audit.swift cockpit/native/Host.swift cockpit/native/v4/HostV4.swift
  "${checker[@]}" -D HOST_V3 -D OFFSCREEN -D HOST_CHECKS cockpit/native/j02/Audit.swift cockpit/native/Host.swift cockpit/native/v4/HostV4.swift
  "${checker[@]}" -parse-as-library cockpit/native/compact/Backdrop.swift
  "${checker[@]}" -parse-as-library -D BACKDROP_CHECKS cockpit/native/compact/Backdrop.swift
  "${checker[@]}" -D HOST_V3 -D OFFSCREEN cockpit/native/j02/Audit.swift cockpit/native/Host.swift cockpit/native/compact/HostCompact.swift
  "${checker[@]}" -D HOST_V3 -D OFFSCREEN -D HOST_CHECKS cockpit/native/j02/Audit.swift cockpit/native/Host.swift cockpit/native/compact/HostCompact.swift
  "${checker[@]}" -parse-as-library cockpit/native/panel/Backdrop.swift
  "${checker[@]}" -parse-as-library -D BACKDROP_CHECKS cockpit/native/panel/Backdrop.swift
  "${checker[@]}" -D HOST_V3 -D OFFSCREEN cockpit/native/j02/Audit.swift cockpit/native/Host.swift cockpit/native/panel/HostPanel.swift
  "${checker[@]}" -D HOST_V3 -D OFFSCREEN -D HOST_CHECKS cockpit/native/j02/Audit.swift cockpit/native/Host.swift cockpit/native/panel/HostPanel.swift
  "${checker[@]}" -D OFFSCREEN cockpit/native/Audit.swift cockpit/native/Host.swift cockpit/native/Offscreen.swift
}

boundaries() {
  "$PY" -I scripts/check_boundaries.py
  "$PY" -I scripts/check_discovery.py
  "$PY" -I scripts/check_stock.py
  "$PY" -I scripts/check_packets.py
  "$PY" -I scripts/test_boundaries.py
  "$PY" -I scripts/test_interlock_gate.py
  "$PY" -I scripts/test_batch_gate.py
  "$PY" -I scripts/test_sealed_gate.py
  "$PY" -I -B scripts/test_provenance.py
  "$PY" -I -B scripts/test_witness.py
  node cockpit/test_reply.mjs
  node cockpit/test_nero.mjs
  node cockpit/test_j01.mjs
  node cockpit/test_j02.mjs
  node cockpit/test_j02_compact.mjs
}

policy() {
  "$PY" -I scripts/test_policy_lint.py
  on_files "$PY" -I scripts/policy_lint.py -- '*.py' '*.xml'
  # B8 on any batch directory visible to git; batches under ignored out/ dirs are checked with --batch by hand.
  local f
  files '*events.jsonl' | while IFS= read -r f; do
    "$PY" -I scripts/policy_lint.py --batch "$(dirname "$f")"
  done
}

html() {
  shasum -a 256 -c --quiet scripts/evidence.sha256
  "$PY" -I scripts/check_html.py results/index.html --metrics results/metrics.json
  "$PY" -I scripts/test_check_html.py
}

mvp() {
  local run version
  run=$(mktemp -d "$TMPDIR/mvp.XXXXXXXX")
  grep -Fxq 'zxing-cpp==2.3.0' requirements.txt
  for version in 2.3.0 3.2.2; do
    echo "MVP zxing-cpp $version in $run/$version"
    mvp_version "$run/$version" "$version"
  done
  cmp "$run/2.3.0/1/out/baseline/trace.json" "$run/3.2.2/1/out/baseline/trace.json"
  rm -rf "$run"
}

mvp_version() {
  local run=$1 version=$2 vp i
  uv venv -q "$run/env" --python 3.12
  vp=$(vpy "$run/env")
  sed "s/^zxing-cpp==2[.]3[.]0$/zxing-cpp==$version/" requirements.txt >"$run/requirements.txt"
  uv pip install -q --only-binary :all: --python "$vp" -r "$run/requirements.txt"
  "$vp" -I -c 'import importlib.metadata as m, sys, zxingcpp
if m.version("zxing-cpp") != sys.argv[1]: raise SystemExit("wrong zxing-cpp version")' "$version"
  "$vp" -I -m unittest -q
  for i in 1 2; do
    mkdir -p "$run/$i"
    (cd "$run/$i" && "$vp" -s -E "$OLDPWD/demo.py" >/dev/null)
  done
  cmp "$run/1/out/baseline/index.html" "$run/2/out/baseline/index.html"
  cmp "$run/1/out/baseline/trace.json" "$run/2/out/baseline/trace.json"
  shasum -a 256 "$run/1/out/baseline/trace.json"
  local pin=${SKYARM_TRACE_SHA:-}
  if [ -z "$pin" ] && [ "$(uname -s)-$(uname -m)" = Darwin-arm64 ]; then pin=$MAC_TRACE_SHA; fi
  if [ -n "$pin" ]; then
    echo "$pin  $run/1/out/baseline/trace.json" | shasum -a 256 -c --quiet
  else
    untested "demo trace.json hash: PNG bytes differ by platform; set SKYARM_TRACE_SHA to this platform's baseline"
  fi
  "$PY" -I scripts/check_html.py "$run/1/out/baseline/index.html" --trace "$run/1/out/baseline/trace.json"
  "$vp" -s -E -c 'import benchmark, sys, vision
d, r = benchmark.evaluate(vision.baseline)
open(sys.argv[1], "w").write(benchmark.replay(d, {"baseline": r, "qwen": r}))' "$run/replay.html" >/dev/null
  "$PY" -I scripts/check_html.py "$run/replay.html"
  "${HTMLVALIDATE[@]}" "$run/1/out/baseline/index.html" "$run/replay.html"
}

# Every module's own suite, in the sim environment, from the repo root so both flat and package imports resolve.
tests() {
  # Full runs continue after a failed static section. Never discover unreviewed capture code.
  "$PY" -I scripts/check_boundaries.py || return 1
  local sp d fail=0
  sp=$(vpy sim/.venv)
  if [ ! -x "$sp" ]; then
    untested "sim perception telemetry cockpit evaluation runner validation render numeric suites: no sim/.venv (cd sim && uv sync)"
  else
    for d in sim perception telemetry cockpit evaluation runner validation render; do
      if [ -z "$(files "$d/test*.py")" ]; then untested "$d: no test*.py" && continue; fi
      echo "-- $d"
      # SKYARM_RUN_SIM=1 opts into suites that start physics; any test still skipped is reported, never passed.
      if [ "$d" = render ]; then
        "$sp" -IB -m unittest discover -v -s render -t render -p test_feed.py &&
          "$sp" -IB -m unittest discover -v -s render -t render -p test_nero_raw.py
      else
        SKYARM_RUN_SIM=1 SKYARM_SIM_TESTS=1 "$sp" -E -m unittest discover -v -s "$d" -t "$d"
      fi 2>&1 | tee "$TMPDIR/tests.$$" || fail=1
      "$PY" -I scripts/check_discovery.py "$d" "$TMPDIR/tests.$$" || untested "$d: incomplete method discovery"
      if ! grep -Eq '^Ran [1-9][0-9]* tests? in ' "$TMPDIR/tests.$$"; then untested "$d: no completed tests"; fi
      if grep -q 'skipped=' "$TMPDIR/tests.$$"; then untested "$d: $(grep -o 'skipped=[0-9]*' "$TMPDIR/tests.$$")"; fi
    done
    rm -f "$TMPDIR/tests.$$"
  fi
  return "$fail"
}

render() {
  local fail=0
  if [ ! -f render/test_render.py ]; then
    untested "render: no test_render.py"
  elif [ -z "${BLENDER:-}" ]; then
    untested "render: set BLENDER to the Blender 5.3 executable"
  else
    "$BLENDER" --background --factory-startup --python-exit-code 1 --python render/test_render.py 2>&1 |
      tee "$TMPDIR/render.$$" || fail=1
    if ! grep -Eq '^Ran [1-9][0-9]* tests? in ' "$TMPDIR/render.$$" || grep -q 'skipped=' "$TMPDIR/render.$$"; then
      untested "render: missing or incomplete unittest run"
    fi
    rm -f "$TMPDIR/render.$$"
  fi
  return "$fail"
}

research() {
  "$PY" -I research/test_check_clones.py
  if [ -d research/clones ]; then "$PY" -I research/check_clones.py; fi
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
  printf 'let a: Int = "wrong"\n' >"$tmp/bad_type.swift"
  expect_fail xcrun swiftc -warnings-as-errors -typecheck -module-cache-path "$cache/swift" "$tmp/bad_type.swift"
  printf 'let a=1\n' >"$tmp/bad_format.swift"
  expect_fail xcrun swift-format lint --strict "$tmp/bad_format.swift"
  expect_fail "${COMMITLINT[@]}" <<<"Fixed stuff"
  # The four SHAs exempt in commitlint.config.mjs pass; a new or edited header over 100 characters still fails.
  local repo=${SKYARM_REPO:-$PWD} sha
  for sha in c11f97bbd753fc3b66632ca68ef9ee7780d00e94 f40b3a51c74df083e2682c8afb8fdad1f768b9eb \
    bc5c39598eef97347795ccb73205e665762e7390 e9614e0ec77f583297432fcf24971134f3c12094; do
    (cd "$repo" && "${COMMITLINT[@]}" --config "$OLDPWD/commitlint.config.mjs" --from "$sha^" --to "$sha") >/dev/null 2>&1 ||
      { echo "exempt commit $sha rejected" >&2 && fail=1; }
  done
  expect_fail "${COMMITLINT[@]}" <<<"fix(cockpit): $(printf 'x%.0s' {1..100})"
  expect_fail "${COMMITLINT[@]}" <<<"$(git -C "$repo" log -1 --format=%B bc5c395 | sed '1s/$/ again/')"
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
  mkdir -p "$tmp/eol" && git -C "$tmp/eol" init -q && cp .gitattributes "$tmp/eol/"
  printf 'x = 1\r\n' >"$tmp/eol/crlf.py"
  # shellcheck disable=SC2329 # invoked through expect_fail
  in_eol() { (cd "$tmp/eol" && text); }
  expect_fail in_eol
  sed 's/^./0/' scripts/evidence.sha256 >"$tmp/evidence.sha256"
  expect_fail shasum -a 256 -c "$tmp/evidence.sha256"
  rm -rf "$tmp"
  return "$fail"
}

static=(py web sh swift text boundaries policy html research commits negatives)
all=("${static[@]}" mvp tests render)
case "${1:-static}" in
  static) set -- "${static[@]}" ;;
  full) set -- "${all[@]}" ;;
esac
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
if [ -s "$UNTESTED" ]; then
  echo "gate: incomplete, passed sections ran but these were not tested:" >&2
  cat "$UNTESTED" >&2
  exit 3
fi
echo "gate: ok ($*)"
