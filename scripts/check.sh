#!/usr/bin/env bash
# Local gate, runnable on its own (no git hook needed). Pinned tools run in throwaway envs; no global config changes.
# Usage: scripts/check.sh [COMMITLINT_FROM]   default 55b6d55 = MVP tip; its own pre-convention commits are not linted.
set -euo pipefail
cd "$(dirname "$0")/.."
RUFF=(uvx ruff@0.17.7)
"${RUFF[@]}" check --force-exclude .
"${RUFF[@]}" format --check --force-exclude .
# Other first-party sources: syntax gate, so no language falls outside a check.
while IFS= read -r f; do
  case "$f" in
    *.sh) bash -n "$f" ;;
    *.js | *.mjs) node --check "$f" ;;
    *.py) ;;
    *) echo "no gate for $f" >&2; exit 1 ;;
  esac
done < <(git ls-files '*.sh' '*.js' '*.mjs' '*.ts' '*.go' '*.rs' '*.c' '*.cpp')
python3 -I research/test_check_clones.py
npx --yes -p @commitlint/cli@21.3.0 -p @commitlint/config-conventional@21.3.0 commitlint --from "${1:-55b6d55}" --to HEAD
bash scripts/gate-negatives.sh
if [ -d research/clones ]; then python3 -I research/check_clones.py; fi
echo "gate: ok"
