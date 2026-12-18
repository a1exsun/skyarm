#!/usr/bin/env bash
# pre-push hook: lint every commit this push would send, with the pinned commitlint and config of scripts/check.sh.
# Install once per clone: ln -s ../../scripts/pre-push.sh "$(git rev-parse --git-common-dir)/hooks/pre-push"
set -euo pipefail
root=$(git rev-parse --show-toplevel)
zero=0000000000000000000000000000000000000000
while read -r _ local _ remote; do
  [ "$local" = "$zero" ] && continue # deleting a ref sends no commits
  from=55b6d55
  if [ "$remote" != "$zero" ] && git cat-file -e "$remote^{commit}" 2>/dev/null; then from=$remote; fi
  # stdin carries the ref list; keep npx from reading it
  COMMITLINT_FROM=$from SKYARM_REV=$local "$root/scripts/check.sh" commits </dev/null
done
