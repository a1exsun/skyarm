#!/bin/zsh
# One local job. Run from the repository root after the render slot opens.
set -eu
case "${1-}" in
  flip) bundle=flip_300_rest_931761b; out=render/out/dual_1080 ;;
  window) bundle=window170216; out=render/out/window_1080 ;;
  *) echo 'usage: zsh render/film.zsh flip|window' >&2; exit 2 ;;
esac
edit=render/$1.json
export TMPDIR="$PWD/render/out" PYTHONDONTWRITEBYTECODE=1 VECLIB_MAXIMUM_THREADS=1
export BLENDER_USER_CONFIG="$TMPDIR/config" BLENDER_USER_SCRIPTS="$TMPDIR/scripts"
export BLENDER_USER_EXTENSIONS="$TMPDIR/extensions"
mkdir -p "$out"
nice -n 18 sandbox-exec -p "(version 1)(allow default)(deny file-read* (subpath \"$PWD/sim\")(subpath \"$PWD/cockpit\"))" \
  /Applications/Blender.app/Contents/MacOS/Blender -b --factory-startup -noaudio -t 2 \
  --python-exit-code 1 --python render/scene.py -- --bundle "render/out/bundle/$bundle" \
  --edit "$edit" --out "$out" --fps 24 --device METAL --threads 2 --res 1920x1080 --samples 12 \
  >"$out/blender.log" 2>&1
nice -n 18 sim/.venv/bin/python -I render/verify_film.py "$edit" "$out"
