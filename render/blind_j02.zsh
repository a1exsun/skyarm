#!/bin/zsh
# J02 round-one blind set offline replay preview. Run from the repository root. Outputs stay in render/out (ignored).
set -eu
export TMPDIR="$PWD/render/out" PYTHONDONTWRITEBYTECODE=1 VECLIB_MAXIMUM_THREADS=1
export BLENDER_USER_CONFIG="$TMPDIR/config" BLENDER_USER_SCRIPTS="$TMPDIR/scripts" BLENDER_USER_EXTENSIONS="$TMPDIR/extensions"
out=render/out/blind_j02
mkdir -p $out
py=(nice -n 18 sim/.venv/bin/python -I render/blind_j02.py)
$py plan > $out/plan.log
function one() {
  # Rendered items are kept; delete render/out/blind_j02_item_NN to render it again.
  [[ -e render/out/blind_j02_item_$(printf %02d $1) ]] && return 0
  nice -n 18 /Applications/Blender.app/Contents/MacOS/Blender -b --factory-startup -noaudio -t 2 \
    --python-exit-code 1 --python render/blind_scene.py -- $out/plan.json $1 80 6 \
    > $out/item_$(printf %02d $1).log 2>&1
}
for w in 0 1 2 3; do
  (for i in {1..28}; do (( i % 4 == w )) && one $i; done) &
done
wait
movie=render/out/j02_blind_r1_preview.mp4
$py rgb | nice -n 18 ffmpeg -v error -y -f rawvideo -pix_fmt rgb24 -s 1920x1080 -r 24 -i - -an \
  -c:v libx264 -preset veryfast -crf 23 -pix_fmt yuv420p -movflags +faststart $movie
ffmpeg -v error -i $movie -f rawvideo -pix_fmt rgb24 - | $py verify > $out/verify.json
$py sheet render/out/j02_blind_r1_overview.png
