#!/usr/bin/env bash
# Keep the live 3D view up on this Mac with two launchd user agents, restarted on exit:
#   com.skyarm.live-tunnel  ssh -N forward of the second Mac's loopback station stream to 127.0.0.1:8781
#   com.skyarm.live-web     sim.live_view on http://127.0.0.1:8782/ (logs in sim/out/live/web.log)
# The probe set is separate, so installing it never restarts the two above:
#   com.skyarm.probe-tunnel ssh -N forward of the second Mac's cockpit/probe.py event stream to 127.0.0.1:8785
#   com.skyarm.probe-web    cockpit.probe_view on http://127.0.0.1:8783/ (logs in sim/out/live/probe-web.log)
# Usage: SKYARM_REMOTE=<ssh target of the second Mac> scripts/live_agents.sh [install | remove] [live | probe].
# Nothing listens beyond 127.0.0.1 on either Mac.
set -euo pipefail
cd "$(dirname "$0")/.."
repo=$PWD
agents=$HOME/Library/LaunchAgents
mkdir -p sim/out/live "$agents"

plist() {
  local label=$1 && shift
  {
    printf '<?xml version="1.0" encoding="UTF-8"?>\n<plist version="1.0"><dict>\n'
    printf '<key>Label</key><string>%s</string>\n<key>ProgramArguments</key><array>\n' "$label"
    printf '<string>%s</string>\n' "$@"
    printf '</array>\n<key>WorkingDirectory</key><string>%s</string>\n' "$repo"
    printf '<key>RunAtLoad</key><true/>\n<key>KeepAlive</key><true/>\n<key>ThrottleInterval</key><integer>5</integer>\n'
    printf '<key>StandardOutPath</key><string>%s/sim/out/live/%s.log</string>\n' "$repo" "${label##*.}"
    printf '<key>StandardErrorPath</key><string>%s/sim/out/live/%s.log</string>\n</dict></plist>\n' "$repo" "${label##*.}"
  } >"$agents/$label.plist"
}

case "${2:-live}" in
  live) set -- "${1:-install}" live 8781 sim.live_view 8782 ;;
  probe) set -- "${1:-install}" probe 8785 cockpit.probe_view 8783 ;;
  *) echo "unknown set $2; use live or probe" >&2 && exit 2 ;;
esac
[ "$1" = remove ] || host=${SKYARM_REMOTE:?set SKYARM_REMOTE to the ssh target of the second Mac}
for label in "com.skyarm.$2-tunnel" "com.skyarm.$2-web"; do
  launchctl bootout "gui/$(id -u)/$label" 2>/dev/null || true
  rm -f "$agents/$label.plist"
done
[ "$1" = remove ] && exit 0
plist "com.skyarm.$2-tunnel" /usr/bin/ssh -N -o BatchMode=yes -o ExitOnForwardFailure=yes -o ServerAliveInterval=15 \
  -o ServerAliveCountMax=3 -L "127.0.0.1:$3:127.0.0.1:$3" "$host"
plist "com.skyarm.$2-web" "$repo/sim/.venv/bin/python" -m "$4"
for label in "com.skyarm.$2-tunnel" "com.skyarm.$2-web"; do
  launchctl bootstrap "gui/$(id -u)" "$agents/$label.plist"
done
echo "$2 view: http://127.0.0.1:$5/"
