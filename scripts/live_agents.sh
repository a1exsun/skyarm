#!/usr/bin/env bash
# Keep the live 3D view up on this Mac with two launchd user agents, restarted on exit:
#   com.skyarm.live-tunnel  ssh -N forward of the second Mac's loopback station stream to 127.0.0.1:8781
#   com.skyarm.live-web     sim.live_view on http://127.0.0.1:8782/ (logs in sim/out/live/web.log)
# Usage: scripts/live_agents.sh [install | remove]. Nothing listens beyond 127.0.0.1 on either Mac.
set -euo pipefail
cd "$(dirname "$0")/.."
repo=$PWD
agents=$HOME/Library/LaunchAgents
host=${SKYARM_REMOTE:?set SKYARM_REMOTE to the ssh target of the second Mac}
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

for label in com.skyarm.live-tunnel com.skyarm.live-web; do
  launchctl bootout "gui/$(id -u)/$label" 2>/dev/null || true
  rm -f "$agents/$label.plist"
done
[ "${1:-install}" = remove ] && exit 0
plist com.skyarm.live-tunnel /usr/bin/ssh -N -o BatchMode=yes -o ExitOnForwardFailure=yes -o ServerAliveInterval=15 \
  -o ServerAliveCountMax=3 -L 127.0.0.1:8781:127.0.0.1:8781 "$host"
plist com.skyarm.live-web "$repo/sim/.venv/bin/python" -m sim.live_view
for label in com.skyarm.live-tunnel com.skyarm.live-web; do
  launchctl bootstrap "gui/$(id -u)" "$agents/$label.plist"
done
echo "live view: http://127.0.0.1:8782/"
