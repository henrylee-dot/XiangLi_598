#!/usr/bin/env bash
# Starts the MINI control panel and opens it in the browser.
#   ~/ws_mini/control_panel/start.sh            (or double-click the shortcut from install_shortcut.sh)
# Close it with Ctrl+C here or by closing this window: any active run is stopped (torque off).
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS="$(dirname "$HERE")"
PORT="${MINI_PANEL_PORT:-8598}"
URL="http://localhost:$PORT"

[ -f /opt/ros/noetic/setup.bash ] && source /opt/ros/noetic/setup.bash
[ -f "$WS/devel/setup.bash" ] && source "$WS/devel/setup.bash"
mkdir -p "$WS/recordings"

if curl -s -o /dev/null "$URL/api/status" 2>/dev/null; then
  echo "Control panel already running at $URL"
else
  python3 -u "$HERE/server.py" &
  SERVER=$!
  trap 'kill -INT $SERVER 2>/dev/null; wait $SERVER' INT TERM HUP
  for _ in $(seq 40); do curl -s -o /dev/null "$URL/api/status" && break; sleep 0.25; done
fi

if [ -z "$MINI_PANEL_NO_BROWSER" ]; then
  if grep -qi microsoft /proc/version 2>/dev/null; then
    cmd.exe /c start "" "$URL" >/dev/null 2>&1 || wslview "$URL" >/dev/null 2>&1
  else
    xdg-open "$URL" >/dev/null 2>&1 &
  fi
fi
[ -n "$SERVER" ] && wait $SERVER
