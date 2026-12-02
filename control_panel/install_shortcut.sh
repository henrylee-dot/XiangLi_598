#!/usr/bin/env bash
# Creates a double-click shortcut for the control panel (run once).
#   Native Ubuntu: an app-menu / desktop entry "MINI Control Panel"
#   WSL2:          "MINI Control Panel.bat" on the Windows desktop
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
chmod +x "$HERE/start.sh"
if grep -qi microsoft /proc/version 2>/dev/null; then
  DESK="$(wslpath "$(powershell.exe -NoProfile -Command '[Environment]::GetFolderPath("Desktop")' | tr -d '\r')")"
  BAT="$DESK/MINI Control Panel.bat"
  printf '@echo off\r\ntitle MINI Control Panel (close this window to stop the panel)\r\nwsl.exe -d %s -e bash -lc "%s"\r\n' \
    "$WSL_DISTRO_NAME" "$HERE/start.sh" > "$BAT"
  echo "Created: $BAT"
else
  APP="$HOME/.local/share/applications/mini-control-panel.desktop"
  mkdir -p "$(dirname "$APP")"
  cat > "$APP" <<DESK
[Desktop Entry]
Type=Application
Name=MINI Control Panel
Comment=Start, stop and record the ROBOTIS MINI imitation
Exec=bash -lc '$HERE/start.sh'
Terminal=true
Icon=applications-science
Categories=Development;Robotics;
DESK
  chmod +x "$APP"
  [ -d "$HOME/Desktop" ] && cp "$APP" "$HOME/Desktop/" && chmod +x "$HOME/Desktop/mini-control-panel.desktop"
  echo "Created: $APP"
fi
