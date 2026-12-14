#!/bin/bash
# Install the laptop's chrony time server as an always-on macOS launchd service.
# Run once with sudo:  sudo bash tools/clock/install_laptop.sh
# It serves the laptop's clock to the drones (UDP 123) and never adjusts the laptop's own
# clock (chronyd -x). Re-run it to update; uninstall with:
#   sudo launchctl bootout system/edu.psu.pals.chronyd
#   sudo rm /Library/LaunchDaemons/edu.psu.pals.chronyd.plist
set -euo pipefail

[ "$(id -u)" = 0 ] || { echo "Run with sudo: sudo bash $0" >&2; exit 1; }
CHRONYD=/opt/homebrew/sbin/chronyd
[ -x "$CHRONYD" ] || { echo "Install chrony first: brew install chrony" >&2; exit 1; }

HERE=$(cd "$(dirname "$0")" && pwd)
CONF=/opt/homebrew/etc/chrony-pals.conf   # a stable copy, so moving the repo does not break it
LABEL=edu.psu.pals.chronyd
PLIST=/Library/LaunchDaemons/$LABEL.plist

install -m 644 "$HERE/laptop.conf" "$CONF"
mkdir -p /opt/homebrew/var/run/chrony   # chronyc's command socket

cat > "$PLIST" <<EOF
<?xml version="1.0" encoding="UTF-8"?>
<!DOCTYPE plist PUBLIC "-//Apple//DTD PLIST 1.0//EN" "http://www.apple.com/DTDs/PropertyList-1.0.dtd">
<plist version="1.0">
<dict>
  <key>Label</key><string>$LABEL</string>
  <key>ProgramArguments</key>
  <array><string>$CHRONYD</string><string>-x</string><string>-d</string><string>-f</string><string>$CONF</string></array>
  <key>RunAtLoad</key><true/>
  <key>KeepAlive</key><true/>
  <key>StandardErrorPath</key><string>/var/log/pals-chronyd.log</string>
</dict>
</plist>
EOF
chmod 644 "$PLIST"

launchctl bootout "system/$LABEL" 2>/dev/null || true
launchctl bootstrap system "$PLIST"
sleep 2
if pgrep -f "$CHRONYD" >/dev/null && lsof -nP -iUDP:123 | grep -q chronyd; then
    echo "chronyd is serving time on UDP 123 (log: /var/log/pals-chronyd.log)."
    echo "If macOS asks whether chronyd may accept incoming connections, choose Allow."
else
    echo "chronyd did not start; see /var/log/pals-chronyd.log" >&2
    exit 1
fi
