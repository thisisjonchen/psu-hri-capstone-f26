#!/bin/bash
# Make this drone's clock follow the laptop's chrony server only (run on the Pi host, not the
# ROS container; the container uses the host clock). Needs internet once for apt.
#   sudo bash tools/clock/install_drone.sh [LAPTOP_ADDRESS]   (default Jacobs-MacBook-Air.local)
# Replaces systemd-timesyncd. Restart the ROS nodes afterwards: chrony may step the clock
# once in its first updates, which breaks running nodes' timestamp checks.
set -euo pipefail

[ "$(id -u)" = 0 ] || { echo "Run with sudo: sudo bash $0 [LAPTOP_ADDRESS]" >&2; exit 1; }
LAPTOP=${1:-Jacobs-MacBook-Air.local}
HERE=$(cd "$(dirname "$0")" && pwd)

getent hosts "$LAPTOP" >/dev/null || { echo "Cannot resolve $LAPTOP; pass the laptop's IP address" >&2; exit 1; }

if ! dpkg -s chrony >/dev/null 2>&1; then
    apt-get update -qq
    DEBIAN_FRONTEND=noninteractive apt-get install -y -qq chrony
fi

# The 2026-12-05 stopgap: both drones following time.google.com through timesyncd.
rm -f /etc/systemd/timesyncd.conf.d/pals.conf
timedatectl set-ntp false 2>/dev/null || true
systemctl disable --now systemd-timesyncd 2>/dev/null || true

sed "s/LAPTOP_ADDRESS/$LAPTOP/" "$HERE/drone.conf" > /etc/chrony/chrony.conf
systemctl enable chrony >/dev/null 2>&1 || true
systemctl restart chrony

for _ in $(seq 1 15); do
    sleep 2
    if chronyc -n sources 2>/dev/null | grep -q '^\^\*'; then
        chronyc -n sources
        chronyc tracking | grep -E 'Reference ID|System time|Last offset|Leap status'
        echo "Following the laptop. Restart the ROS nodes before flying."
        exit 0
    fi
done
chronyc -n sources || true
echo "Not yet following $LAPTOP: is the laptop's chronyd running and UDP 123 allowed?" >&2
exit 1
