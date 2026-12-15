# Duckiedrone Wi-Fi startup

[`wifi.patch`](../patches/wifi.patch) is for DD24 Pi hosts that use `dhcpcd`,
`wpa_supplicant` and the Duckietown `wifi-access-point` Compose service.
It runs one DHCP client on `wlan0`, loads saved settings before connecting
and keeps Wi-Fi connected when the container starts. The launcher supports
client mode. A jumper selects access point mode.

## Apply

Disarm the drone and make sure the patch is on the Pi. Run these commands
as root on the Pi host. If Wi-Fi drops, use a console or Ethernet to reconnect.

```sh
set -e
patch_file=/home/duckie/catkin_ws/psu-hri-capstone-f26/tools/migration/patches/wifi.patch
backup=/var/backups/pals-wifi-startup
test ! -e "$backup"
test ! -e /etc/pals-wifi-client-launcher.sh
test ! -e /etc/systemd/system/wpa_supplicant.service.d/pals-client-config.conf
test -s /config/wpa_supplicant.conf
systemctl is-enabled --quiet wpa_supplicant.service
systemctl is-enabled --quiet dhcpcd.service

install -d -m 0700 "$backup/original"
cp -a --parents /etc/dhcpcd.conf /etc/network/interfaces.d/wlan0 \
    /data/autoboot/duckiedrone.yaml "$backup/original"
docker cp wifi-access-point:/launch/dt-wifi-access-point/default.sh \
    "$backup/original/etc/pals-wifi-client-launcher.sh"
cp -a "$backup/original" "$backup/staged"
mkdir -p "$backup/staged/etc/systemd/system/wpa_supplicant.service.d"
patch -d "$backup/staged" -p1 --batch --forward --fuzz=0 --dry-run < "$patch_file"
patch -d "$backup/staged" -p1 --batch --forward --fuzz=0 < "$patch_file"
bash -n "$backup/staged/etc/pals-wifi-client-launcher.sh"
docker-compose -p duckietown -f "$backup/staged/data/autoboot/duckiedrone.yaml" config --quiet

cp -a "$backup/staged/etc/dhcpcd.conf" /etc/dhcpcd.conf
cp -a "$backup/staged/etc/network/interfaces.d/wlan0" /etc/network/interfaces.d/wlan0
install -m 0755 "$backup/staged/etc/pals-wifi-client-launcher.sh" /etc/pals-wifi-client-launcher.sh
dropin=etc/systemd/system/wpa_supplicant.service.d/pals-client-config.conf
install -D -m 0644 "$backup/staged/$dropin" "/$dropin"
cp -a "$backup/staged/data/autoboot/duckiedrone.yaml" /data/autoboot/duckiedrone.yaml
docker-compose -p duckietown -f /data/autoboot/duckiedrone.yaml up -d --no-deps --no-build wifi-access-point
systemctl reboot
```

After reboot, check that SSH by hostname works throughout startup.
Run `ip -4 addr show dev wlan0` and look for one IPv4 lease.
Check that **Connect** works in the dashboard.

## Automatic hotspot reconnect

After applying the patch, install the timer from this folder as root on
the Pi host. It checks Wi-Fi one second after the timer starts and five seconds
after each check. If the Pi is disconnected or scanning, the timer asks
`wpa_supplicant` to retry the networks in `/config/wpa_supplicant.conf`.
To add a network, put its profile in that file. See the
[DD24 network guide](https://docs.duckietown.com/daffy/opmanual-dd24/drone-handling/network-configuration.html).

```sh
set -e
command -v iw
command -v wpa_cli
install -m 0755 pals-wifi-reconnect /usr/local/sbin/pals-wifi-reconnect
install -m 0644 pals-wifi-reconnect.service pals-wifi-reconnect.timer /etc/systemd/system/
systemctl daemon-reload
systemctl enable --now pals-wifi-reconnect.timer
```

Boot the Pi with the hotspot on and check SSH. Turn the hotspot off and
back on, then check that SSH works again. To disable retries, run
`systemctl disable --now pals-wifi-reconnect.timer`.

## Roll back

If you installed the timer, disable it first. Run these commands as root
on the Pi host to restore the saved files, recreate the original container
and reboot.

```sh
set -e
backup=/var/backups/pals-wifi-startup/original
cp -a "$backup/etc/dhcpcd.conf" /etc/dhcpcd.conf
cp -a "$backup/etc/network/interfaces.d/wlan0" /etc/network/interfaces.d/wlan0
cp -a "$backup/data/autoboot/duckiedrone.yaml" /data/autoboot/duckiedrone.yaml
rm -f /etc/systemd/system/wpa_supplicant.service.d/pals-client-config.conf
docker-compose -p duckietown -f /data/autoboot/duckiedrone.yaml up -d --no-deps --no-build wifi-access-point
rm -f /etc/pals-wifi-client-launcher.sh
systemctl reboot
```
