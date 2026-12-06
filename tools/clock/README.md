# Drone clock synchronization

Paired plans start at a shared wall-clock time, so both drones follow the laptop's clock
with chrony. The laptop's peer relay measures the drone-to-drone offset from the plan
status stamps; the handshake proposes and accepts plans only while it is within 250 ms
(`CLOCK_OFFSET_LIMIT_S` in `coordination.py`).

Why: until 2026-12-05 the drones set their clocks independently from internet NTP servers
over the hotspot (about 190 ms of network delay) and drifted 50-70 ms apart; the leader then
refused to plan after takeoff. A timesyncd stopgap (both drones on `time.google.com`) did not
hold them within 50 ms, so this setup replaced it.

## Laptop (macOS): always-on time server

```sh
brew install chrony
sudo bash tools/clock/install_laptop.sh
```

This installs a launchd service (`edu.psu.pals.chronyd`) that starts at boot and serves the
laptop's clock on UDP 123 with `chronyd -x`, so it never adjusts the laptop's own clock.
Allow incoming connections if the macOS firewall asks. Log: `/var/log/pals-chronyd.log`.
Uninstall: `sudo launchctl bootout system/edu.psu.pals.chronyd` and delete
`/Library/LaunchDaemons/edu.psu.pals.chronyd.plist`.

## Each drone (Pi host, not the ROS container; the container uses the host clock)

```sh
sudo bash ~/catkin_ws/psu-hri-capstone-f26/tools/clock/install_drone.sh   # or pass the laptop's IP
```

It installs chrony, turns off systemd-timesyncd (and removes the 2026-12-05 timesyncd
stopgap), writes `/etc/chrony/chrony.conf` from `drone.conf` with the laptop's address
(default `Jacobs-MacBook-Air.local`; the laptop's IP changes between sessions), and waits until
`chronyc sources` marks the laptop `^*`. The drones follow the laptop only: without it their
clocks free-run and the 250 ms check refuses paired plans. Restart the ROS nodes afterwards.

## Before a paired run

Start the laptop's chronyd before powering the drones. On each drone, `chronyc sources`
should mark the laptop `^*` and `chronyc tracking` should show a system time offset
under a few ms. Start ROS nodes only after that: chrony steps the clock only in its
first 3 updates, and a step under running nodes breaks their timestamp checks. If a
drone booted without the laptop, stop its nodes, run `sudo chronyc makestep`, then start them.

The leader logs `peer clock +X ms` with each proposed plan and the follower with each
accepted one.

## Limitations

- The relay's estimate is off by the difference between the two drones' fastest
  delivery times (a few ms in simulation).
- It reacts to a peer clock moving ahead immediately, but to one moving back only
  after its 5 s window.
- The offset is checked when a plan is proposed and accepted, not during the action.
