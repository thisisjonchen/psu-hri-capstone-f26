# Drone clock synchronization

Paired plans start at a shared wall-clock time, so both drones follow the laptop's clock
with chrony. The laptop's peer relay measures the drone-to-drone offset from the plan
status stamps; the handshake proposes and accepts plans only while it is within 50 ms
(`CLOCK_OFFSET_LIMIT_S` in `coordination.py`).

Not yet verified on the drones or with chrony on macOS.

## Current setup: both drones follow one internet time server (in use since 2026-12-05)

Until chrony is set up, both drones keep `systemd-timesyncd` but follow the **same**
server, `time.google.com`. Before this, each drone used a different
`2.debian.pool.ntp.org` server and the drones ended up 65-70 ms apart, over the 50 ms limit
(the leader refused to plan after takeoff). With one server they measured about 2 ms apart.

Install on each drone (Pi host; needs internet through the hotspot). The file stays in
place across reboots and node restarts:

```sh
sudo mkdir -p /etc/systemd/timesyncd.conf.d
sudo cp ~/catkin_ws/psu-hri-capstone-f26/tools/clock/timesyncd-pals.conf /etc/systemd/timesyncd.conf.d/pals.conf
sudo systemctl restart systemd-timesyncd
timedatectl show-timesync | grep ServerName   # expect time.google.com
timedatectl timesync-status | grep Offset      # both drones should show about the same offset
```

To undo: `sudo rm /etc/systemd/timesyncd.conf.d/pals.conf && sudo systemctl restart systemd-timesyncd`.
The chrony setup below replaces this when the laptop serves time.

## Laptop (macOS)

```sh
brew install chrony
sudo chronyd -x -d -f tools/clock/laptop.conf   # keep running during flights
```

Allow incoming connections if the macOS firewall asks (UDP 123).

## Each drone (Pi host, not the ROS container; the container uses the host clock)

Replace `LAPTOP_ADDRESS` in `drone.conf` with the laptop's IP address or `.local` name, then:

```sh
sudo timedatectl set-ntp false   # stop systemd-timesyncd
sudo apt-get install chrony
sudo cp drone.conf /etc/chrony/chrony.conf
sudo systemctl restart chrony
```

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
