# Drone clock synchronization

Chrony keeps both drones on the laptop's clock so actions start together.
The relay estimates the clock difference from plan status timestamps.
When the leader proposes a plan and the follower accepts it, that
difference must be at most 250 ms
([`CLOCK_OFFSET_LIMIT_S`](../../src/flight/coordination.py)).

## Before a paired run

1. Start `chronyd` on the laptop before powering on the drones.
2. On each drone, check that `chronyc sources` shows `^*` next to the laptop
   and `chronyc tracking` reports a clock difference below a few milliseconds.
3. Only then start ROS nodes. Chrony can jump the clock forward or back
   during its first three updates. A jump breaks timestamp checks in running nodes.

If a drone started without the laptop, stop its nodes, run
`sudo chronyc makestep` and restart the nodes.

The leader logs `peer clock +X ms` when it proposes a plan. The follower
logs it when it accepts.

## Set up the laptop (macOS)

```sh
brew install chrony
sudo bash tools/clock/install_laptop.sh
```

At boot, the launchd service `edu.psu.pals.chronyd` shares the laptop's
time on UDP port 123. `chronyd -x` leaves the laptop clock unchanged.
Allow incoming connections if prompted. Logs are in `/var/log/pals-chronyd.log`.

To uninstall, run `sudo launchctl bootout system/edu.psu.pals.chronyd` and delete
`/Library/LaunchDaemons/edu.psu.pals.chronyd.plist`.

## Set up each drone

Run the installer on the Pi host. The ROS container shares the host clock.

```sh
sudo bash ~/catkin_ws/psu-hri-capstone-f26/tools/clock/install_drone.sh   # or pass the laptop's IP
```

The installer sets up chrony, disables systemd-timesyncd and removes the
2026-12-05 workaround. It builds `/etc/chrony/chrony.conf` from
[`drone.conf`](drone.conf) and the laptop's address. The default is
`Jacobs-MacBook-Air.local` because the IP address changes between sessions.

Restart ROS nodes once the installer sees `^*` for the laptop in `chronyc sources`.
The laptop is the only time source. Without it, the clocks drift and paired
plans fail the 250 ms check.

## Limits of the offset check

- The estimate is off by the difference between the drones' fastest
  message delivery times, a few milliseconds in simulation.
- The relay detects forward jumps immediately. Backward jumps take
  the full 5 s window to register.
- The drones check the offset only when proposing and accepting a plan.

## Why use the laptop clock?

Until 2026-12-05, each drone used a separate internet time server over
the hotspot. Network delay was about 190 ms. The clocks drifted 50–70 ms
apart and the leader refused to plan after takeoff. Even using `time.google.com`
on both drones, timesyncd failed to keep them within 50 ms. The team
switched to chrony.
