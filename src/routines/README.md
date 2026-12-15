# Flight routines

The dashboard lists every `.py` file in this folder under **Routines**.
Choose a routine, select the drones, enter the arguments and click **Run**.

## Choose a routine

| | Solo | Paired |
| --- | --- | --- |
| Drones | Connect one drone. Solo takeoff fails if both are connected. | Select both drones and click **Run** once. |
| File | Any name, such as [`hover.py`](hover.py) | `paired_*.py` |
| Takeoff | `drone.takeoff()` starts when the routine runs. | The leader sets a shared start time with `pair.takeoff(h)`. |
| Code | Call `Drone` methods. | Use `Leader` on drone1 and `Follower(drone).run()` on drone2. |

The dashboard cannot synchronize two solo flights. In paired flight,
drone1 proposes each action and waits for drone2 to accept.

### Paired routines

| Routine and arguments | What the drones do |
| --- | --- |
| `paired_hover.py --fly [--height 0.5] [--seconds 10]` | Take off, hold X/Y for the requested time and land together. |
| `paired_move.py --fly --x X --y Y [--height 0.5] [--log]` | Measure spacing, take off, move the pair's midpoint to (X, Y) and land. |
| `paired_transport.py --fly [--log] [--attempts 3] [--tag-veto]` | Take off, center on the payload, pick it up and check both hooks. Find the drop-off, fly halfway there, finish the approach and land. |

Start at the same Y coordinate, at least 0.5 m apart along X. For pickup,
match the 0.762 m hook spacing. See [board and cord settings](../params/coordination.yaml).

For paired move and transport, `--log` saves [decisions and 10 Hz state data](../../tools/diagnostics/ROUTINE_LOGS.md)
in `recordings/runs/`.

## Paired transport

Both drones need the Payload node and
[`params/payload_classifier.json`](../params/payload_classifier.json).
Drone1 decides whether to carry the payload using reports from both drones.
The dashboard relays drone2's reports. No separate coordinator is needed.

The pair takes off to 1.0 m, sweeps at 0.9 m and carries at 1.25 m.
Each pickup pause lasts 2 s.

### How the leader checks pickup

After pickup, both drones hold position for 5 s. Each estimates the chance
that its hook caught the payload. The leader averages the valid estimates
in log-odds to get one score per hook.

| What the leader sees | What the pair does |
| --- | --- |
| Either drone has no valid estimate or its latest one is older than 1 s | Land together. |
| Either score is below 0.6 | Back up to 0.30 m behind the original pickup point and retry. |
| Both scores are at least 0.6 | Carry the payload unless the tag check triggers a retry. |

`--attempts` sets the maximum number of attempts (1–5, default 3).
If the last attempt fails, both drones land.

The tag check is advisory by default. With `--tag-veto`, the pair retries
if a reliably tracked payload tag fails to rise with the drones. The tag
thresholds still need flight testing.

### Simulated tags and dashboard display

Supply either or both sets of room coordinates in meters.

- `--sim-payload X Y` skips physical hook verification.
- `--sim-drop-off X Y` skips the search.

Before takeoff, the routine checks both drones' centering, sweep and
drop-off targets. Real and simulated pickups use the same path checks.

The dashboard shows tags when a camera sees them, the payload with the
first horizontal path and the drop-off within 1 m of the pair. These
display rules do not affect flight.

The map traces centering, pickup, search hops, delivery and landing for
each drone. Vertical moves appear as one X/Y point. Disarming clears the paths.

## Writing routines

Routines choose the order of actions. [`Drone`](../flight/drone_controller.py)
handles flight control, sensor checks and watchdogs.

### Solo template

```python
rospy.init_node('my_routine', disable_signals=True)
drone = Drone()
drone.ready()                    # disarmed, sensors fresh, battery OK
try:
    drone.takeoff(hold_xy=True)  # refused if the other drone is connected; climbs, holds X/Y
    drone.hover(3.0)
finally:
    drone.finish(hold_xy=True)   # always land/disarm, even after an error
```

See [`hover.py`](hover.py) for argument parsing. It requires `--fly` to fly.

### Paired template

`coordination.identity()` reads `ROS_MASTER_URI` to assign roles. Keep
both drones connected so the dashboard can relay plans and status.

[Synchronize the clocks](../../tools/clock/README.md). The drones start each
action together. At proposal and acceptance, the relay must report a clock
difference of at most 250 ms. Start both routines within 60 s of each other
(`PEER_WAIT_S`). See [`paired_hover.py`](paired_hover.py).

```python
from flight import actions             # registers the blocks; required on both drones
from flight.coordination import LEADER, Follower, Leader, identity

drone.ready()
try:
    if identity() == LEADER:
        pair = Leader(drone, lead_s=10, hold_s=30)   # defaults for every block
        pair.takeoff(0.5)
        pair.land(hold_s=5)            # per-call override; any block: pair.<name>(*params)
        pair.wait_for(condition, timeout, what)  # hover between plans until true; raises after timeout
        pair.finish()                  # follower's run() returns
    else:
        Follower(drone).run()          # executes the leader's plans until it finishes
finally:
    drone.finish(hold_xy=True)         # lands unsynchronized if a block failed
```

### Timing and failures

1. **Ready.** Both drones must be disarmed on the ground or hovering
   with `lock_xy()` to propose or accept a plan.
2. **Lead time** (`lead_s`, 1–60 s). The follower must accept at least
   0.5 s before the start. The leader must receive acceptance at least
   0.3 s before the start.
3. **Action.** Each drone must see the other report `executing` within
   3 s of the start. Status must never be over 3 s old. The leader waits
   for both drones to finish.
4. **Hold time** (`hold_s`, 0–300 s). Both hold X/Y and land if the next
   plan has not started by `end + hold_s`.

Propose the next plan immediately. Use `lead_s` to wait. Avoid `drone.hover()`
and other `Drone` motion calls between blocks.

To hover at height `h` for `N` seconds, call `pair.takeoff(h, hold_s=N + 5)`,
then `pair.land(lead_s=N, hold_s=5)`. The pair holds X/Y until landing starts.

| Problem | Response |
| --- | --- |
| Missed target at a move deadline or pickup phase boundary | Raise an error and start landing recovery. |
| Takeoff or altitude change fails to settle in time | Log `missed` and continue. |
| Action runs too long | Log a warning. |

The routine fails if a drone rejects a plan, accepts too late, fails or
loses contact. It also fails on low battery, a sensor gap over 3 s
(`Drone.SENSOR_LOSS_SECONDS`) or separation below 0.5 m in flight.
On failure, the routine raises `RuntimeError`, alerts the other drone
and lands each drone through `finally: drone.finish()`.

The flight controller's watchdog acts after 1 s without range, state or PID
messages, or 3 s without the dashboard heartbeat. It holds the drone level
at a fixed throttle below the last command. It disarms on a fresh floor
reading or after 5 s. Fixed throttle cannot guarantee a descent rate.

## Drone methods

Use meters, seconds and degrees. On the drone, X points right, Y forward
and Z up. The UWB room frame is `map`. Yaw increases counterclockwise.
At 0° the drone faces +Y. At 180° it faces −Y.

| Call | Behavior |
| --- | --- |
| `ready()` | Wait for the flight nodes, sensors and battery while disarmed on the ground. |
| `takeoff(hold_xy=False)` | Solo only. Refuse takeoff if telemetry from the other drone arrived in the last 1 s. Otherwise arm and climb to `takeoff_height` (0.25 m). |
| `hover(seconds)` | Hold the `lock_xy()` anchor. |
| `lock_xy()` / `unlock_xy()` | Hold or release the current position using local odometry. |
| `move_to_altitude(height)` | Climb or descend to the height measured by the downward sensor. |
| `move(x, y, z)` | Move relative to the body using local odometry. Unlock X/Y first. |
| `move_forward(m)` | Call `move(y=m)`. |
| `move_to(x, y, 'map')` | Fly to a room waypoint using the UWB pose while maintaining height. Unlock X/Y first. |
| `land(hold_xy=False, check=None, deadline=None)` | Descend and disarm within 5 cm of the ground or after 1 s of stalled descent below 10 cm. The default timeout is at least 10 s. |
| `finish(hold_xy=False)` | Land if flying. Otherwise disarm. Use in `finally`. |
| `takeoff_at(height, start, end, check)` | Timed takeoff for the paired `takeoff` action. |
| `move_to_altitude_at(height, start, arrive, end, check)` | Timed height change for `move_to_altitude`. |
| `takeoff_seconds(height)` / `landing_seconds()` | Estimate time to arm and climb from the ground or descend from the current height for paired actions. |
| `move_to_at(x, y, start, arrive, end, check)` | Timed room move for the paired `move_to` action. |
| `room_xy()` / `peer_xy()` | Return this drone's room position or the other drone's position from the relay. |
| `check_in_room(points)` | Raise an error if any point falls outside the area bounded by the four anchors. |

Movement calls wait for completion. Timeouts, stalled moves, stale sensor
data, low battery and mode changes raise `RuntimeError`. The routine lands
through `finally: drone.finish()`. For `move` and `move_to`, a `check=`
callback runs every cycle and can raise an error to stop the move.

## AprilTags

Each `Drone` merges its readings with `PeerState.tags` for this run.
Chrony keeps the clocks in sync so each drone can keep the newest reading
per tag. The dashboard shows drone1's table, or drone2's if drone1 disconnects.

- `drone.tag_xy(Drone.PAYLOAD_TAG_ID)` returns room coordinates (x, y) or
  raises an error if neither drone has seen the tag.
- `drone.set_tag(id, x, y)` places a tag manually.
- On the leader, `drone.set_payload_attached()` makes the payload follow the
  pair's midpoint and ignores payload sightings until disarm.

## Paired actions

The [coordination code](../flight/coordination.py) schedules each
[paired action](../flight/actions.py) on both drones. See
[flight architecture](../flight/README.md) to add a block.

### Takeoff

Call `ready()` before `takeoff`. Pass `takeoff` a finite, positive `[height]`
in meters. Each drone needs at least 15.2 V and fresh local and room EKF estimates.

Both arm at the scheduled start. After 1 s, they lock X/Y and climb at
`takeoff_rate` (0.25 m/s in [flight settings](../params/flight.yaml)).
Each settles after 1 s within the altitude tolerance, then holds.

The leader allows 1 s to arm plus the solo takeoff window of 20 s
(`Drone.TAKEOFF_TIMEOUT_SECONDS`) so the payload has time to lift.
The next plan can start once both drones finish.

### Landing

`land` takes no parameters. Both drones must be flying with X/Y locked.
They hold X/Y during descent and disarm by the deadline, either within
5 cm of the ground or after 1 s of stalled descent below 10 cm.

The leader allows its own descent time, a 1 s stall and 10 s extra.
Each drone rejects a plan that leaves too little time for its descent.
Below `landing_slow_height_m`, the rate changes from `landing_rate` to
`landing_final_rate`. See [flight settings](../params/flight.yaml).

### Horizontal movement

On the ground, `actions.measure_spacing(drone)` averages the distance
between drones over 1 s to set `D` once at startup. Paired move calls
`pair.takeoff(h)`, `pair.move_to(X, Y, D)` and `pair.land()`.

`move_to` takes `[x, y, d]` or `[x, y, d, speed]`. Use the measured spacing
`d` (at least 0.5 m). Speed must be above 0 and at most 0.25 m/s
(default 0.20 m/s).

- **Targets.** The pair's midpoint moves to (x, y). The drone with the
  lower X goes to `x − d/2` so the drones keep their left-to-right order.
- **Checks.** Both targets must lie inside the anchor outline. The drones
  must be in the planned order and at least 0.25 m apart along X.
  Each drone rejects the plan if any check fails.
- **Flight.** Even after drifting, each drone flies straight to its target.
  Velocity is `move_gain` (0.5) times the position error, capped at plan speed.
- **Arrival.** Within 6 cm on each axis, the drone holds its target.
  The leader can continue when both finish (`finishes_early`).
- **Deadline.** The leader divides the longer path by speed and adds 10 s. A drone
  also passes if it stays within 0.15 m (`move_tolerance_m`) for the last
  1 s. If either misses, both land.

### Altitude change

Use `move_to_altitude` in flight with a finite, positive `[height]` in meters.
Both drones hold X/Y. The target height changes smoothly. After a fraction
`u` of the move time, it has covered `s = (1 − cos πu)/2` of the height change.

The leader divides its height change by 0.10 m/s. Once the target reaches
the requested height, the plan allows another 15 s for the payload to rise.
Each drone rejects average speeds above 0.12 m/s. Peak speed is about
0.19 m/s, below the 0.2 m/s descent limit. The routine logs missed
altitude or settling targets and continues.

### Pickup

Call `pick_up` in flight with
`[x, y, d, low, high, sweep speed, vertical speed, pause]`.
The drones agree on one schedule for all three phases.

1. Lower to `low` while holding X/Y, then pause.
2. Sweep the midpoint to (x, y) with the drones `d` apart on the same sides
   as in `move_to`. The setpoint moves at constant speed. Pause again.
3. Climb to `high` and pause.

Vertical speed stays constant at up to 0.2 m/s. The leader times vertical
moves from its own height change and the sweep from the longer path.
Each drone rejects a schedule it cannot meet.

Both follow the clock. If either misses the position or altitude tolerance
at a phase boundary, the plan fails before the next phase. Both must
report completion before the routine continues.

## Troubleshooting

If a routine will not start or stops early, read its terminal output. Check
the PID and FC windows for refusals.

| Message | Cause or action |
| --- | --- |
| `Both drones are connected; solo routines fly one drone` | The solo routine received `/pidrone/coordination/peer` within 1 s. Use a `paired_*` routine or disconnect the other drone in the dashboard. |
| `Cannot identify drone1/drone2 from ROS_MASTER_URI` | The host name must be `drone1` or `drone2` for a paired routine. |
| `drone2 cannot run the leader handshake` | The routine created `Leader` on drone2. Use `identity()` to choose the role, as in [paired hover](paired_hover.py). |
| `No actions registered` | Add `from flight import actions`. |
| `Peer routine or clock offset did not appear within 60 s` | The other routine did not start or the relay is down. Check the dashboard server and both connections. |
| `Peer plan status is stale` / `missing` | No status arrived over the relay or Wi-Fi for over 3 s. Each drone lands itself. |
| `Peer clock is X ms off` / `Clock offset to the peer is missing/stale` | The clocks differ by more than 250 ms or the relay has too few status messages. [Check chrony](../../tools/clock/README.md) on both drones. |
| `Plan N rejected: …` | Read the reason from the follower's `validate` check. Check the hold, battery, age of the EKF estimate and time allowed for descent. |
| `Plan N cancelled: no acceptance 0.3 s before start` | Acceptance arrived late. Increase `lead_s` or check the relay. |
| `No new plan started within the hold` | The leader missed the deadline at `end + hold_s`. |
| `Drones are X m apart, closer than 0.5 m` | Both land. During plans and holds, each drone checks the distance every cycle using the other drone's relayed position. |
| `X order does not match` / `not side by side` / `outside the anchor outline` | The pair is out of formation or too close to a wall. Reposition the drones or choose a midpoint that keeps both `x ± d/2` targets inside the anchors. |
| `Peer position is missing/stale` | The relay is not sending position and orientation data. |
| `Move did not end within 0.15 m …` / `Pick-up lower/sweep/climb …` | A drone missed its target. The routine stops delivery, alerts the other drone and starts landing recovery. |
| `Takeoff was not settled …; continuing` / `Landing was not confirmed` | The drone ran out of time. The routine logs a missed takeoff target and continues. **Unconfirmed landing requires manual recovery.** Compare logged heights with `takeoff_seconds` and `landing_seconds`. |
| FC `Refusing ARMED: preflight_unavailable` / `local_estimate_unavailable` | The PID controller has not reported readiness on `/pidrone/coordination/preflight` or the local EKF estimate is unavailable. |

Look for `Relaying peer telemetry.` or `Peer relay paused: …` in the dashboard
server log. The relay sends positions and orientations only when both drones
have recent, valid estimates on the same anchor map.

## Limitations

- Yaw drifts after initialization. UWB does not correct heading.
- Moves follow straight lines without path planning.
- The clock offset check remains unverified on the drones.
- Only `pair.land()` synchronizes landing. Each drone lands independently
  after a failure.
- The 0.5 m separation check skips cycles without a relayed peer position.
  It still needs flight testing.
- The solo takeoff check relies on the relay. It cannot detect two solo
  routines started from terminals while the dashboard is closed or before
  both drones know their positions.
