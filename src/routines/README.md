# Routines

Each `.py` file here is listed under **Routines** in the dashboard and run on the
selected drones with the arguments typed there. Routines sequence `Drone` calls from
`../flight/drone_controller.py`; control, sensor checks and watchdogs stay in that class.

## Solo and paired routines

| | Solo (`hover_routine.py`, …) | Paired (`paired_*.py`) |
|---|---|---|
| Drones | One. Refused while both drones are connected to the dashboard. | Both, launched together with one Run. |
| Takeoff | `drone.takeoff()` starts when the routine runs. | `pair.takeoff(h)`: the leader's plan sets the shared start. |
| Calls | `Drone` methods | `Leader` block methods on drone1, `Follower(drone).run()` on drone2 |
| Name | anything | `paired_` prefix, so operators know to select both |

Never mix them: a solo routine cannot fly two drones in sync (the dashboard has no
synchronized start), and paired blocks wait for a follower.

## Template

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

Copy `hover_routine.py` for argument parsing; it requires `--fly` before flying.

## Drone methods

Units are meters, seconds and degrees. Body axes: x right, y forward, z up.
Room frame: `map` (UWB), yaw counterclockwise, 0 = facing +Y, 180 = facing -Y.

| Call | Does |
|---|---|
| `ready()` | Wait for flight nodes, sensors and battery while disarmed on the ground. |
| `takeoff(hold_xy=False)` | Solo only: refuse if peer telemetry arrived within 1 s, then arm and climb to `takeoff_height` (0.25 m). |
| `takeoff_at(height, start, end, check)` | Timed takeoff used by the paired `takeoff` action (see below). |
| `hover(seconds)` | Hover, holding the `lock_xy()` anchor. |
| `lock_xy()` / `unlock_xy()` | Hold / release the current position (local odometry). |
| `move_to_altitude(height)` | Climb or descend to a downward-range height. |
| `move(x, y, z)` | Move relative to the body (local odometry). Unlock X/Y first. |
| `move_forward(m)` | `move(y=m)`. |
| `move_to(x, y, 'map')` | Fly to a room waypoint (UWB pose), keeping height. Unlock X/Y first. |
| `land(hold_xy=False, check=None, deadline=None)` | Descend and disarm at ground + 5 cm, or after 1 s stalled below ground + 10 cm. Default timeout: at least 10 s. |
| `finish(hold_xy=False)` | Land if flying, else disarm; the safe `finally` exit. |
| `move_to_altitude_at(height, start, arrive, end, check)` | Timed height change used by the paired `move_to_altitude` action. |
| `takeoff_seconds(height)` / `landing_seconds()` | Arm + climb time from the ground; descent time from the current height. Used by paired blocks. |
| `move_to_at(x, y, start, arrive, end, check)` | Timed room move used by the paired `move_to` action (see below). |
| `room_xy()` / `peer_xy()` / `check_in_room(points)` | Own and peer room position (peer from the relay); raise if a point is outside the four-anchor outline. |

Movement calls block until done and raise `RuntimeError` on timeout, no progress,
stale sensors, low battery or a mode change; `finally: drone.finish()` then lands.
`move` and `move_to` accept `check=` (called each cycle, raise to abort).

## AprilTags

Shared tag table (one run only): each `Drone` merges its own camera map with the peer's
table from the relay (`PeerState.tags`); the newest reading of each tag wins.
`drone.tag_xy(Drone.PAYLOAD_TAG_ID)` returns room (x, y) or raises if no drone has seen it.
`drone.set_tag(id, x, y)` places a tag by hand. On the leader, `drone.set_payload_attached()`
makes the payload follow the pair's midpoint and ignores payload sightings until disarm.
The dashboard map shows drone1's table (drone2's if drone1 is disconnected). Readings
from different drones are ordered by their clocks (synchronized with chrony, `tools/clock/`).

## Paired routines (`../flight/coordination.py`, blocks in `../flight/actions.py`)

Select **both** drones and run a `paired_*.py` routine once. Each drone picks its role
from `ROS_MASTER_URI` (`coordination.identity()`): drone1 leads, drone2 follows. The
dashboard server's peer relay forwards plans and status between them, so both must
stay connected. The leader proposes each step; both start it at the same wall-clock
time. Clocks must be synchronized (`tools/clock/README.md`): plans are proposed and
accepted only while the relay's measured offset is within 250 ms. `paired_hover.py` is the reference routine:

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

- `lead_s` (1-60 s): the start is this far in the future. The follower accepts only
  with at least 0.5 s left; the leader runs only if it has the acceptance 0.3 s before.
- `hold_s` (0-300 s): after the action, both hold X/Y. If no next plan starts by
  `end + hold_s`, both land. Propose the next plan right away; use `lead_s` to wait.
  Don't call `drone.hover()` or other `Drone` motion between blocks.
- Plans are proposed and accepted only while held: disarmed on the ground, or flying
  with `lock_xy()`. Each drone must see the other report `executing` within 3 s of
  the start, with peer status never older than 3 s. Every block waits for both drones
  to report completion before the leader advances.
- A move off target at its deadline or a missed pickup phase raises and ends the
  routine through the existing landing recovery. Takeoff and altitude settling misses
  still log `missed` and continue; overruns warn. The routine allows sensor gaps up to
  3 s (`Drone.SENSOR_LOSS_SECONDS`). After 1 s without range, state or PID messages
  (3 s without the UI heartbeat), the flight-controller watchdog holds level below
  the last commanded throttle and disarms at fresh floor range or after 5 s.
  This fixed-throttle fallback cannot guarantee a descent rate.
- Failures that end the routine (rejection, late acceptance, lost or failed peer,
  a sensor gap over 3 s, low battery, drones closer than 0.5 m) raise `RuntimeError`,
  tell the peer, and `finally: drone.finish()` lands each drone.
- Both routines must start within 60 s of each other (`PEER_WAIT_S`).

Adding a block: follow the architecture, contract and checklist in `../flight/README.md`.

| Action | Routine params | Does |
|---|---|---|
| `takeoff` | `[height]` (finite, positive meters) | Arm at the start; at +1 s lock X/Y and fly; ramp to the height at `takeoff_rate` (`../params/flight.yaml`, 0.25 m/s); settle within the configured altitude tolerance for 1 s. The leader sets the action time to 1 s arm + 20 s (`Drone.TAKEOFF_TIMEOUT_SECONDS`, the solo takeoff's window), so a hooked payload has time to lift; each drone holds after settling, and the next plan can start once both are done. Requires `ready()`, battery >= 15.2 V and fresh EKF local and room estimates. |
| `land` | none | Descend holding X/Y; disarm at ground + 5 cm, or after 1 s stalled below ground + 10 cm, by the end. The leader sets the action time to its own descent time (`landing_rate`, then `landing_final_rate` below `landing_slow_height_m`, in `../params/flight.yaml`) + 1 s stall window + 10 s; each drone rejects a plan shorter than its own descent. Requires flight with the X/Y lock. |
| `move_to` | `[x, y, d]` or `[x, y, d, speed]` (d ≥ 0.5 m: pass `actions.measure_spacing(drone)`, measured once on the ground at routine start; speed cap 0-0.25 m/s, default 0.20) | Move to the room midpoint (x, y) with the drones d apart along room X: the drone at lower X takes `x − d/2`, so they never cross. Each drone flies straight at its target with velocity `move_gain` (0.5) × error, capped at the plan's speed. Arrival occurs within 6 cm on each axis; it then holds the planned room target. The leader plans the next step once both are done (`finishes_early`). The plan time is only a deadline: the longer of the two drones' paths / speed + 10 s. At the deadline, being within 0.15 m (`move_tolerance_m`) for the last 1 s also passes; otherwise both land. Targets come from the plan alone: a drone that has drifted out of formation still flies to its target. Each drone rejects the plan if either target is outside the anchor outline, or if the drones are not at least 0.25 m apart along X in the planned order. |
| `move_to_altitude` | `[height]` (finite, positive meters) | Both drones ease their height target from the current one to the height (same `s = (1 − cos πu)/2` profile), holding X/Y, arriving 15 s before the end (time for a lifted payload to come up); uses the configured altitude tolerance and settle time; a miss is logged and the routine continues. The leader sets the time to its own change / 0.10 m/s + 15 s; each drone rejects a plan that needs over 0.12 m/s for its own change (eased peak ~0.19 m/s, under the 0.2 m/s descent limit). Requires flight. |
| `pick_up` | `[x, y, d, low, high, sweep speed, vertical speed, pause]` | One handshake, then a fixed timeline from the shared start: lower to `low` holding X/Y, pause, sweep the midpoint to (x, y) d apart (sides as in `move_to`) with a setpoint moving at constant speed, pause, climb to `high`, pause. Heights ramp at the constant vertical speed (at most 0.2 m/s). The leader sets the phase times (its own height change, the longer drone path); each drone rejects a plan its own share can't meet. Drones follow the clock; a drone outside the configured position or altitude tolerance at a phase boundary fails the plan before proceeding. Both must report completion before the routine advances. Requires flight. |

### Paired routines available

| Routine | Leader calls |
|---|---|
| `paired_hover.py --fly [--height 0.5] [--seconds 10]` | `pair.takeoff(h, hold_s=N + 5)`, `pair.land(lead_s=N, hold_s=5)`; the drones hold X/Y during the land plan's lead time |
| `paired_move.py --fly --x X --y Y [--height 0.5] [--log]` | measure D, `pair.takeoff(h)`, `pair.move_to(X, Y, D)`, `pair.land()` |
| `paired_transport.py --fly [--log] [--attempts 3] [--tag-veto]` | Take off, center on the payload, lower, sweep, climb and verify both hooks. After a verified pickup, find the drop-off, approach it halfway then fully, and land. |

Transport currently takes off to 1.0 m, sweeps at 0.9 m, and carries at 1.25 m,
with 2 s pickup pauses. Both drones need the Payload node and
`params/payload_classifier.json`. The current dashboard relays drone2's reports
to drone1. No separate mission coordinator is needed.

After each pickup the pair holds for 5 s. The leader averages each drone's valid
hook estimates in log-odds. Both must reach 0.6. Missing estimates or a last
valid estimate older than 1 s lead to a paired landing. For a low score the pair
backs up to 0.30 m behind the original pickup point and tries again, landing
after the last attempt (`--attempts` accepts 1–5). The tag lift check is
advisory by default. `--tag-veto` also retries if a reliably observed payload
tag fails to rise with the pair. Its thresholds still need flight validation.

Add `--sim-payload X Y` and/or `--sim-drop-off X Y` (room meters) to supply
known tag positions from takeoff. A simulated payload skips physical hook
verification. A simulated drop-off skips the search.
The dashboard reveals tags on camera sightings, the payload
on the first horizontal stage path, and the drop-off within 1 m of the pair.
These display rules do not affect flight. `--log` on paired move/transport
saves decisions and 10 Hz state under `recordings/runs/`; see
[routine logs](../../tools/diagnostics/ROUTINE_LOGS.md).

The drone spacing D is not configured: `actions.measure_spacing(drone)` averages the distance
between the two drones' room positions over 1 s on the ground, and paired routines measure it
once at startup. Place the drones side by side along X on the same Y, at least 0.5 m apart; for
a pickup, the hook spacing (0.762 m). The payload board and cord are described in
`../params/coordination.yaml`.

For simulated transport, the centering, pickup sweep and drop-off targets supplied on
the command line are checked for both drones before takeoff. The same trajectory
checks run during simulated and real pickups.

Paired transport shows each drone's current stage path on the dashboard map, updating
for centering, pickup, search hops, delivery and landing. Vertical moves share one XY
point on the top-down map. Paths clear on disarm.

## Troubleshooting a routine that won't start or stops early

Read the routine's terminal output (and the PID/FC windows for refusals). Common causes:

| Message | Cause and fix |
|---|---|
| `Both drones are connected; solo routines fly one drone` | A solo routine saw the peer relay's `/pidrone/coordination/peer` within 1 s. Use a `paired_*` routine, or disconnect the other drone in the dashboard. |
| `Cannot identify drone1/drone2 from ROS_MASTER_URI` | A paired routine runs on a host not named `drone1`/`drone2`. |
| `drone2 cannot run the leader handshake` | `Leader` was created on drone2; branch on `identity()` as in `paired_hover.py`. |
| `No actions registered` | The routine did not `from flight import actions`. |
| `Peer routine or clock offset did not appear within 60 s` | The other drone's routine is not running, or the relay is down (dashboard server stopped, a drone disconnected). |
| `Peer plan status is stale` / `missing` | Relay or Wi-Fi dropped status for more than 3 s; each drone lands itself. |
| `Peer clock is X ms off` / `Clock offset to the peer is missing/stale` | Clocks differ by over 250 ms, or the relay has too few plan statuses; check chrony on both drones (`tools/clock/`). |
| `Plan N rejected: …` (other) | The follower failed the block's `validate` (not held, battery, stale EKF, plan shorter than its own descent); the reason text says which. |
| `Plan N cancelled: no acceptance 0.3 s before start` | The follower's acceptance arrived late; increase `lead_s` or check the relay. |
| `No new plan started within the hold` | The leader did something other than propose the next block before `end + hold_s`. |
| `Drones are X m apart, closer than 0.5 m` | The drones came within 0.5 m of each other in flight (checked every cycle of every plan and hold, using the relay's peer position); both land. |
| `X order does not match` / `not side by side` / `outside the anchor outline` | The drones are out of formation or the midpoint is too close to a wall; reposition, or choose a midpoint with both `x ± d/2` inside the anchors. `Peer position is missing/stale` means the relay is not streaming poses. |
| `Move did not end within 0.15 m …` / `Pick-up lower/sweep/climb …` | A required target was missed. The peer is notified and the routine enters landing recovery; this is an aborted mission, not a completed delivery. |
| `Takeoff was not settled …; continuing` / `Landing was not confirmed` | The block's physical timing did not fit the plan; a takeoff miss is logged and the routine continues, a landing that is not confirmed needs manual recovery. Compare the logged heights with `takeoff_seconds` / `landing_seconds`. |
| FC `Refusing ARMED: preflight_unavailable` / `local_estimate_unavailable` | The PID's preflight readiness (`/pidrone/coordination/preflight`) is missing or the EKF local estimate is not ready. |

The relay status line in the dashboard server log (`Relaying peer telemetry.` or
`Peer relay paused: …`) tells whether the drones see each other. The relay publishes
peer poses only while both drones have valid, fresh localization on the same anchor map.

## Limitations

- Yaw drifts after initialization; UWB does not correct heading.
- No path planning: moves are straight lines toward the target.
- Paired handshake: the clock offset check is not yet verified on the drones. Only
  `pair.land()` lands together; failure landings are per drone. Both land if the drones
  come within 0.5 m in flight; the check is skipped while the relay withholds the peer position. Not yet flight-tested.
- The solo refusal relies on the relay: two solo routines launched from terminals with
  the dashboard closed, or before both drones have localization, are not detected.
