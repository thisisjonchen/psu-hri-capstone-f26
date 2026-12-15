# Routine logs (`--log`)

Run `paired_transport.py` or `paired_move.py` with `--fly` and `--log`.
Each drone writes `<package>/logs/<time>_<routine>_<drone>.jsonl`.
When the routine ends, the dashboard copies each log to
`recordings/runs/<time>_<routine>_<drone>/routine_log.jsonl` on the laptop.

In the same folder, `relay.log` tracks relay status changes. Use
[`tools/diagnostics/capture.py`](capture.py) to read `events.jsonl` for
IMU and range readings, EKF details and motor commands.

## Read a run

Find [saved runs](../../recordings/runs/) by timestamp and drone. Git includes
the routine and relay logs. The raw `events.jsonl` file stays on the laptop.

From the repository root, combine both logs into one timeline. Times are in
seconds from the first record.

```sh
python3 tools/diagnostics/routine_log.py recordings/runs/20261206_173518_paired_transport_drone*
```

For another flight, pass both run folders to the same command. Use
`--every 0.1` to see every state snapshot or `--every 0` for events only.

> **Check the run header for the Git revision and limits.** The 1.5 s
> peer timeout and 50 ms clock limit in this guide differ from those in
> the [routines guide](../../src/routines/README.md#timing-and-failures).

### Find a failure

1. Look near the end for `END with error` or the first `plan_status ... failed`
   and its reason. The other drone reports `peer_status ... failed` and lands.
2. Find the `step {"name": ..., "phase": "start"}` with no matching `done`.
3. Match the leader's `plan` to the follower's `plan_received`. Check for
   `accepted` or `rejected` and the reason. Compare `action_start` and
   `action_end` with the schedule.
4. Compare the position estimates near the failure with video or recorded
   UWB and EKF data. Estimates can differ from actual positions.

## Save an analysis

Keep the original captures in their run folders. [EKF replay](../../src/README.md#ekf-recording-and-replay)
needs the local `events.jsonl` file. Save reports, plots, data and scripts in
a dated folder under [analysis/](../../recordings/analysis/) and include the run
names. Check older scripts before running them. Some connect to hardware or
use paths from the original laptop.

## Records

Each line is a JSON object with a record type (`kind`) and a clock time
in seconds (`t`). Chrony keeps both clocks in sync.

| Kind | When recorded | Fields |
| --- | --- | --- |
| `header` | Once | Routine, arguments, drone, Git revision, settings, anchors, ground height and battery. Includes constants for the routine, actions, handshake and Drone, plus the active altitude and velocity controller settings. |
| `state` | 10 Hz | [State snapshot](#state-snapshot) |
| `log` | Every `rospy.loginfo/logwarn/logerr` message, including decisions | `level`, `message` (for example, “Payload is 0.23 m off in X; centering”) |
| `step` | Step starts or finishes | `name`, `phase` |
| `spacing` | Leader starts | `d`, measured drone spacing in meters |
| `plan` | Leader proposes a plan | `plan_id`, `action`, `params`, `start`, `hold_s`, `clock_offset` |
| `plan_received` | Follower receives the plan | Same plan fields |
| `plan_status` | Local status changes | `plan_id`, `state` (proposed, accepted, executing, done, rejected, cancelled, failed, finished), `reason` |
| `peer_status` | Peer status changes | Same status fields from the peer |
| `peer_gap` | Gap over 0.3 s between peer status messages | `seconds`. Both land at the peer timeout (1.5 s in this guide). |
| `action_start` / `action_end` | An action starts or ends | Planned `start` and `end`, `late` (seconds after the shared start) and `overrun` |
| `tag` | A new reading replaces a saved tag | `id` (0 for payload, 1 for drop-off), `x`, `y`, `observed`, `source` (camera, peer or set during simulation or attachment) |
| `pickup_check` | Leader checks a physical pickup | `attempt`, `decision` (carry, retry or land), `beliefs` (hook score for each drone, null if missing), `tag` (visibility, climb, ratio, trust) |
| `payload_attached` | Leader marks pickup | `attached` |
| `mode` | Flight mode changes | `mode`, `previous` |
| `ekf_status`, `fusion_status` | Status level or message changes | Diagnostic entries |
| `end` | Routine exits | `error` contains the final traceback or null |

### State snapshot

| Group | Fields |
| --- | --- |
| Drone | `mode`, range sensor `height`, `target_height`, `ground_height`, `voltage`, `xy_anchor` (null when unlocked), `payload_attached`, `tags` (ID → `[x, y, observed]`) |
| Positions | `room` and `local` include `x`, `y`, `z`, `yaw` (degrees), `age` (seconds) and `frame`. `peer` holds the other drone's pose and its age. |
| Coordination | `plan_status` stores `[plan ID, state, reason]`. `peer_status` includes its `age`. `hold_left` gives the seconds left before the follower lands if no new plan starts. |
| Clocks | `clock_offset` (peer minus local time in seconds) and `clock_age` |
| Control | `throttle` is the PID controller's RC command. `command` is requested velocity. `trim` stores learned corrections for X/Y velocity and climb rate (`vector.z`, capped at `rate_i_limit`). |

## Common patterns

| Observation | Interpretation or next check |
| --- | --- |
| Takeoff fails with trim Z at its limit | The drone has reached its thrust limit. The payload is too heavy. |
| Takeoff fails while trim Z is still rising | The plan deadline was too short. |
| `peer_gap` precedes a failure | Check Wi-Fi and the relay status in `relay.log`. |
| Plan rejected for “start is … s away” or a clock issue | Compare `clock_offset` with the run header's limit (50 ms in this guide). [Check chrony](../clock/README.md). |
