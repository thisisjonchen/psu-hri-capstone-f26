# Routine logs (`--log`)

Add `--log` to the arguments of `paired_transport.py` or `paired_move.py` (with `--fly`).
Each drone writes one file, `<package>/logs/<time>_<routine>_<drone>.jsonl`. When the
routine exits, the dashboard copies it to `recordings/runs/<time>_<routine>_<drone>/routine_log.jsonl`,
next to that run's telemetry recording, and saves the relay's status changes as `relay.log`.

## Reading a run

Merge both drones into one timeline (times in seconds from the first record):

```sh
python3 tools/diagnostics/routine_log.py recordings/runs/<time>_paired_transport_drone1 \
    recordings/runs/<time>_paired_transport_drone2
```

`--every 0.1` shows every state snapshot; `--every 0` shows events only.

A good order to read it in:
1. **The end.** The last lines show how the run ended: the `END with error` traceback,
   or `plan_status ... failed` with its reason on the drone that failed first. The other
   drone then shows `peer_status ... failed` and lands.
2. **Steps.** `step {"name": ..., "phase": "start"}` with no matching `done` is the step that failed.
3. **Coordination.** For each plan: the leader's `plan` (action, params, shared `start`),
   the follower's `plan_received`, `accepted` or `rejected` with a reason, then
   `action_start` (`late` = seconds after the shared start) and `action_end` (`overrun`).
4. **State around the failure.** Use the state lines to see what each drone believed.

## Records

Every line is a JSON object with `t` (wall time, s; both drones' clocks are chrony-synced)
and `kind`.

| kind | When | Fields |
|---|---|---|
| `header` | once | routine, argv, drone, git revision, routine/action/handshake/Drone constants, loaded settings, live altitude and velocity controller parameters, anchors, ground height, battery |
| `state` | 10 Hz | see below |
| `log` | each routine message | `level`, `message`: every `rospy.loginfo/logwarn/logerr`, including the routine's decisions (e.g. "Payload is 0.23 m off in X; centering") |
| `step` | routine step start/done | `name`, `phase` |
| `spacing` | leader, at start | `d`: the measured drone spacing (m) |
| `plan` | leader proposes | `plan_id`, `action`, `params`, `start`, `hold_s`, `clock_offset` |
| `plan_received` | follower | same plan fields |
| `plan_status` | own status changes | `plan_id`, `state` (proposed, accepted, executing, done, rejected, cancelled, failed, finished), `reason` |
| `peer_status` | peer status changes | same fields, as reported by the other drone |
| `peer_gap` | peer status late by more than 0.3 s | `seconds`; both land after 1.5 s |
| `action_start` / `action_end` | each plan's action | planned `start`/`end`, `late`, `overrun` |
| `tag` | a tag reading replaces the table entry | `id` (0 payload, 1 drop-off), `x`, `y`, `observed`, `source` (camera, peer, set: simulated or attach) |
| `pickup_check` | leader finishes a physical pickup check | `attempt`, `decision` (carry, retry, land), per-drone `beliefs` (null if unavailable), `tag` (visibility, climb, ratio, trust) |
| `payload_attached` | leader marks pickup | `attached` |
| `mode` | flight mode changes | `mode`, `previous` |
| `ekf_status`, `fusion_status` | a status level or message changes | the diagnostic entries |
| `end` | routine exit | `error`: the traceback ending the routine, or null |

**State snapshot.**
- **This drone:** `mode`; `height` (range sensor) and `target_height`; `ground_height`; `voltage`;
  `room` and `local` poses (`x`, `y`, `z`, `yaw` in degrees, `age` in seconds, `frame`);
  `xy_anchor` (hold point, null when unlocked); `payload_attached`; `tags` (id → [x, y, observed]).
- **The peer:** `peer` (its pose and `age`).
- **Coordination:** `plan_status` [plan id, state, reason]; `peer_status` with its `age`;
  `clock_offset` (peer minus own clock, s) and `clock_age`; `hold_left` (s until the
  follower lands without a new plan).
- **Control:** `throttle` (the PID's RC command), `trim` (learned integrals: `vector.z` is
  the climb-rate trim, capped at `rate_i_limit`; x/y the velocity trims), `command` (the
  routine's velocity request).

## Common patterns

- **Takeoff fails, trim z pinned at its limit:** the drone is at its thrust limit (payload too heavy).
- **Takeoff fails, trim z still rising:** the plan deadline was too short.
- **`peer_gap` before a failure:** Wi-Fi or relay trouble; check `relay.log`.
- **Plan rejected, "start is … s away" or clock:** compare `clock_offset` to the 50 ms limit; check chrony.
- **Positions look right but the drones were wrong:** the log holds beliefs, not ground truth;
  compare with video or the telemetry recording's UWB and EKF data.

Low-level sensor and control data (IMU, range, EKF internals, motor commands) is in the
same folder's telemetry recording (`events.jsonl`, read with `tools/diagnostics/capture.py`).
