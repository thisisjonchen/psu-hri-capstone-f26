# Payload detection — data collection guide

Collects the flights used to train the onboard telemetry classifier (does *this drone's*
hook carry the payload?) and to set the AprilTag check thresholds. Payload states are set
up **by hand on the ground before takeoff**; the drones fly the existing `routines/hover.py`.
Every run is recorded automatically.

## Before the first loaded flight

1. **Measure and note:** each drone's mass, payload mass, thread length, and `L_v` (drone
   attachment point down to the hook when caught). Hook spacing must equal the drone
   spacing flown.
2. **Props-off ToF check.** Each caught hook hangs directly below its drone, inside the
   downward ToF sensor's 27° cone. Hold each drone at hover height with the payload hanging
   at the real drop and watch `/pidrone/range` (`rostopic echo /pidrone/range`): it must read
   the floor distance, not the hook. If it reads the hook, the EKF loses its height and the
   drone can disarm in the air: move the thread's attachment point off the sensor axis first.
3. **Pick one hover height `H`** and use it for every run: at least `L_v` + hook height
   above the floor + 0.15 m (so the payload is clearly off the floor), and at least 0.4 m
   (lower windows are not used). Example: `L_v` = 0.5 m, hook 0.05 m → `H` = 0.7 m.

## Each run

1. Drones on the floor, disarmed, facing +Y, dashboard connected. After any hand-carrying
   or after landing somewhere else, click **Restart** first (props off).
2. Set up the condition by hand (table below).
3. In the dashboard, select **both** drones, routine `hover.py`, arguments
   `--fly --height H --seconds 20`, **Run**, then confirm the synchronized start.
4. After landing, add one `runs.csv` row **per drone** (below).

The dashboard records each drone from routine start until about 2 s after it exits, into
`recordings/runs/<YYYYmmdd_HHMMSS>_hover_<drone>/` on the laptop (gitignored, not uploaded).
About 15–20 MB per drone per run; a full collection is roughly 1–2 GB. Recording only runs
with the dashboard restarted on the current code and only for routines started with `--fly`.

## Conditions and amounts

| Condition | `own_hook` | Per session |
|---|---|---|
| No thread | 0 (both drones) | 2 runs |
| Thread attached, no payload hooked; **payload with tag 0 on the floor between the drones** | 0 (both) | 2 runs |
| Payload, **both hooks caught** (full packs) | 1 (both) | 3 runs |
| One hook caught, other payload end stays on the floor (be ready to disarm) | 1 for the caught side, 0 for the other | 2 runs (one per side) |

- **Sessions:** at least **3 complete sessions** (every condition above in each), on different
  days or battery sets. The model is validated on whole held-out sessions.
- **Sides:** alternate which drone flies on the left. The left/right position, not the drone,
  decides who sees the tag and who feels the sideways pull.
- **Battery:** payload and one-hook runs on full packs (about 16.5 V); fly the No thread and
  Thread runs across battery levels, some near 15.2–15.5 V at start.
- **Tag data comes from the same runs:** payload runs give "lifted" climbs, Thread runs with the
  payload on the floor give "not lifted", one-hook runs give "partly lifted". These set the
  tag thresholds; until then missions run without `--tag-veto`.

## runs.csv

`recordings/runs/runs.csv`, one row per drone recording; `folder` is the run folder name:

```
folder,session,drone,condition,own_hook,battery_start_v,height_m,notes
20261202_031500_hover_drone1,s1,drone1,payload,1,16.1,0.7,slight swing
20261202_031500_hover_drone2,s1,drone2,payload,1,16.0,0.7,
20261202_032010_hover_drone1,s1,drone1,one_hook,1,15.9,0.7,drone1 side caught
20261202_032010_hover_drone2,s1,drone2,one_hook,0,15.9,0.7,
```

- `own_hook`: 1 only if **this drone's** hook carried the payload for the whole flight.
- `session`: same value for recordings made together (same day and battery set).
- Drop failed runs (no recording, routine aborted before hovering) or note them; a run
  whose drone never reached a steady hover contributes no training windows.

## What happens with the data

- **Telemetry classifier:** `python3 tools/payload/train_telemetry.py recordings/runs --report-only`
  (after `python -m pip install -r tools/payload/requirements.txt`) reports, per recording,
  how many 2 s steady-hover windows were usable and the held-out-session accuracy; without
  `--report-only` it writes `src/params/payload_classifier.json` for both drones.
- **Capacity:** with the payload, altitude trim (`/pidrone/controller/trim` z) must stay well
  under its 1.2 m/s² limit (`rate_i_limit`) and the drone must hold `H`; otherwise retune before relying on detection.
- **AprilTag check:** each takeoff with the payload hooked is a climb; the per-frame tag
  reports (`/pidrone/apriltag/relative`) set the lifted ratio and trust thresholds.
- **EKF:** camera tracking and readiness with the payload in view vs without.
