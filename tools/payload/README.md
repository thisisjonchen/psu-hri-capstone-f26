# Payload detection tests and training (Step 0)

Use [paired hover](../../src/routines/paired_hover.py) to test hook detection,
load capacity, camera visibility and EKF tracking. Both drones follow one
plan without extra flight code.

**Set up each load by hand on the ground before takeoff.**

## Setup

1. Run one thread from drone1 through payload hooks 1 and 2 to drone2.
   With both hooks caught, each drone should be directly above its hook.
2. Match the drone spacing `D` to the measured hook spacing for loaded
   runs. Paired routines measure `D` at startup.
3. Record the mass of each drone, the payload and the thread. Measure the
   thread length and the vertical distance `L_v` from the drone attachment
   point to the caught hook.
4. Keep hover height `H` the same for every run. The minimum is `L_v` plus
   the hook's height above the floor plus 0.15 m. Use 0.914 m if it meets
   that minimum. Otherwise use the lowest height that does.
5. Run the same revision on both drones and the laptop. Check that the
   dashboard shows both positions.

## Bench check before any loaded flight

**Remove the propellers.** Hold each drone at hover height. Let the payload
hang as far below it as it will in flight. Check that `/pidrone/range`
measures the distance to the floor. If it doesn't, move the thread
attachment away from the sensor axis before runs 3–7.

Each caught hook hangs inside the downward time-of-flight (ToF) sensor's 27° cone.
If the sensor measures the hook or payload instead of the floor, the EKF
rejects the height and stops publishing. The PID heartbeat stops and the
flight controller disarms.

## Flight plan

Select both drones in the dashboard. Run `paired_hover.py --fly --height H --seconds 20`.
For `--height`, replace `H` with the height in meters. Spread conditions across
sessions and batteries.

| Run | Condition | Repeats | Recording |
| --- | --- | --- | --- |
| 1 | No thread (baseline) | 3 | `telemetry` |
| 2 | Thread attached, no payload | 3 | `telemetry` |
| 3 | Thread and payload, both hooks caught | 3 | `telemetry` |
| 4 | Repeat runs 1 and 3 at low battery (about 15.2–15.5 V at startup) | 2 each | `telemetry` |
| 5 | Thread and payload, both hooks caught | 1 per drone | `ekf` (images) |
| 6 | Thread and payload, both hooks caught, drone held about 0.3 m above lift-off height | 1 | `telemetry` |
| 7 | Optional, only if run 3 is stable. Catch one hook and rest the other end on the floor. | 2 | `telemetry` |

- Run 7 tests a missed hook while the other hook is caught. **Fly low
  and be ready to disarm.**
- The Pi stores JPEGs in flight. Keep image runs short. Record images
  on **one drone per run**.
- The image classifier (CNN) needs both caught and missed hooks in each
  session. Record `ekf` images for one thread-only run per session.
  If you fly run 7, also record one run 7 flight per drone per session.

## Recordings

Use the local `events.jsonl` files and their `runs.csv` labels for training.
These stay on the laptop. Git tracks [flight logs and analysis](../../recordings/README.md).

Trim and throttle readings must be at least 20 Hz. The dashboard
saves paired hover data in `recordings/runs/` at up to 30 Hz. The usual
10 Hz transport logs are too slow for training.

For full-rate manual captures, run these commands from the repository root.
They save to `recordings/step0/`.

```sh
python3 tools/diagnostics/capture.py telemetry --drone drone1 --seconds 60 --out recordings/step0/r03_payload_d1
python3 tools/diagnostics/capture.py telemetry --drone drone2 --seconds 60 --out recordings/step0/r03_payload_d2
# image runs (condition 5), one drone at a time:
python3 tools/diagnostics/capture.py ekf --drone drone1 --seconds 40 --out recordings/step0/r05_images_d1
```

## Label and train

Save `runs.csv` next to the recording folders. Use one row per drone
recording and match each folder name exactly.

```csv
folder,session,run,drone,condition,own_hook,battery_start_v,height_m,notes
r03_payload_d1,s1,r03,drone1,payload,1,16.1,0.914,slight swing after lift-off
r03_payload_d2,s1,r03,drone2,payload,1,16.0,0.914,
```

- Set `own_hook` to 1 only if **this drone's hook** stayed caught for the
  whole flight. Use 0 for no thread, thread alone or only the other hook caught.
- Give each flight a unique `run` ID. Use that ID for both drones. The
  trainer leaves out one whole flight at a time to test its predictions.
  Omit the `run` column to test one whole session at a time.

On the laptop, install [`tools/payload/requirements.txt`](requirements.txt).
To check the predictions, run
`python3 tools/payload/train_telemetry.py recordings/runs --report-only`.
For manual captures, use `recordings/step0` in place of `recordings/runs`.

**Omitting `--report-only` replaces `src/params/payload_classifier.json`.**

## Evaluate the results

1. **Can telemetry distinguish the loads?** Compare altitude trim
   (`/pidrone/controller/trim`, `vector.z`) during steady hover with the
   payload and with thread alone. At both battery levels, the difference
   must exceed three times the variation between runs. Compare hover
   throttle on `/pidrone/fly_commands` too.
2. **Can the drones carry the load?** They must hold the target height.
   Trim Z must stay well below 1.25 m/s² (`rate_i_limit`) and X/Y velocity
   trim below the 3° lean limit. If any check fails, retune before working
   on detection.
3. **Can the cameras see the load?** For each drone, measure the fraction
   of run 5 images that show the payload or hooks.
4. **Does the payload affect EKF tracking?** Compare runs 3 and 5 with
   run 1. Check readiness and how often the EKF accepts camera corrections
   on `/pidrone/ekf/status` and `/pidrone/localization/fusion_status`.

Check the tag veto thresholds using timestamped `/pidrone/apriltag/relative`
frames from loaded, unloaded and one-hook climbs.
