# Payload detection — Step 0 feasibility test plan

Goal: decide from real flights whether (A) telemetry can tell the load states apart,
(B) the pair can carry the payload within controller authority, (C) the payload tag
(tag 0) rises with the drones in the camera view, and (D) a payload in view degrades EKF
camera tracking.
No new flight logic is used: payload states are set up **by hand on the ground before
takeoff**; drones fly the existing `hover_routine.py`.

## Setup

- Mechanism: one thread runs drone1 → payload hook 1 → payload hook 2 → drone2. When
  both hooks are caught, each drone's thread segment hangs vertically above its hook.
- Hook spacing must equal the flown drone spacing (`nominal_separation_m`, currently
  1.0 m in `params/coordination.yaml`). Measure the hook spacing; if it differs, note it
  and set the nominal separation to match before the loaded runs.
- Measure and record: each drone's mass, payload mass, thread mass and length, vertical
  segment length `L_v` (drone attachment point to hook when caught).
- Hover height must exceed `L_v` + hook height above the floor by ≥ 0.15 m so the payload
  is clearly lifted. Use one fixed `--height` for every run (e.g. 0.914 m if it satisfies
  this; otherwise the lowest value that does).
- Deploy this revision (it adds `/pidrone/controller/trim`) to both drones and the
  laptop. Python-only change: switch branch, then **Restart** the nodes; no rebuild needed.
- Use the same Separation Guard setting for every run (the one you will use for carrying).

## Bench check before any loaded flight (props off)

Each caught hook hangs directly below its drone, inside the downward ToF sensor's 27°
cone. If the sensor ranges to the hook or payload instead of the floor, the EKF rejects
its height and stops publishing, the PID heartbeat stops and the flight controller
disarms. Hold each drone at hover height with the payload hanging at the real drop and
watch `/pidrone/range`: it must read the floor distance, not the hook. If it does not,
move the thread's attachment point off the sensor axis before flying runs 3–7.

## Runs

Each run: both drones, dashboard synchronized start, `hover_routine.py --fly --height H
--seconds 20`. Start the recordings just before **Run**; 60 s covers takeoff, hover and
landing.

| # | Condition | Repeats | Recording |
|---|-----------|---------|-----------|
| 1 | No thread (baseline) | 3 | telemetry |
| 2 | Thread attached, no payload | 3 | telemetry |
| 3 | Thread + payload, both hooks caught | 3 | telemetry |
| 4 | Repeat 1 and 3 near the low-battery end (~15.2–15.5 V at start) | 2 each | telemetry |
| 5 | Thread + payload, both hooks caught | 1 per drone | ekf (images) |
| 6 | Thread + payload, both hooks caught, drone held ~0.3 m above lift-off height | 1 | telemetry |
| 7 | Optional, only if 3 is stable: one hook caught, other end resting on the floor | 2 | telemetry |

- Spread conditions across sessions/batteries (do not run all repeats of one condition
  back to back). The classifier is validated across sessions, so this matters.
- Run 7 is the hard negative ("hooked on one side"). Fly it low and be ready to disarm.
- Image captures buffer JPEGs on the Pi during flight; record images on **one drone per
  run** and keep those runs short.
- Tag check data needs climbs: in each session, include runs that climb with the payload
  hanging (both hooks), with one hook caught (run 7, if flown), and with no payload hooked.
  `telemetry` recordings already include the per-frame tag reports (`/pidrone/apriltag/relative`).

## Commands (laptop, repository root, one terminal per drone)

```sh
python3 tools/diagnostics/capture.py telemetry --drone drone1 --seconds 60 --out recordings/step0/r03_payload_d1
python3 tools/diagnostics/capture.py telemetry --drone drone2 --seconds 60 --out recordings/step0/r03_payload_d2
# image runs (condition 5), one drone at a time:
python3 tools/diagnostics/capture.py ekf --drone drone1 --seconds 40 --out recordings/step0/r05_images_d1
```

Name folders `r<run>_<condition>_<drone>`. Keep a run log at `recordings/step0/runs.csv`,
one row per drone recording (the model training scripts read it):

```
folder,session,drone,condition,own_hook,battery_start_v,height_m,notes
r03_payload_d1,s1,drone1,payload,1,16.1,0.914,slight swing after lift-off
r07_onehook_d2,s2,drone2,one_hook,0,15.8,0.914,drone1 side caught only
```

- `own_hook`: 1 only if **this drone's** hook was caught for the whole flight; 0 for no
  thread, thread only, or when only the other drone's hook was caught.
- `session`: same value for recordings made together (same day and battery set).
  Models are validated on whole held-out sessions, so record at least three sessions.

## What we look at afterwards

- **A (telemetry):** altitude trim z = `/pidrone/controller/trim` vector.z over the steady
  hover. Viable if the payload-vs-thread-only gap is > 3× the run-to-run spread, at both
  battery levels. Also compare hover throttle (`/pidrone/fly_commands`).
- **B (capacity):** with the payload, trim z must stay well under its 0.71 m/s² limit
  (`rate_i_limit`) and height must hold the target; the velocity trim (x, y) must stay
  under its 3° lean limit. Failing this means retuning before any detection work.
- **C (tag):** in climbing runs, the fraction of frames that saw tag 0 and its height gain
  relative to the drone's (about 1 lifted, 0.5 one hook, 0 not lifted); sets the tag thresholds.
- **D (EKF):** compare camera correction acceptance and readiness (`/pidrone/ekf/status`,
  `/pidrone/localization/fusion_status`) between runs 3 and 5 vs 1.

Hand back `recordings/step0/` (all run folders + `runs.csv`) for analysis and the
classifier training pipeline.
