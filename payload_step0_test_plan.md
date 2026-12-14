# Payload detection — Step 0 feasibility test plan

Goal: decide from real flights whether (A) telemetry can tell the load states apart,
(B) the pair can carry the payload within controller authority, (C) the cameras can
see the payload/hooks, and (D) a payload in view degrades EKF camera tracking.
No new flight logic is used: payload states are set up **by hand on the ground before
takeoff**. Use `paired_hover.py` so both drones follow one plan.

## Setup

- Mechanism: one thread runs drone1 → payload hook 1 → payload hook 2 → drone2. When
  both hooks are caught, each drone's thread segment hangs vertically above its hook.
- Hook spacing must equal the flown drone spacing D, which paired routines measure
  between the drones at startup. Measure the hook spacing and place the drones that far
  apart before the loaded runs.
- Measure and record: each drone's mass, payload mass, thread mass and length, vertical
  segment length `L_v` (drone attachment point to hook when caught).
- Hover height must exceed `L_v` + hook height above the floor by ≥ 0.15 m so the payload
  is clearly lifted. Use one fixed `--height` for every run (e.g. 0.914 m if it satisfies
  this; otherwise the lowest value that does).
- Use matching revisions on both drones and the laptop. Confirm the dashboard
  receives both drones' positions before starting.

## Bench check before any loaded flight (props off)

Each caught hook hangs directly below its drone, inside the downward ToF sensor's 27°
cone. If the sensor ranges to the hook or payload instead of the floor, the EKF rejects
its height and stops publishing, the PID heartbeat stops and the flight controller
disarms. Hold each drone at hover height with the payload hanging at the real drop and
watch `/pidrone/range`: it must read the floor distance, not the hook. If it does not,
move the thread's attachment point off the sensor axis before flying runs 3–7.

## Runs

Select both drones in the dashboard and run `paired_hover.py --fly --height H --seconds 20`.
The dashboard records telemetry under `recordings/runs/` with a 30 Hz cap for
paired hover. The classifier requires at least 20 Hz of trim and throttle.
The usual 10 Hz transport logs cannot train it.

| # | Condition | Repeats | Recording |
|---|-----------|---------|-----------|
| 1 | No thread (baseline) | 3 | telemetry |
| 2 | Thread attached, no payload | 3 | telemetry |
| 3 | Thread + payload, both hooks caught | 3 | telemetry |
| 4 | Repeat 1 and 3 near the low-battery end (~15.2–15.5 V at start) | 2 each | telemetry |
| 5 | Thread + payload, both hooks caught | 1 per drone | ekf (images) |
| 6 | Thread + payload, both hooks caught, drone held ~0.3 m above lift-off height | 1 | telemetry |
| 7 | Optional, only if 3 is stable: one hook caught, other end resting on the floor | 2 | telemetry |

- Spread conditions across sessions and batteries.
- Run 7 is the hard negative ("hooked on one side"). Fly it low and be ready to disarm.
- Image captures buffer JPEGs on the Pi during flight; record images on **one drone per
  run** and keep those runs short.
- The CNN needs images of both classes in every session: in each session, also record
  images (`ekf`) for one thread-only run and, if flown, one run-7 flight per drone.

## Recording and training

Keep `runs.csv` alongside the recording folders. For full-rate manual captures,
the following commands use `recordings/step0/` instead of the dashboard folder.

```sh
python3 tools/diagnostics/capture.py telemetry --drone drone1 --seconds 60 --out recordings/step0/r03_payload_d1
python3 tools/diagnostics/capture.py telemetry --drone drone2 --seconds 60 --out recordings/step0/r03_payload_d2
# image runs (condition 5), one drone at a time:
python3 tools/diagnostics/capture.py ekf --drone drone1 --seconds 40 --out recordings/step0/r05_images_d1
```

Use one row per drone recording, with the exact folder name.

```
folder,session,run,drone,condition,own_hook,battery_start_v,height_m,notes
r03_payload_d1,s1,r03,drone1,payload,1,16.1,0.914,slight swing after lift-off
r03_payload_d2,s1,r03,drone2,payload,1,16.0,0.914,
```

- `own_hook`: 1 only if **this drone's** hook was caught for the whole flight; 0 for no
  thread, thread only, or when only the other drone's hook was caught.
- Give both drones in one flight the same unique `run`. Validation holds out
  whole flights. Omit the `run` column to hold out whole sessions instead.

Install `tools/payload/requirements.txt` on the laptop. Run
`python3 tools/payload/train_telemetry.py recordings/runs --report-only` to check
held-out predictions. Substitute `recordings/step0` for manual captures.
Omitting `--report-only` replaces `src/params/payload_classifier.json`.

## What we look at afterwards

- **A (telemetry):** altitude trim z = `/pidrone/controller/trim` vector.z over the steady
  hover. Viable if the payload-vs-thread-only gap is > 3× the run-to-run spread, at both
  battery levels. Also compare hover throttle (`/pidrone/fly_commands`).
- **B (capacity):** with the payload, trim z must stay well under its 1.25 m/s² limit
  (`rate_i_limit`) and height must hold the target; the velocity trim (x, y) must stay
  under its 3° lean limit. Failing this means retuning before any detection work.
- **C (vision):** fraction of frames in run 5 where the payload or hooks are visible, per drone.
- **D (EKF):** compare camera correction acceptance and readiness (`/pidrone/ekf/status`,
  `/pidrone/localization/fusion_status`) between runs 3 and 5 vs 1.

Use the timestamped `/pidrone/apriltag/relative` frames from loaded, unloaded
and one-hook climbs to check the tag veto thresholds.
