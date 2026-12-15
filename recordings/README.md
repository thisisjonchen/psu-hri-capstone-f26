# Recordings and analysis

Git tracks `routine_log.jsonl` and `relay.log` for saved flights, plus the
reports, plots, data and scripts in [analysis/](analysis/). Raw telemetry
and camera captures stay on the laptop.

## Read a paired flight

Find both drones in [runs/](runs/). From the repository root, combine
their logs into one timeline.

```sh
python3 tools/diagnostics/routine_log.py recordings/runs/20261207_001701_paired_transport_drone*
```

Check the Git revision in each log before comparing flights. See the
[routine log guide](../tools/diagnostics/ROUTINE_LOGS.md) for fields and timing.

## Save an analysis

Keep the original captures in their run folders. [EKF replay](../src/README.md#ekf-recording-and-replay)
needs the local `events.jsonl` file. Save results in a dated folder under
`recordings/analysis/` and include the run names. Check older scripts before
running them. Some connect to hardware or use paths from the original laptop.
