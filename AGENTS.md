# Repository guidance

## Project and layout

PALS uses two Duckiedrone DD24 drones to carry a shared payload.
The ROS package, `pidrone_pkg`, is in `src/`.

- `src/flight/`: flight controller communication, PID, and shared drone control.
- `src/localization/`: UWB, ToF, and fusion nodes with their sensor and geometry helpers.
- `src/localization/native/`: C++ EKF node and shared EKF math for flight and replay.
- `src/perception/`: AprilTag detection and mapping.
- `src/routines/`: flight sequences you can select in the dashboard.
- `src/boot/`: startup, screen configuration, and ROS bridge.
- `tools/diagnostics/`: SSH capture, recording analysis, and offline replay using the shared EKF math.
- `tools/dashboard/`: dashboard, laptop calibration, peer relay, flight-controller maintenance, and dashboard tests.
- `tools/migration/`: firmware bundle, Wi-Fi startup files, and all patches in `patches/`.
- `recordings/`: [flight logs](recordings/runs/) and [analysis](recordings/analysis/). Raw captures stay local.
- `src/launch/`, `src/params/`, and `src/msg/`: ROS configuration and messages.
- `tests/`: hardware-free tests for the onboard code.
- Bundled libraries contain third-party code. Avoid unrelated edits.

Read the relevant README and code before changing behavior. The docs can
fall behind, so check how the nodes start and how data flows between them.

## Working style

- Do not overengineer. Make the smallest coherent change that addresses the request. Simplify or remove
  redundant logic instead of adding layers, configuration switches, or fallback chains.
- Keep shared behavior in the responsible class or node. Routines should primarily
  sequence actions, not duplicate control, calibration, or sensor-validation logic.
- Inspect the working tree first and preserve existing user changes. Do not commit,
  push, deploy, or restart hardware processes unless requested or already authorized.
- Explain the result, relevant verification, and remaining uncertainty concisely.
  Separate measured observations from hypotheses and software checks from flight results.
- Update README files only when explicitly requested or necessary to keep user-facing
  setup, usage, or operational instructions accurate.
- Keep Markdown brief and use plain language. Cover current usage and
  essential limits. Leave out experiment history.
- For experiments, change one relevant variable at a time and reuse existing logs
  and recordings before asking the user to repeat a completed test.

## Runtime compatibility

- Onboard ROS code must work with ROS Kinetic, Python 2.7, and the drone's older NumPy.
  Avoid Python-3-only syntax and newer APIs such as `np.block` in onboard modules.
- Laptop calibration and hardware-free tests use Python 3. Check the requirements
  for the component being edited; a modern development environment does not prove
  compatibility with the drone.
- Preserve ROS topic contracts, coordinate frames, units, and measurement timestamps.
  Do not publish cached sensor values with fresh timestamps to conceal missing data.
- Verify serial device ownership. Do not guess a UWB port or open a device already
  used by the flight controller or another process.

## Flight and localization behavior

- Preserve baseline disarm paths and watchdogs. Do not add a new automatic disarm
  trigger as a side effect of validation, exception handling, or cleanup. Trace the
  full error path, including `finally` blocks, when changing telemetry handling.
- An incomplete batched IMU reply should warn and skip the sample, not introduce a
  new exception-driven shutdown. Existing baseline fault handling remains separate.
- Do not arm, fly, calibrate hardware, or send motor commands as part of automated
  verification. A file named `test` may be an executable hardware utility; inspect it first.
- The EKF is the sole runtime motion estimator: MSP IMU predicts position, velocity,
  attitude and biases; camera-image tracking and ToF correct it. Ground-rest aiding
  requires quiet IMU data and fresh floor range. The EKF waits for quiet floor rest
  and enough recent UWB fixes to initialize in room coordinates. UWB then corrects
  horizontal position only, never velocity, attitude or biases. UWB dropouts after
  startup coast on IMU, camera and ToF. The fusion node rate-limits XY corrections to
  the controller and validates the anchor layout; it runs no second motion filter.
  The floor is assumed textured.
- The camera is a fisheye tilted about 45 degrees below horizontal (`ekf.yaml`).
  The EKF tracks original JPEG images and models floor geometry and angular motion.
  Encoder vectors are disabled. Both drones share drone2's calibration by assumption;
  drone1's scales are not independently verified.
- Altitude follows the PX4/ArduPilot cascade (height -> climb rate -> thrust, with a
  thrust curve and a conservative angle boost). Roll/pitch come from a velocity PI
  with a lean limit in degrees; its integral learns constant pushes and is held, not
  cleared, while the velocity estimate is unavailable.
- Heading alignment belongs at EKF initialization while disarmed and facing map
  +Y, not in individual routines. It does not remove ongoing yaw drift.
- Preserve an existing hold target through supported sensor gaps. Do not silently
  recapture the target, extend freshness indefinitely, or substitute UWB Z for ToF.

## Tests and validation

- Do not add tests by default. Prefer updating an existing focused test. Add a case
  only for a distinct, consequential behavior that existing coverage cannot verify.
- Remove duplicate cases, obsolete experiments, speculative checks for unused
  features, and assertions that merely repeat implementation details. Keep fixtures small.
- Retain useful coverage of control direction, output limits, sensor validity,
  communication failures, and explicit disarm behavior. Do not weaken assertions
  simply to make a failure pass.
- Build `Drone` and `Leader` doubles with `tests/contracts.py` (`drone`, `drone_mock`,
  `pair_mock`), which refuse names the real classes lack. `tests/test_contracts.py`
  statically checks cross-module attribute names, config keys, and Python 3.5 syntax.
- Run the relevant existing checks once after a change. Broaden or repeat them only
  when the change, a failure, or unresolved uncertainty warrants it. Documentation-only
  edits do not require a test run.

Available hardware-free checks, from the repository root with dependencies installed
(use `.venv/bin/python` instead of `python3` when using the existing virtual environment):

```sh
PYTHONPATH=src python3 -m unittest discover -s tests -p 'test_*.py'
python3 -m unittest discover -s tools/dashboard/tests -p 'test_*.py'
node --test tools/dashboard/tests/dashboard.test.js
git diff --check
```

Report which checks actually ran and any environment limitations. Passing tests or
an increased telemetry rate does not establish real-flight stability. Keep experiment
results in the task handoff or analysis artifacts rather than expanding this file
with changing gains, test counts, or flight history. Save recordings in
`recordings/` unless the user specifies another location.
