# DD24 setup and operation

Both drones are assumed to be up to date. For a fresh install, follow
the [DD24 setup guide](https://docs.duckietown.com/daffy/opmanual-dd24/preliminaries/environment-setup.html)
and [clone the repository](#clone-the-repository).

## Standard operation

**Read all steps before you start. Be ready to disarm at any time.**

1. Power on the drones. Connect them and the laptop to the **duckietown**
   hotspot using the password **quackquack**.
2. Start the dashboard from the laptop.

   ```sh
   python3 tools/pals.py dashboard
   ```

   If needed, open [`http://localhost:8000`](http://localhost:8000).
   Running the command again replaces the dashboard on that port.
   **Restart only while disarmed.**
3. Keep each disarmed drone still on a level floor facing the top of the map (+Y).
4. Click **Connect** for each drone you need. This sets up SSH if needed,
   starts the ROS nodes and opens a terminal.
5. Wait for the extended Kalman filter (EKF) to initialize. It needs at
   least 8 seconds at rest on the floor and 40 valid ultra-wideband (UWB)
   position fixes in the last 8 seconds.
6. Once localization is ready, select a routine, enter its arguments and
   click **Run**.

Solo routines refuse takeoff if both drones are connected. To fly together,
select both drones and run a `paired_*.py` routine. See the
[routines guide](routines/README.md) and [flight architecture](flight/README.md).

### Configuration

| Location | Purpose |
| --- | --- |
| [`routines/`](routines/) | Add routines here to list them in the dashboard. |
| [`params/position.yaml`](params/position.yaml) | Tune X/Y hold, movement and settling. |
| [`params/flight.yaml`](params/flight.yaml) | Tune altitude and velocity, shared flight limits and RC presets. |
| [`params/coordination.yaml`](params/coordination.yaml) | Check payload dimensions and set the timeout for peer data. Paired routines measure spacing at startup. |

Use the same revision on the laptop and both drones.

### Screen and node recovery

- To detach from Screen, press the backtick key and then `d`.
- To restart a node that stopped, run the command shown in its window.
- To restart all nodes, click **Restart** on the dashboard while disarmed.

## Clone the repository

1. Connect with `ssh duckie@[drone].local` and password **quackquack**.
2. Clone the repository in the catkin workspace.

   ```sh
   cd ~/catkin_ws && git clone https://github.com/thisisjonchen/psu-hri-capstone-f26.git
   ```

3. Delete the old `pidrone_pkg` directory.

   ```sh
   rm -rf ~/catkin_ws/src/pidrone_pkg
   ```

4. Check that this command returns `No such file or directory`.

   ```sh
   ls ~/catkin_ws/src/pidrone_pkg
   ```

5. Link `pidrone_pkg` to the repository's `src` directory.

   ```sh
   ln -s ~/catkin_ws/psu-hri-capstone-f26/src \
      ~/catkin_ws/src/pidrone_pkg
   ```

6. Verify the link and its destination.

   ```sh
   ls -l ~/catkin_ws/src/pidrone_pkg
   readlink -f ~/catkin_ws/src/pidrone_pkg
   ```

7. Continue at step 2 of [standard operation](#standard-operation).

### Python dependencies on the drone

1. Add the dependencies to [`requirements.txt`](requirements.txt).
2. Connect over SSH and run `rake start` in `/catkin_ws/src/pidrone_pkg` to
   start the container.
3. Run `python -m pip install -r requirements.txt`.

## Switch branches

Both drones must be reachable, report `DISARMED` and have no running routine
or local changes.

1. Save or stash changes on each drone. After confirmation, **Clear local
   changes** deletes uncommitted changes and untracked files on **both
   drones**. It keeps commits and ignored files.
2. Open **Branches** next to GitHub. Select a published branch and click
   **Switch**. The dashboard fetches `origin` and updates each tracking
   branch. It keeps local commits and leaves the nodes running.
3. Rebuild if native code changed. Click **Restart** with both drones
   disarmed, still on the floor and facing +Y.
4. Click **Refresh** to see each drone's branch and revision.

## Betaflight telemetry

The flight controller node and EKF need integrated IMU data. The bundled
[`imuavxyz` firmware](../tools/migration/firmware/betaflight/README.md)
provides it and averages gyro readings on all three axes for attitude estimation.
This custom Betaflight 2026.6.1 build for the SpeedyBee F405 V3 uses
MSP API 1.48 and flushes USB replies every 2 ms. The MSP serial service
rate is 250 Hz.

Drone2's PID profile 0 uses `vbat_sag_compensation = 100` to offset drops
in battery voltage. This scales motor output, so verify hover throttle.
Flashing preserves the setting without enabling it.

### IMU delivery

- The Pi requests integrated rotation and specific force at 100 Hz on
  `/pidrone/imu_integrated`. It converts the flight controller's interval
  timestamps to ROS time.
- `/pidrone/imu_msp` reports the current sensor counts. The Pi timestamps
  them when they arrive.
- `/pidrone/imu` attitude messages and RC commands run at 60 Hz.

Gyro sampling and PID loop rates stay unchanged.

## EKF recording and replay

Git includes [flight logs](../recordings/runs/) and [analysis](../recordings/analysis/).
EKF replay also needs the original local capture with `events.jsonl`.

On the drone, build the C++ EKF node with `catkin_make` and source the workspace.
The EKF updates its output with each IMU sample. A background worker handles
delayed camera and time-of-flight (ToF) data. Delayed UWB fixes set the
initial room position and correct horizontal position in flight. Between
fixes, the EKF uses IMU, camera and ToF data.

Flight and replay use integrated IMU readings directly. When splitting a
time interval, the EKF assumes a constant rotation rate and spreads the
velocity change evenly across the interval in its original axes.

### Build the replay library

Build `libpidrone_ekf.so` on the laptop for Python replay.

```sh
cmake -S src/localization/native -B .venv/ekf-native
cmake --build .venv/ekf-native
```

Before running Python, add `.venv/ekf-native` to `LD_LIBRARY_PATH` or, on macOS,
`DYLD_LIBRARY_PATH`.

### Record a capture

Run the recorder on the laptop with the drone disarmed.

```sh
python3 tools/diagnostics/capture.py ekf --drone drone2 --seconds 40
```

Captures go to `recordings/` unless you set `--out`. Allow about 70 MB for
40 seconds. The Pi deletes its copy after download. Captures need IMU and
ToF data, JPEGs and camera calibration. They include published EKF estimates.

IMU timestamps mark arrival at the host. Image timestamps mark camera
driver callbacks. Neither gives the exact measurement time. During fusion,
the EKF subtracts `camera_delay_s` from camera time to align it with IMU
time. Recorded timestamps stay unchanged.

### Diagnose altitude and vertical noise

If PID reports that altitude is unavailable, compare these topics.

| Topic | What to check |
| --- | --- |
| `/pidrone/localization/fusion_status` | Age of the state estimate and raw range reading |
| `/pidrone/ekf/status` | Age of the last accepted range reading, correction result and number of accepted updates |
| `/pidrone/ekf/vertical_trace` | Delayed range correction, smoothing settings and how much the IMU, bias and range affect the current estimate |

The EKF smooths height over 100 ms and climb rate over 50 ms. Once it
confirms the disarmed drone is still on the floor, it uses averaged
accelerometer readings of gravity to constrain roll and pitch.

`--vertical-noise-trace` records a second estimate alongside the active
one on `/pidrone/ekf/vertical_noise_trace`, using the same message format.
For an A/B test, set the active noise value to 0.60 while disarmed.

```sh
rostopic pub -1 /pidrone/desired/vertical_projection_accel_noise_stddev std_msgs/Float64 'data: 0.60'
```

Use `data: 0.30` to restore the startup setting. Before the run, verify
`active_vertical_accel_noise_stddev` on `/pidrone/ekf/status`.

### Replay a capture

Provide a JSON calibration profile with the sensor geometry, scales and
initial state.

```sh
.venv/bin/python tools/diagnostics/replay.py CAPTURE --calibration PROFILE.json --out NEW_FOLDER
```

List only periods with no movement or rotation in `stationary_intervals_s`.
If unsure, leave it empty. Replay does not affect flight control.

For older captures containing `motion_vectors_raw`, use `--camera encoder`.
New captures use JPEGs and omit encoder vectors.

## AprilTag detection and mapping

The detector reads two floor tags in the `tag36h11` family, **0 (PAYLOAD)**
and **1 (DROP_OFF)**. The map averages each drone's latest X/Y reading per
tag. If a tag moves, old readings can affect the average until the drone
updates or clears its map.

The mapper uses the drone's position and orientation at the image timestamp.
If there is no exact match, it needs recent estimates on both sides of that
time to interpolate. Otherwise it skips the frame. `max_image_pose_skew`
limits the age of images and estimates. Matching timestamps cannot correct
sensor timing errors.

Cyan outlines mark the four tag corners. They may lag behind the MJPEG
video and disappear when the camera loses sight of the tag.

To estimate pose from all four corners, set `tag_sizes_m` for the tag ID
in [`params/apriltag_mapping.yaml`](params/apriltag_mapping.yaml).
Measure the black square edge to edge, excluding the white margin.
Without a size, the mapper projects the tag onto the floor.

## Camera focus

**Do not touch the focus ring on a calibrated camera.**

For an uncalibrated camera, follow [standard operation](#standard-operation)
until the dashboard shows the camera feed. Turn the black ring until the
image comes into focus. Turning it too far blurs the image again.
Ask Jon if the camera needs calibration.

## UWB and ToF localization

Face each drone toward the top of the map (+Y) before starting its flight
controller. Set limits on data age and anchor layout in
[`params/fusion.yaml`](params/fusion.yaml). Configure the UWB reader in
[`params/uwb.yaml`](params/uwb.yaml).

In **Calibrate anchors**, choose **Measure** or **Adjust**, enter the shared
antenna height above the floor in meters and click **Save**.

| ID | Tag |
| --- | --- |
| `4D12` | 6 |
| `980C` | 5 |
| `9781` | 4 |
| `CA83` | 3 |
