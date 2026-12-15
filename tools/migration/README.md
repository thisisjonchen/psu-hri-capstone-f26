# Migration patches

The [`patches/`](patches/) folder has one patch per component.

| Component | Patch | Purpose |
| --- | --- | --- |
| [Betaflight](firmware/betaflight/README.md#build) | [`betaflight.patch`](patches/betaflight.patch) | Build `imuavxyz` with a 2 ms USB flush interval, integrated IMU telemetry and three-axis gyro averaging. |
| Camera | [`camera.patch`](patches/camera.patch) | Drop failed JPEG frames in `raspicam_node` revision `d4e1cd9`. |
| [Time-of-flight sensor](#time-of-flight-driver) | [`tof.patch`](patches/tof.patch) | Catch failed reads in `vl53l1x_ros` revision `cd4960c`. |
| [Wi-Fi](wifi/README.md) | [`wifi.patch`](patches/wifi.patch) | Keep Wi-Fi connected when the Pi starts the container. |

## Time-of-flight driver

The ToF patch fixes incomplete I²C transfers and checks for errors when
the driver reads data or acknowledges an interrupt. At startup, the driver
exits with a nonzero code on the first sensor error. Range settings stay
the same.

Stop the ToF node. In the drone's `pidrone_pkg` container, undo any older
version of this patch before applying this one.

```sh
cd ~/catkin_ws/src/vl53l1x_ros
patch_file=~/catkin_ws/psu-hri-capstone-f26/tools/migration/patches/tof.patch
git apply --check "$patch_file"
git apply "$patch_file"
cd ~/catkin_ws
catkin_make install --pkg vl53l1x -j1
```

Restart ToF and localization with the drone disarmed, still on the floor
and facing +Y. The patch cannot fix a bad connection or detect an
obstruction if the sensor reports a valid reading.
