# SpeedyBee F405 V3 firmware

The installer uses Betaflight 2026.6.1 build `imuavxyz`. It flushes USB
replies every 2 ms, services serial traffic at 250 Hz and averages gyro
readings on all three axes for attitude estimation.

The flight controller (FC) integrates rotation and specific force between
acknowledged replies. It reports the timestamp and duration of each interval.
Standard MSP readings stay unchanged.

## Firmware maintenance

**Keep the drone disarmed and the flight controller connected to the Pi
by USB.** Make sure the dashboard can connect over SSH.

To reinstall the bundled firmware, run `python3 tools/pals.py migrate --drone NAME`
from the laptop checkout. Replace `NAME` with `drone1` or `drone2` and confirm
the name at the prompt. If needed, the installer uses passwordless sudo to
install `dfu-util` and `python3-serial` on the Pi host.

The installer recognizes the original `6dbc4218f` build and the
`usb2ms001`, `imu100001` and `imuavxyz` builds listed in
[`manifest.json`](manifest.json). It stops before writing if the board
or firmware does not match.

### What the installer does

1. Checks that the FC node reports `DISARMED`, stops the node and checks
   which process owns the USB port.
2. Checks the board and firmware. Backs up the settings and all flash memory.
3. Writes the bundled DFU image only if the firmware differs. Checks the
   firmware bytes and verifies that the configuration sector is unchanged.
   Each drone keeps its own calibration and receiver settings.
4. Saves `serial_update_rate_hz = 250`, reboots and verifies all saved
   settings. Restarts the FC node if it was running before the update.

### Backups and recovery

| Host | Backup directory |
| --- | --- |
| Laptop | `firmware_backups/<drone>_<timestamp>/` |
| Pi | `~/catkin_ws/firmware_backups/` |

If installation fails, the installer prints the backup location. If it
stopped the FC node, it leaves it stopped. If the controller is in DFU
mode **and no firmware has been written**, disconnecting and reconnecting
power can return it to the original firmware.

### Pi software

Keep firmware and ROS code in sync. Flashing does not update the Pi code.
The older `usb2ms001` build lacks integrated IMU telemetry.

For 100 Hz IMU data, the Pi needs the current `flight_controller_node.py`
and `multiwii.py`, the generated `IntegratedImu` message and the rebuilt EKF.
For attitude diagnostics, use the version 5 MSP decoder and `ImuAttitudeTrace`
message. Pass `--imu-trace` to the telemetry recorder.

After restarting the FC, restart localization with the drone on the floor.
Drone2 has flown with `imuavxyz`. Flight on drone1 remains unverified.

## Build

Use these versions to reproduce the bundled image.

- [Betaflight](https://github.com/betaflight/betaflight) commit
  `6dbc4218fd6bc33bf16ea32c670304d4f89321d5`
- [Betaflight board configs](https://github.com/betaflight/config) revision
  `749fff1`, target `SPEEDYBEEF405V3`
- Arm GNU Toolchain 13.3.Rel1, GCC 13.3.1
- Python 3 with `intelhex` 2.3.0 to package the DFU

Start with a clean copy of the pinned Betaflight source. From its root,
apply [`betaflight.patch`](../../patches/betaflight.patch) once with `git apply`.
Replace both `/path/to/` placeholders below. `SOURCE_DATE_EPOCH` sets the
build timestamp embedded in the bundled image.
The feature flags match drone2's original official build
[`a7fa899c9773c51462447321eaff4ec0`](https://build.betaflight.com/api/builds/a7fa899c9773c51462447321eaff4ec0/json).

```sh
SOURCE_DATE_EPOCH=1795978669 make -j4 hex CONFIG=SPEEDYBEEF405V3 \
  CONFIG_DIR=/path/to/config \
  ARM_SDK_PREFIX=/path/to/toolchain/bin/arm-none-eabi- \
  AUTOHYDRATE_STAMPS= REVISION=imuavxyz \
  "CONFIG_REVISION_DEFINE=-D'__CONFIG_REVISION__=\"749fff1\"'" \
  'EXTRA_FLAGS=-DCLOUD_BUILD -DUSE_ACRO_TRAINER -DUSE_DSHOT -DUSE_GPS -DUSE_GPS_PLUS_CODES -DUSE_LED_STRIP -DUSE_OPTICALFLOW -DUSE_OSD -DUSE_OSD_HD -DUSE_OSD_SD -DUSE_PINIO -DUSE_RANGEFINDER -DUSE_SERIALRX -DUSE_SERIALRX_CRSF -DUSE_TELEMETRY -DUSE_TELEMETRY_CRSF -DUSE_VTX'
```

Package the image and compare its SHA-256 checksum with [`manifest.json`](manifest.json).

```sh
python3 src/utils/dfuse-pack.py -i obj/betaflight_2026.6.1_STM32F405_SPEEDYBEEF405V3.hex \
  betaflight_2026.6.1_SPEEDYBEEF405V3_imuavxyz.dfu
shasum -a 256 betaflight_2026.6.1_SPEEDYBEEF405V3_imuavxyz.dfu
```

Flashing stock firmware removes the patch. Restoring CLI settings alone
cannot restore the USB interval or IMU changes.

Betaflight is distributed under the included [GPL license](LICENSE).
