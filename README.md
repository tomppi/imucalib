# imucalib — Android Kalibr Camera–IMU Capturer & `.bag` Exporter

Lightweight Android app that captures synchronized Camera2 frames and high-rate uncalibrated IMU streams, checks 6-DoF excitation + AprilGrid visibility live, optionally measures stationary IMU Allan-variance noise, and exports a self-contained **ROS 1 `.bag` v2.0** calibration bundle ready to solve offline in [Kalibr](https://github.com/ethz-asl/kalibr) on a PC.

## Features

- **Metric Camera2 capture**: disables OIS, EIS, and hardware distortion correction where supported; supports focus lock (in diopters) and short manual shutter/ISO (default `0.5 ms` / ISO `3200`) to eliminate motion blur on AprilGrid corners, including Samsung Camera2 vendor keys (`SamsungCameraVendor`).
- **High-rate uncalibrated IMU logging**: records `TYPE_ACCELEROMETER_UNCALIBRATED` and `TYPE_GYROSCOPE_UNCALIBRATED` at `SENSOR_DELAY_FASTEST` on the same monotonic hardware clock (`CLOCK_BOOTTIME` / `SENSOR_INFO_TIMESTAMP_SOURCE_REALTIME`) as Camera2 frames.
- **Live 6-DoF AprilGrid excitation gating**: OpenCV `DICT_APRILTAG_36h11` live detection with per-axis rotation (`x/y/z`) and translation (`x/y/z`) excitation indicators plus board visibility percentage.
- **Stationary IMU noise measurement**: optional 5 / 10 / 20 min table-still capture that computes white-noise density and bias random walk from the Allan-deviation curve and writes a ready-to-use `imu.yaml`.
- **Direct ROS 1 `.bag` v2.0 export**: pure-Kotlin `RosBagWriter` writes `/cam0/image_raw` (`sensor_msgs/Image`, `mono8`) and `/imu0` (`sensor_msgs/Imu`) interleaved in timestamp order — zero ROS install needed on the phone or conversion step on the PC.
- **Zero native build required**: pure Kotlin + `org.opencv:opencv:4.14.0` from Maven Central.

## Exported Kalibr Bundle

Tapping **Export latest .bag** (or selecting a recording via **Sessions…**) writes a self-contained folder under `Download/imucalib/bag-<timestamp>/`:

| File | Description |
|---|---|
| `kalibr-imu-calib-*.bag` | Uncompressed ROS 1 Bag v2.0 with `/cam0/image_raw` (`mono8`) and `/imu0` |
| `aprilgrid_target.yaml` | AprilGrid `targetCols`, `targetRows`, `tagSize`, `tagSpacing` matching the app settings |
| `imu.yaml` | Measured Allan-variance IMU noise parameters (or a phone MEMS prior with the recorded sample rate) |
| `camera_model.json` | Reference Camera2 factory intrinsics + focus distance at the captured resolution |
| `run_kalibr.sh` | One-command Docker runner for camera + camera–IMU calibration |

## Building

Requires JDK 17+ and the Android SDK (`compileSdk 36`, `minSdk 29`).

```bash
./gradlew testDebugUnitTest assembleDebug
```

The debug APK is written to `app/build/outputs/apk/debug/app-debug.apk`.

## Calibration Workflow

1. Print a standard Kalibr AprilGrid (e.g., 6×6 `36h11`, 22 mm tags, spacing `0.3`) and enter its dimensions under **Target**.
2. *(Optional, once per device)* Place the phone flat on a table and tap **Measure IMU noise (stationary)** for 5–20 minutes so `imu.yaml` uses your device's measured Allan-deviation parameters.
3. Point at the AprilGrid 30–60 cm away, adjust exposure/ISO if needed, tap **Lock focus at current**, and tap **Record**.
4. Move smoothly through all 6 DoF (rotate and translate along X, Y, Z) while keeping the board in view until all axes show `✓`, then tap **Stop**.
5. Tap **Export latest .bag**, copy `Download/imucalib/bag-<timestamp>/` to your PC, and run:

```bash
cd bag-<timestamp>
bash run_kalibr.sh
```

This runs `kalibr_calibrate_cameras` followed by `kalibr_calibrate_imu_camera` inside `stereolabs/kalibr:latest` and outputs `*-camchain-imucam.yaml` (intrinsics, `T_cam_imu`, and `timeshift_cam_imu`).

## License

GNU Affero General Public License v3.0 — see [LICENSE](LICENSE).
