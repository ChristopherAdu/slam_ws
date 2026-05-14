# Hardware: Sensors, Mounting, and Calibration

This document captures the physical configuration, sensor extrinsics, and intrinsics used during data collection for the three SLAM sessions reported in [`COMPARATIVE_ANALYSIS.md`](../slam_analysis/analysis/COMPARATIVE_ANALYSIS.md).

## Platform

| | |
|---|---|
| Chassis | GoPiGo3 (Dexter Industries), differential drive |
| Compute | Raspberry Pi 4 Model B, 4 GB RAM |
| OS | Ubuntu 24.04 (Noble Numbat), 64-bit |
| ROS distribution | ROS 2 Jazzy Jalisco |
| Power | GoPiGo3 onboard battery pack (8 × AA NiMH) |

## Sensor Stack

| Sensor | Model | Interface | Configured Rate | Driver |
|---|---|---|---:|---|
| RGB-D camera | Intel RealSense D435i | USB 3.0 | 30 Hz | `realsense2_camera` (vendored, `src/realsense-ros/`) |
| 2D LiDAR | SLAMTEC RPLiDAR A1 | USB-UART (256000 baud) | ~11 Hz | `sllidar_ros2` (vendored, `src/sllidar_ros2/`) |
| 9-DOF IMU | VectorNav VN-100 | UART (115200 baud, 8N1) | 40 Hz | `vn100_driver` (custom, `src/vn100_driver/`) |
| Wheel encoders | GoPiGo3 motor controller | I²C via GoPiGo3 board | nominally 10 Hz, observed 0.4–1.0 Hz (see `COMPARATIVE_ANALYSIS.md` § 1.4) | `ros2_gopigo3_node` |

## Coordinate Frames and Static Extrinsics

All extrinsics are published as `static_transform_publisher` nodes from the launch files (`src/launch/slam_system.launch.py`, lines ~80–103). Origin frame is `base_link`, located at the geometric center of the GoPiGo3 chassis at the height of the wheel axles.

| Frame | Parent | x (m) | y (m) | z (m) | roll | pitch | yaw |
|---|---|---:|---:|---:|---:|---:|---:|
| `base_link` | — (root) | 0 | 0 | 0 | 0 | 0 | 0 |
| `laser_frame` (RPLiDAR A1) | `base_link` | 0.00 | 0.00 | 0.10 | 0 | 0 | 0 |
| `camera_link` (RealSense D435i) | `base_link` | 0.05 | 0.00 | 0.15 | 0 | 0 | 0 |
| `imu_link` (VN-100) | `base_link` | 0.00 | 0.00 | 0.05 | 0 | 0 | 0 |

> Extrinsics were measured by tape against the chassis. They are precise enough for the indoor-corridor scale of this project but were **not** refined via a target-based calibration procedure. For higher-accuracy work (sub-cm), refine via Kalibr (camera-IMU) and a manual Lidar-camera target alignment.

## RealSense D435i Intrinsics

Intrinsics are loaded directly from the camera's onboard EEPROM by the `realsense2_camera` driver and republished on `/camera/camera/color/camera_info` and `/camera/camera/depth/camera_info`. We do not override them.

Configured streams (`src/launch/slam_system.launch.py`):
- Color: 640 × 480 @ 30 Hz
- Depth: 640 × 480 @ 30 Hz, aligned to color (`align_depth.enable=true`)
- Internal accel + gyro enabled (`enable_gyro=true`, `enable_accel=true`, `unite_imu_method=1`)

The internal D435i IMU is captured but **not used** for fusion in this stack — orientation comes from the higher-grade VN-100. The internal IMU is logged for completeness.

## VectorNav VN-100 Configuration

Configured at runtime by `src/vn100_driver/src/vn100_node.cpp`:

```
Output rate:        40 Hz
Output message:     $VNYMR  (Yaw / Pitch / Roll / Mag / Accel / Gyro, ASCII)
Serial config:      8N1, no flow control, raw mode
Frame:              imu_link
```

The driver:
1. Opens the serial port (`/dev/vn100`) and configures termios (8N1, raw, no flow control).
2. Issues `$VNWRG,07,40*XX` to set the asynchronous output rate to 40 Hz.
3. Issues `$VNWRG,75,2,16,01,0050*XX` to select Group 2 (IMU) output.
4. Reads `$VNYMR` ASCII frames in a 40 Hz timer.
5. Parses YPR (degrees) → quaternion in-driver, populates `sensor_msgs/Imu.orientation`.
6. Populates `linear_acceleration` (m/s²) and `angular_velocity` (rad/s) from the corresponding fields.
7. Publishes `sensor_msgs/MagneticField` from the magnetometer fields.

No on-line bias estimation is performed. Static bias from a 60-second stationary capture (acceleration mean ≈ `[0.47, 0.04, -9.62] m/s²`, gyroscope mean ≈ `[5e-4, 7e-4, -7e-3] rad/s`) is documented in the per-session analysis JSON files (e.g., `slam_analysis/analysis/results_session1_welllit/welllit_20251201_025554_analysis_results.json`, key `imu`).

## RPLiDAR A1 Configuration

```
Serial baud:        256000
Scan mode:          Sensitivity
Angle compensation: enabled
Frame:              laser_frame
```

Effective scan rate observed during data collection: 11.0 Hz (Session 1), 11.7 Hz (Session 2), 8.3 Hz (Session 3) — see `COMPARATIVE_ANALYSIS.md` § 1.1.

## RTAB-Map Topic Wiring

The launch file remaps the following topics into `rtabmap`:

| Internal RTAB-Map topic | External topic |
|---|---|
| `rgb/image` | `/camera/camera/color/image_raw` |
| `rgb/camera_info` | `/camera/camera/color/camera_info` |
| `depth/image` | `/camera/camera/depth/image_rect_raw` |
| `scan` | `/scan` |
| `odom` | `/odom` |
| `imu` | `/imu/data` |

Key RTAB-Map parameters (full list in `src/launch/slam_system.launch.py`):

```
RGBD/AngularUpdate:     0.01      # rad — pose update threshold
RGBD/LinearUpdate:      0.01      # m — pose update threshold
Odom/Strategy:          0         # Frame-to-Map
Vis/MinInliers:         15
Vis/InlierDistance:     0.1       # m
Optimizer/Strategy:     0         # TORO (default)
Optimizer/Slam2D:       true
Mem/STMSize:            30
```

## Reproducibility Notes

- The static TF tree is hard-coded in the launch file. To recalibrate, edit the `static_transform_publisher` arguments in `slam_system.launch.py` (lines ~80–103) and rebuild.
- All ROS 2 topics produced during data collection are captured into MCAP bags and published to Google Drive — see the README for the link. The bags include the TF tree, so replays don't need the original hardware.
- Sensor serial-port assignments are managed via udev rules (`/dev/rplidar`, `/dev/vn100`). On a fresh machine, either re-create the udev rules or edit the device paths in the launch files to match enumeration order.

## What's Missing (Honest Calibration Status)

For a research-grade calibration the following would be added; for this course project they were not performed:

1. **Camera-IMU temporal + extrinsic calibration via Kalibr.** Both for the VN-100 ↔ D435i pair and for the D435i internal IMU.
2. **LiDAR-camera extrinsic calibration via a checkerboard / AR-tag target.**
3. **VN-100 magnetometer hard-iron / soft-iron calibration** in the deployment environment.
4. **VN-100 Allan variance characterization** for gyro/accel noise model parameters in EKF tuning.

Anyone reproducing or extending this work should treat the current extrinsics as a coarse starting point and refine before claiming sub-cm accuracy.
