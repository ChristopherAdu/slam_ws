# Multi-Sensor SLAM on Embedded Linux

A real-time multi-sensor SLAM stack built on ROS 2 Jazzy and RTAB-Map, deployed on a Raspberry Pi 4 / GoPiGo3 platform. Fuses RGB-D, 2D LiDAR, 9-DOF IMU, and wheel odometry; validated through three controlled experimental sessions across well-lit, low-light, and populated environments (487 m total trajectory).

[![ROS2](https://img.shields.io/badge/ROS2-Jazzy-blue)](https://docs.ros.org/en/jazzy/)
[![Ubuntu](https://img.shields.io/badge/Ubuntu-24.04-orange)](https://ubuntu.com/)
[![License](https://img.shields.io/badge/License-MIT-green)](LICENSE)

<p align="center">
  <img src="docs/hardware_rig.jpg" alt="SLAM rig: GoPiGo3 + RPLiDAR A1 + VectorNav VN-100 IMU" width="600"/>
</p>

<sub>GoPiGo3 chassis with RPLiDAR A1 (top), VectorNav VN-100 9-DOF IMU (red anodized housing, axes marked), and Raspberry Pi 4 visible underneath the acrylic.</sub>

<p align="center">
  <img src="docs/hardware_camera.jpg" alt="Intel RealSense D435i mounted forward-facing on the rig" width="500"/>
</p>

<sub>Intel RealSense D435i (top, forward-facing): provides aligned color + depth at 640×480 @ 30 Hz. The three lower lenses on the GoPiGo3 front plate are the IR projector, left/right IR stereo pair, and the RGB sensor.</sub>

<p align="center">
  <img src="docs/slam_demo.gif" alt="Live SLAM demo — RTAB-Map building the map in real time" width="640"/>
</p>

<sub>Live SLAM during data collection — RTAB-Map fusing RGB-D, LiDAR, and VN-100 IMU streams in real time on the Raspberry Pi 4.</sub>

## Headline Result

**2.50 % drift over 248.8 m in a low-light corridor — outperforming the well-lit baseline.**

The system achieved its **best localization accuracy in the low-light session**, contrary to the conventional expectation that visual SLAM degrades in poor lighting. Root cause: the RealSense D435i derives depth from active infrared stereo, which is invariant to ambient illumination, while the additional sparse visual features in the low-light corridor (variable shadows, glare patches) gave RTAB-Map's loop-closure detector richer signatures to match against. LiDAR and IMU continued unimpeded.

## Quantitative Results

Drift measured between final SLAM-reported pose and the trajectory closure point of each run.

| Session | Environment | Distance | Duration | 2D Drift | 3D Drift | Drift % |
|---|---|---:|---:|---:|---:|---:|
| 1 | Well-lit corridor | 115.7 m | 16:00 | 11.19 m | 11.22 m | **9.67 %** |
| 2 | **Low-light corridor** | **248.8 m** | 19:00 | **6.22 m** | **6.95 m** | **2.50 %** |
| 3 | Populated area | 122.5 m | 8:39 | 24.81 m | 24.84 m | 20.26 % |

Full per-session metrics, per-sensor frequency breakdowns, and analysis methodology: [`slam_analysis/analysis/COMPARATIVE_ANALYSIS.md`](slam_analysis/analysis/COMPARATIVE_ANALYSIS.md).

### Trajectories

| Session 1 — Well-lit | Session 2 — Low-light | Session 3 — Populated |
|---|---|---|
| ![Well-lit trajectory](slam_analysis/analysis/results_session1_welllit/plots/welllit_20251201_025554_trajectories.png) | ![Low-light trajectory](slam_analysis/analysis/results_session2_lowlight/plots/lowlight_20251201_031817_trajectories.png) | ![Populated trajectory](slam_analysis/analysis/results_session3_populated/plots/populated_20251201_171814_trajectories.png) |

### Drift over distance — best session (low-light, 248.8 m)

![Low-light drift over distance](slam_analysis/analysis/results_session2_lowlight/plots/lowlight_20251201_031817_drift_over_distance.png)

## Hardware

| Component | Model | Role | Rate |
|---|---|---|---:|
| RGB-D camera | Intel RealSense D435i | Visual + depth, integrated IMU | 30 Hz (depth) |
| 2D LiDAR | SLAMTEC RPLiDAR A1 | 360° planar range | ~11 Hz |
| 9-DOF IMU | VectorNav VN-100 | Orientation, accel, gyro, mag | 40 Hz |
| Wheel encoders | GoPiGo3 (Dexter Industries) | Differential drive odometry | (target 10 Hz — see Limitations) |
| Compute | Raspberry Pi 4 (8 GB) | All ROS 2 nodes on-board | — |
| OS | Ubuntu 24.04 (Noble) | — | — |

Sensor extrinsics, intrinsics, and mounting offsets: [`docs/HARDWARE.md`](docs/HARDWARE.md).

## Architecture

```
                 ┌─────────────┐
                 │ RPLiDAR A1  │── /scan ─────────────┐
                 └─────────────┘                       │
  ┌────────────────────┐                              ▼
  │ RealSense D435i    │── /camera/color/image_raw ──┐
  │  (color + depth +  │── /camera/depth/image_rect ─┤
  │   internal IMU)    │── /camera/color/camera_info ┤
  └────────────────────┘                              │       ┌──────────────────┐
                                                      ├──────▶│ rtabmap_slam     │
  ┌────────────────────┐                              │       │  (RGB-D + LiDAR  │── /map
  │ VectorNav VN-100   │                              │       │   + IMU fusion,  │── /cloud_map
  │  custom serial     │── /imu/data ─────────────────┤       │   loop closure,  │── /mapGraph
  │  driver (C++)      │── /imu/mag                   │       │   pose-graph opt)│── /localization_pose
  └────────────────────┘                              │       └──────────────────┘
                                                      │
  ┌────────────────────┐                              │
  │ GoPiGo3 node       │── /odom ─────────────────────┘
  │  wheel encoders    │── /encoder_left, _right
  └────────────────────┘
```

The VectorNav driver ([`src/vn100_driver/`](src/vn100_driver/)) is a from-scratch C++ ROS 2 node:
- Configures the VN-100 over serial (UART, 115200 baud, 8N1) using the proprietary `$VNWRG` register-write commands
- Parses NMEA-style `$VNYMR` ASCII sentences (Yaw / Pitch / Roll / Mag / Accel / Gyro)
- Converts YPR → quaternion in-driver
- Publishes `sensor_msgs/Imu` and `sensor_msgs/MagneticField` at 40 Hz

## Quick Start

### Prerequisites
- Ubuntu 24.04 with ROS 2 Jazzy desktop installed
- `python3-colcon-common-extensions`, `python3-rosdep`
- For data replay: ~50 GB free disk (raw bags decompress to ~41 GB)

### Build

```bash
git clone https://github.com/ChristopherAdu/slam_ws.git
cd slam_ws
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

### Run on hardware

```bash
ros2 launch slam_system.launch.py          # full system + RViz
# or
ros2 launch slam_headless.launch.py        # data collection only
```

### Replay a recorded session

Raw MCAP bags (12 GB compressed, 41 GB uncompressed) are hosted off-repo:
**[Google Drive — slam_data.zip](https://drive.google.com/file/d/1Eg1j6t9TIa0hbAy-Ouhw-5O4dFL9KoiZ/view?usp=sharing)**

```bash
unzip slam_data.zip -d ~/slam_ws/
ls ~/slam_ws/data/
# session1_welllit/  session2_lowlight/  session3_populated/

ros2 bag play ~/slam_ws/data/session2_lowlight/lowlight_20251201_031817 \
  --clock --rate 1.0
```

### Reproduce the analysis

```bash
cd slam_analysis/analysis
python3 -m venv venv && source venv/bin/activate
pip install -r requirements.txt
python analyze_all_sessions.py            # rebuilds every plot + comparative_results.json
```

## Repository Layout

```
slam_ws/
├── src/
│   ├── vn100_driver/             # custom C++ ROS 2 driver for VectorNav VN-100
│   ├── ros2_gopigo3_node/        # GoPiGo3 differential-drive interface
│   ├── ros2_gopigo3_msg/         # GoPiGo3 message defs
│   ├── realsense-ros/            # vendored Intel RealSense driver
│   ├── sllidar_ros2/             # vendored SLAMTEC RPLiDAR driver
│   └── launch/
│       ├── slam_system.launch.py     # full stack incl. RViz
│       └── slam_headless.launch.py   # data collection (no GUI)
├── slam_analysis/analysis/
│   ├── slam_analyzer.py          # per-session analyzer (1.2k LoC)
│   ├── analyze_all_sessions.py   # batch driver
│   ├── config.yaml               # drift / frequency / jitter thresholds
│   ├── results_session1_welllit/     # JSON + TXT report + 5 plots
│   ├── results_session2_lowlight/
│   ├── results_session3_populated/
│   ├── comparative_results.json
│   └── COMPARATIVE_ANALYSIS.md   # full cross-session writeup
├── docs/
│   ├── hardware_rig.jpg          # hero photo (rig side view)
│   ├── hardware_topdown.jpg      # top-down sensor layout
│   ├── hardware_camera.jpg       # RealSense D435i mounted forward-facing
│   ├── slam_demo.gif             # live SLAM demo
│   └── HARDWARE.md               # extrinsics + intrinsics + mounting
├── PROJECT_REPORT.md             # course-deliverable report
└── README.md                     # this file
```

## Known Limitations

These are documented honestly because they shape how the results should be read:

1. **Wheel-encoder publish rate ran at 0.4–1.0 Hz across all three sessions** (target: 10 Hz). Root cause is GoPiGo3 motor-controller communication on the I²C bus to the Pi — a hardware-level issue independent of the ROS 2 stack. RTAB-Map's RGB-D + IMU visual-inertial odometry compensated; SLAM operated normally, but odometry was effectively decorative. See [`COMPARATIVE_ANALYSIS.md` § 1.4](slam_analysis/analysis/COMPARATIVE_ANALYSIS.md).
2. **Session 3 drift was 20 % over 122 m** in the populated environment. People moving through the LiDAR's plane introduced spurious geometric features that occasionally drove pose-graph nodes; loop closures over the populated area were noisier than over corridors. The number is real, not a bug.
3. **No external ground-truth.** Drift is computed against the closure point of each run (the operator returned to the same start pose visually). A motion-capture or marker-based ground truth would tighten the absolute numbers, but the relative comparison across sessions is robust.
4. **Sessions cover indoor corridors and one populated indoor area only.** No outdoor, no large-volume, no high-dynamic-velocity validation.

## Course Context

- **Course:** EECE5554 — Robotics Sensing and Navigation
- **Institution:** Northeastern University
- **Term:** Fall 2025
- **Author:** Christopher Adu

## Acknowledgments

- [RTAB-Map](http://introlab.github.io/rtabmap/) — Mathieu Labbé, IntRoLab, Université de Sherbrooke
- [Intel RealSense SDK](https://github.com/IntelRealSense/librealsense)
- [SLAMTEC RPLiDAR ROS 2 driver](https://github.com/Slamtec/sllidar_ros2)
- [VectorNav VN-100 ICD](https://www.vectornav.com/) (used to write the custom driver)
- Dexter Industries — GoPiGo3 platform

## License

MIT — see [LICENSE](LICENSE).
