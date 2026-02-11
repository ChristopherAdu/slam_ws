# SLAM Workspace - Multi-Sensor SLAM System

[![ROS2](https://img.shields.io/badge/ROS2-Jazzy-blue)](https://docs.ros.org/en/jazzy/)
[![Ubuntu](https://img.shields.io/badge/Ubuntu-24.04-orange)](https://ubuntu.com/)
[![License](https://img.shields.io/badge/License-MIT-green)](LICENSE)

A comprehensive ROS2 workspace implementing and analyzing a multi-sensor SLAM (Simultaneous Localization and Mapping) system for autonomous navigation on a GoPiGo3 mobile robot platform.

## 🤖 System Overview

### Hardware Platform
- **Robot:** GoPiGo3 mobile robot with differential drive
- **Sensors:**
  - **Intel RealSense D435i** - RGB-D camera (640x480 @ 30Hz)
  - **RPLiDAR A1** - 2D laser scanner (360° @ 10-12Hz)
  - **VectorNav VN-100** - 9-axis IMU (40Hz)
  - **Wheel Encoders** - Odometry feedback

### Software Stack
- **ROS2:** Jazzy Jalisco
- **SLAM Algorithm:** RTAB-Map (Real-Time Appearance-Based Mapping)
- **OS:** Ubuntu 24.04 (Noble Numbat)
- **Languages:** Python 3.12, C++17

## 📊 Project Highlights

This project demonstrates:
- ✅ Multi-sensor fusion for robust localization
- ✅ Real-time 3D mapping and 2D occupancy grids
- ✅ Loop closure detection for drift correction
- ✅ Comparative analysis across 3 environmental conditions:
  - Well-lit environment
  - Low-light conditions
  - Populated/dynamic environment
- ✅ Research-grade analysis tools with quantitative metrics
- ✅ Comprehensive visualization suite

## 📁 Repository Structure

```
slam_ws/
├── src/                          # ROS2 source packages
│   ├── realsense-ros/           # Intel RealSense camera driver
│   ├── sllidar_ros2/            # SLAMTEC RPLiDAR driver
│   ├── ros2_gopigo3_node/       # GoPiGo3 ROS2 interface
│   ├── ros2_gopigo3_msg/        # GoPiGo3 custom messages
│   ├── vn100_driver/            # VectorNav IMU driver
│   └── launch/                  # Launch files for SLAM system
├── slam_analysis/               # Analysis tools and results
│   └── analysis/
│       ├── slam_analyzer.py     # Individual session analyzer
│       ├── analyze_all_sessions.py  # Batch analysis tool
│       ├── results_*/           # Analysis results and plots
│       └── README.md            # Analysis tools documentation
├── install/                     # Built ROS2 packages
├── docs/                        # Additional documentation
├── FINAL_PROJECT_REPORT_COMPLETE.md  # Detailed project report
├── PROJECT_REPORT.md            # Project summary
└── README.md                    # This file
```

**Note:** Raw SLAM data (41GB) is not included in this repository due to GitHub size constraints. Analysis results and visualizations are provided in `slam_analysis/analysis/results_*/`.

## 📦 Raw Data Download

The complete raw SLAM data is available for download:

**Google Drive:** [Download SLAM Data (12GB compressed)](https://drive.google.com/file/d/1Eg1j6t9TIa0hbAy-Ouhw-5O4dFL9KoiZ/view?usp=sharing)

- **Compressed Size:** 12GB
- **Uncompressed Size:** 41GB
- **Format:** ZIP archive containing ROS2 MCAP bag files
- **Contents:** All three experimental sessions (well-lit, low-light, populated)

### To Use the Data:

```bash
# Download the ZIP file from Google Drive
# Then extract to your slam_ws directory:
unzip slam_data.zip -d ~/slam_ws/

# Verify data structure
ls ~/slam_ws/data/
# Should show: session1_welllit/ session2_lowlight/ session3_populated/
```

## 🚀 Quick Start

### Prerequisites

```bash
# Ubuntu 24.04 with ROS2 Jazzy installed
sudo apt update
sudo apt install ros-jazzy-desktop python3-colcon-common-extensions python3-rosdep
```

### Clone and Build

```bash
# Clone repository
git clone https://github.com/ChristopherAdu/slam_ws.git
cd slam_ws

# Install dependencies
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -r -y

# Build workspace
colcon build --symlink-install

# Source workspace
source install/setup.bash
```

### Run SLAM System

```bash
# Launch SLAM system (requires hardware)
ros2 launch slam_system.launch.py

# Or launch headless (no visualization)
ros2 launch slam_headless.launch.py
```

## 📈 Analysis Results

Comprehensive analysis results are available for three experimental sessions:

### Session 1: Well-Lit Environment
- **Conditions:** Optimal lighting, minimal obstacles
- **Results:** `slam_analysis/analysis/results_session1_welllit/`
- Includes sensor frequency analysis, trajectory plots, IMU data, and drift metrics

### Session 2: Low-Light Conditions
- **Conditions:** Reduced lighting, challenging for visual SLAM
- **Results:** `slam_analysis/analysis/results_session2_lowlight/`
- Demonstrates SLAM performance in suboptimal lighting conditions

### Session 3: Populated Environment
- **Conditions:** Dynamic obstacles, people moving
- **Results:** `slam_analysis/analysis/results_session3_populated/`
- Tests robustness in dynamic, cluttered environments

### Analysis Outputs
Each session includes:
- **JSON Results:** Complete quantitative metrics
- **Text Reports:** Human-readable analysis summaries
- **Visualizations:** Sensor frequencies, trajectories, IMU data, drift plots
- **Comparative Analysis:** Cross-session performance comparison

See `slam_analysis/analysis/results_*/` for detailed results and `slam_analysis/analysis/COMPARATIVE_ANALYSIS.md` for comparative study.

## 🛠️ ROS2 Packages

### Core SLAM Packages
- **realsense2_camera** - RealSense D435i driver
- **realsense2_camera_msgs** - RealSense message definitions
- **sllidar_ros2** - RPLiDAR A1 driver
- **vn100_driver** - VectorNav IMU driver
- **ros2_gopigo3_node** - GoPiGo3 robot interface
- **ros2_gopigo3_msg** - GoPiGo3 message definitions

### Launch Files
- `slam_system.launch.py` - Full SLAM system with visualization
- `slam_headless.launch.py` - SLAM without GUI (for data collection)

## 📊 Analysis Tools

Comprehensive Python-based analysis suite for SLAM data evaluation:

### Tools
1. **slam_analyzer.py** - Analyze individual SLAM sessions
   - Sensor frequency analysis
   - Odometry quality metrics
   - IMU data validation
   - Drift calculation
   - Comprehensive visualizations

2. **analyze_all_sessions.py** - Batch analysis and comparison
   - Process multiple sessions
   - Generate comparative reports
   - Performance benchmarking

### Usage
```bash
cd slam_analysis/analysis

# Setup Python environment
python3 -m venv venv
source venv/bin/activate
pip install -r requirements.txt

# Analyze all sessions
python analyze_all_sessions.py

# Or analyze individual session
python slam_analyzer.py ../../data/session1_welllit/welllit_20251201_025554
```

See `slam_analysis/analysis/README.md` for detailed documentation.

## 📝 Documentation

- **[PROJECT_REPORT.md](FINAL_PROJECT_REPORT_COMPLETE.md)** - Comprehensive project report with methodology, results, and analysis
- **[slam_analysis/analysis/README.md](slam_analysis/analysis/README.md)** - Analysis tools documentation
- **[docs/](docs/)** - Additional documentation and guides

## 🎯 Key Features

### Multi-Sensor Fusion
- Combines RGB-D camera, 2D LiDAR, IMU, and wheel odometry
- Robust localization in various environmental conditions
- Redundancy for sensor failure scenarios

### Real-Time Performance
- 10Hz SLAM update rate
- Low-latency sensor processing
- Efficient loop closure detection

### Comprehensive Analysis
- Quantitative performance metrics
- Sensor data quality assessment
- Drift analysis and validation
- Comparative environmental studies

### Visualization
- Real-time RViz2 visualization
- 3D point cloud maps
- 2D occupancy grids
- Trajectory plots
- Sensor data graphs

## 🔬 Research Applications

This workspace is suitable for:
- Robotics research and education
- SLAM algorithm development
- Sensor fusion studies
- Autonomous navigation research
- Multi-sensor system integration

## 📚 Course Information

- **Course:** EECE5554 - Robotics Sensing and Navigation
- **Institution:** Northeastern University
- **Semester:** Fall 2025
- **Author:** Christopher Adu

## 🤝 Contributing

Contributions are welcome! Areas for improvement:
- Additional SLAM algorithms (ORB-SLAM, Cartographer)
- Enhanced sensor drivers
- More analysis tools
- Performance optimizations
- Documentation improvements

## 📄 License

This project is licensed under the MIT License - see the [LICENSE](LICENSE) file for details.

## 🙏 Acknowledgments

### Software & Libraries
- [ROS2 Jazzy](https://docs.ros.org/en/jazzy/) - Robot Operating System
- [RTAB-Map](http://introlab.github.io/rtabmap/) - Real-Time Appearance-Based Mapping
- [Intel RealSense SDK](https://github.com/IntelRealSense/librealsense) - RealSense camera support
- [SLAMTEC RPLiDAR SDK](https://github.com/Slamtec/rplidar_ros) - LiDAR driver
- [VectorNav SDK](https://www.vectornav.com/) - IMU support

### Hardware
- Dexter Industries - GoPiGo3 platform
- Intel - RealSense D435i camera
- SLAMTEC - RPLiDAR A1
- VectorNav - VN-100 IMU

## 📧 Contact

**Christopher Adu**  
Northeastern University  
EECE5554 - Robotics Sensing and Navigation  
Fall 2025

**Repository:** https://github.com/ChristopherAdu/slam_ws

## 🔗 Related Resources

- [ROS2 Documentation](https://docs.ros.org/en/jazzy/)
- [RTAB-Map Documentation](http://wiki.ros.org/rtabmap_ros)
- [Intel RealSense Documentation](https://dev.intelrealsense.com/)
- [RPLiDAR Documentation](https://www.slamtec.com/en/Lidar/A1)
- [VectorNav Documentation](https://www.vectornav.com/resources/documentation)

