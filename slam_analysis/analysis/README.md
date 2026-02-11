# SLAM Data Analysis Tools
## Professional Analysis Suite for Multi-Sensor SLAM Systems

**Author:** Christopher Adu  
**Course:** EECE5554 - Robotics Sensing and Navigation  
**Institution:** Northeastern University  
**Date:** December 2025

---

## Overview

This analysis suite provides tools for analyzing real-world SLAM data collected from a multi-sensor robotic system. The tools are designed to work with ROS2 Jazzy bags in MCAP format.

### System Configuration
- **LiDAR:** RPLiDAR A1 (10-12 Hz)
- **RGB-D Camera:** Intel RealSense D435i
- **IMU:** VectorNav VN-100 (40 Hz)
- **Platform:** GoPiGo3 with wheel encoders
- **SLAM:** RTABMap (RGB-D + LiDAR + IMU fusion)

---

## Installation

### Prerequisites

**Ubuntu 24.04 uses externally-managed Python environments. Choose one of these methods:**

#### Method 1: Use System Packages (Recommended for ROS2)
```bash
# Install system packages (most are already installed with ROS2)
sudo apt update
sudo apt install python3-numpy python3-matplotlib python3-scipy python3-yaml

# Install rosbags (not in apt, use pipx or venv)
pipx install rosbags
# OR create a virtual environment (see Method 2)
```

#### Method 2: Virtual Environment (Isolated)
```bash
# Create virtual environment
cd ~/slam_ws/data/analysis
python3 -m venv venv
source venv/bin/activate

# Install all dependencies
pip install -r requirements.txt

# When done, deactivate
deactivate
```

#### Method 3: User Install (Simple but not isolated)
```bash
# Install to user directory
pip install --user rosbags numpy matplotlib scipy pyyaml
```

### Requirements File
The `requirements.txt` includes:
```
rosbags>=0.9.15
numpy>=1.24.0
matplotlib>=3.7.0
scipy>=1.10.0
pyyaml>=6.0
pandas>=2.0.0  # Optional
seaborn>=0.12.0  # Optional
```

---

## Available Tools

### 1. **analyze_slam_data.py**
Basic analysis tool using metadata for quick insights.

**Features:**
- Topic frequency analysis
- Message count statistics
- Basic sensor data extraction
- Simple plotting

**Usage:**
```bash
# Basic analysis
python analyze_slam_data.py ~/slam_ws/data/session1_welllit/welllit_20251201_025554/

# With plots
python analyze_slam_data.py ~/slam_ws/data/session1_welllit/welllit_20251201_025554/ --plot

# Extract specific topics
python analyze_slam_data.py ~/slam_ws/data/session1_welllit/welllit_20251201_025554/ \
    --topics /scan /imu/data /odom --extract
```

---

### 2. **extract_trajectory.py**
Specialized tool for trajectory analysis and comparison.

**Features:**
- Odometry trajectory extraction
- SLAM localization trajectory extraction
- Drift calculation
- 2D and 3D trajectory visualization
- Trajectory length and speed analysis

**Usage:**
```bash
# Extract and analyze trajectories
python extract_trajectory.py ~/slam_ws/data/session1_welllit/welllit_20251201_025554/

# With visualization
python extract_trajectory.py ~/slam_ws/data/session1_welllit/welllit_20251201_025554/ --plot

# Custom output directory
python extract_trajectory.py ~/slam_ws/data/session1_welllit/welllit_20251201_025554/ \
    --plot --output ./my_results
```

**Output:**
- Trajectory length (meters)
- Average speed (m/s)
- Drift analysis (odometry vs SLAM)
- 2D trajectory plot
- 3D trajectory plot
- Height profile over time

---

### 3. **slam_analyzer.py**
Professional-grade comprehensive analysis tool.

**Features:**
- Complete sensor data extraction
- Frequency analysis with jitter metrics
- Odometry quality assessment
- IMU data analysis
- SLAM performance metrics
- Drift calculation
- Comprehensive visualizations
- JSON results export
- Detailed text reports

**Usage:**
```bash
# Full analysis (recommended)
python comprehensive_slam_analyzer.py ~/slam_ws/data/session1_welllit/welllit_20251201_025554/

# Specify output directory
python comprehensive_slam_analyzer.py ~/slam_ws/data/session1_welllit/welllit_20251201_025554/ \
    --output ./analysis_results

# Quick analysis without plots
python comprehensive_slam_analyzer.py ~/slam_ws/data/session1_welllit/welllit_20251201_025554/ \
    --no-plots
```

**Output Files:**
- `{session}_analysis_results.json` - Complete metrics in JSON format
- `{session}_analysis_report.txt` - Human-readable report
- `plots/{session}_frequencies.png` - Sensor frequency timeline
- `plots/{session}_trajectories.png` - Trajectory comparison
- `plots/{session}_imu.png` - IMU data visualization

---

## Quick Start Guide

### Step 1: Verify Data

```bash
# Check bag info
cd ~/slam_ws/data
ros2 bag info session1_welllit/welllit_20251201_025554/
```

### Step 2: Run Basic Analysis

```bash
# Navigate to analysis directory
cd ~/slam_ws/data/analysis

# Run comprehensive analysis
python comprehensive_slam_analyzer.py ../session1_welllit/welllit_20251201_025554/
```

### Step 3: Review Results

```bash
# View results
cd analysis_results
ls -lh

# View JSON results
cat welllit_20251201_025554_analysis_results.json | jq .

# View plots
eog plots/*.png  # Or use your preferred image viewer
```

---

## Analysis Metrics

### Sensor Frequencies
- **Mean Frequency:** Average message rate (Hz)
- **Std Frequency:** Standard deviation of frequency
- **Jitter:** Timing variability (percentage)
- **Min/Max Intervals:** Message timing bounds

### Odometry Quality
- **Total Distance:** Cumulative distance traveled (m)
- **Average Speed:** Mean velocity (m/s)
- **Update Rate:** Odometry message frequency (Hz)
- **Position Range:** X, Y, Z bounds (m)

### IMU Analysis
- **Acceleration:** Mean and std deviation (m/s²)
- **Gyroscope:** Mean and std deviation (rad/s)
- **Magnitude Statistics:** Overall sensor performance

### SLAM Performance
- **SLAM Updates:** Number of SLAM processing cycles
- **Map Updates:** 2D occupancy grid updates
- **Point Cloud Updates:** 3D reconstruction updates
- **Localization Rate:** Pose estimate frequency (Hz)

### Drift Analysis
- **2D Drift:** Horizontal position error (m)
- **3D Drift:** Total position error (m)
- **Drift Percentage:** Error relative to distance traveled (%)

---

## Batch Analysis

### Analyze All Sessions

Create `batch_analyze.sh`:

```bash
#!/bin/bash

# Batch analysis script
SESSIONS=(
    "session1_welllit/welllit_20251201_025554"
    "session2_lowlight/lowlight_20251201_031817"
    "session3_populated/populated_20251201_171814"
)

for session in "${SESSIONS[@]}"; do
    echo "Analyzing $session..."
    python comprehensive_slam_analyzer.py ~/slam_ws/data/$session/
    echo "---"
done

echo "Batch analysis complete!"
```

Make executable and run:
```bash
chmod +x batch_analyze.sh
./batch_analyze.sh
```

---

## Interpreting Results

### Good Performance Indicators
✅ **LiDAR:** 10-12 Hz, low jitter (<5%)  
✅ **IMU:** 35-40 Hz, consistent readings  
✅ **Odometry:** >5 Hz update rate  
✅ **SLAM:** Regular updates, low drift (<2%)  
✅ **Drift:** <15cm per 100m traveled

### Issues to Investigate
⚠️ **High Jitter:** >10% indicates timing problems  
⚠️ **Low Odometry Rate:** <1 Hz suggests encoder issues  
⚠️ **High Drift:** >5% indicates poor sensor fusion  
⚠️ **Missing Data:** Zero message counts on expected topics

---

## Troubleshooting

### Common Issues

**1. Import Errors**
```bash
# Install missing packages
pip install rosbags numpy matplotlib scipy pyyaml
```

**2. Permission Errors**
```bash
# Make scripts executable
chmod +x *.py
```

**3. Memory Issues (Large Bags)**
```bash
# Use --no-plots for quick analysis
python comprehensive_slam_analyzer.py <bag_path> --no-plots
```

**4. Visualization Issues**
```bash
# Install display backend
sudo apt install python3-tk

# Or use non-interactive backend
export MPLBACKEND=Agg
```

---

## Data Structure

### Expected Bag Structure
```
session_name/
├── session_name_0.mcap          # Main data file
└── metadata.yaml                # Bag metadata
```

### Output Structure
```
analysis_results/
├── session_name_analysis_results.json
├── session_name_analysis_report.txt
└── plots/
    ├── session_name_frequencies.png
    ├── session_name_trajectories.png
    └── session_name_imu.png
```

---

## Advanced Usage

### Custom Analysis

```python
#!/usr/bin/env python3
from comprehensive_slam_analyzer import ComprehensiveSLAMAnalyzer

# Create analyzer
analyzer = ComprehensiveSLAMAnalyzer(
    bag_path='~/slam_ws/data/session1_welllit/welllit_20251201_025554/',
    output_dir='./custom_results'
)

# Extract data
analyzer.extract_all_data()

# Run specific analyses
freq_stats = analyzer.analyze_sensor_frequencies()
odom_stats = analyzer.analyze_odometry_quality()
imu_stats = analyzer.analyze_imu_data()
slam_stats = analyzer.analyze_slam_performance()
drift_stats = analyzer.calculate_drift()

# Generate outputs
analyzer.generate_comprehensive_plots()
analyzer.save_results()
analyzer.generate_report()
```

### Extract Specific Topics

```python
from rosbags.rosbag2 import Reader
from rosbags.serde import deserialize_cdr

bag_path = '~/slam_ws/data/session1_welllit/welllit_20251201_025554/'

with Reader(bag_path) as reader:
    connections = [x for x in reader.connections if x.topic == '/scan']
    
    for connection, timestamp, rawdata in reader.messages(connections=connections):
        msg = deserialize_cdr(rawdata, connection.msgtype)
        # Process LiDAR scan
        print(f"Scan at {timestamp/1e9:.3f}s: {len(msg.ranges)} points")
```

---

## Performance Benchmarks

### Expected Analysis Times
- **Basic Analysis:** 10-30 seconds
- **Trajectory Extraction:** 30-60 seconds
- **Comprehensive Analysis:** 2-5 minutes
- **With Plots:** +1-2 minutes

### Memory Usage
- **Small Bags (<5GB):** ~500MB RAM
- **Medium Bags (5-15GB):** ~1-2GB RAM
- **Large Bags (>15GB):** ~2-4GB RAM

---

## Contributing

### Adding New Analysis Features

1. Create new analysis method in analyzer class
2. Add command-line argument
3. Update documentation
4. Test with real data

### Reporting Issues

Include:
- Bag file size and duration
- Error messages
- Python version
- Installed package versions

---

## References

### Documentation
- [ROS2 Jazzy Documentation](https://docs.ros.org/en/jazzy/)
- [RTABMap Documentation](http://wiki.ros.org/rtabmap_ros)
- [rosbags Library](https://gitlab.com/ternaris/rosbags)

### Related Tools
- `ros2 bag` - ROS2 bag command-line tools
- `rtabmap-databaseViewer` - RTABMap database viewer
- `rviz2` - ROS2 visualization tool

---

## License

MIT License - See project root for details

---

## Contact

**Christopher Adu**  
Northeastern University  
EECE5554 - Robotics Sensing and Navigation  
Fall 2025

---

## Changelog

### v1.0 (December 2025)
- Initial release
- Basic analysis tools
- Trajectory extraction
- Comprehensive analyzer
- Visualization suite

---

**Last Updated:** December 3, 2025
