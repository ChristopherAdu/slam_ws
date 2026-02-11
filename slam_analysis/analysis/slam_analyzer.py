#!/usr/bin/env python3
"""
SLAM Data Analyzer
Research-grade analysis tool for multi-sensor SLAM systems
Analyzes real-world data from ROS2 bags in MCAP format

Author: Christopher Adu
Course: EECE5554 - Robotics Sensing and Navigation
Institution: Northeastern University
Date: December 2025
"""

import argparse
import sys
import json
from pathlib import Path
from datetime import datetime, timedelta
from collections import defaultdict
import numpy as np
import matplotlib.pyplot as plt
import matplotlib.gridspec as gridspec
from scipy import stats
from scipy.spatial.transform import Rotation
import yaml

try:
    from rosbags.rosbag2 import Reader
    from rosbags.typesys import Stores, get_typestore
except ImportError:
    print("ERROR: rosbags library not installed!")
    print("Install with: pip install rosbags")
    sys.exit(1)


class SLAMAnalyzer:
    """
    Research-grade SLAM data analyzer with quantitative metrics and visualizations
    """
    
    def __init__(self, bag_path, output_dir=None):
        self.bag_path = Path(bag_path)
        self.output_dir = Path(output_dir) if output_dir else self.bag_path.parent / 'analysis_results'
        self.output_dir.mkdir(exist_ok=True, parents=True)
        
        # Data storage
        self.sensor_data = defaultdict(list)
        self.statistics = {}
        self.metadata = self.load_metadata()
        
        # Analysis results
        self.results = {
            'session_name': self.bag_path.name,
            'analysis_timestamp': datetime.now().isoformat(),
            'metrics': {}
        }
        
    def load_metadata(self):
        """Load bag metadata"""
        metadata_file = self.bag_path / 'metadata.yaml'
        if metadata_file.exists():
            with open(metadata_file, 'r') as f:
                return yaml.safe_load(f)
        return None
    
    def extract_all_data(self):
        """Extract all relevant sensor data from bag"""
        print(f"\n{'='*80}")
        print(f"EXTRACTING DATA FROM: {self.bag_path.name}")
        print(f"{'='*80}\n")
        
        topics_of_interest = {
            '/scan': 'lidar',
            '/imu/data': 'imu',
            '/imu/mag': 'magnetometer',
            '/odom': 'odometry',
            '/localization_pose': 'slam_pose',
            '/camera/color/image_raw': 'rgb_camera',
            '/camera/depth/image_rect_raw': 'depth_camera',
            '/info': 'slam_info',
            '/map': 'occupancy_map',
            '/cloud_map': 'point_cloud',
            '/mapGraph': 'pose_graph',
            '/tf': 'transforms',
            '/battery_voltage': 'battery',
            '/motor/encoder/left': 'encoder_left',
            '/motor/encoder/right': 'encoder_right'
        }
        
        # Create typestore for message deserialization
        typestore = get_typestore(Stores.ROS2_HUMBLE)
        
        with Reader(self.bag_path) as reader:
            # Get connections
            connections = [x for x in reader.connections if x.topic in topics_of_interest]
            
            print(f"Found {len(connections)} relevant topics")
            print("Extracting messages...")
            
            message_counts = defaultdict(int)
            
            for connection, timestamp, rawdata in reader.messages(connections=connections):
                topic = connection.topic
                sensor_type = topics_of_interest[topic]
                
                try:
                    # Deserialize message using typestore
                    msg = typestore.deserialize_cdr(rawdata, connection.msgtype)
                    
                    # Store timestamp and message
                    self.sensor_data[sensor_type].append({
                        'timestamp': timestamp / 1e9,  # Convert to seconds
                        'data': msg
                    })
                    
                    message_counts[sensor_type] += 1
                    
                except Exception as e:
                    print(f"Warning: Failed to deserialize {topic}: {e}")
                    continue
        
        # Print extraction summary
        print(f"\n{'Topic':<30} {'Messages Extracted':>20}")
        print(f"{'-'*30} {'-'*20}")
        for sensor_type, count in sorted(message_counts.items()):
            print(f"{sensor_type:<30} {count:>20,}")
        
        return self.sensor_data
    
    def analyze_sensor_frequencies(self):
        """Analyze message frequencies for all sensors"""
        print(f"\n{'='*80}")
        print("SENSOR FREQUENCY ANALYSIS")
        print(f"{'='*80}\n")
        
        freq_results = {}
        
        for sensor_type, messages in self.sensor_data.items():
            if len(messages) < 2:
                continue
            
            timestamps = np.array([msg['timestamp'] for msg in messages])
            timestamps.sort()
            
            # Calculate intervals
            intervals = np.diff(timestamps)
            
            # Calculate statistics
            freq_results[sensor_type] = {
                'message_count': len(messages),
                'duration': timestamps[-1] - timestamps[0],
                'mean_frequency': 1.0 / np.mean(intervals),
                'std_frequency': np.std(1.0 / intervals),
                'min_frequency': 1.0 / np.max(intervals),
                'max_frequency': 1.0 / np.min(intervals),
                'mean_interval': np.mean(intervals),
                'std_interval': np.std(intervals),
                'min_interval': np.min(intervals),
                'max_interval': np.max(intervals),
                'jitter': np.std(intervals) / np.mean(intervals) * 100  # Percentage
            }
        
        # Print results
        print(f"{'Sensor':<20} {'Count':>10} {'Mean Hz':>10} {'Std Hz':>10} {'Jitter %':>10}")
        print(f"{'-'*20} {'-'*10} {'-'*10} {'-'*10} {'-'*10}")
        
        for sensor_type, stats in sorted(freq_results.items()):
            print(f"{sensor_type:<20} {stats['message_count']:>10,} "
                  f"{stats['mean_frequency']:>10.2f} {stats['std_frequency']:>10.2f} "
                  f"{stats['jitter']:>10.2f}")
        
        self.results['metrics']['sensor_frequencies'] = freq_results
        return freq_results
    
    def analyze_odometry_quality(self):
        """Analyze odometry data quality"""
        print(f"\n{'='*80}")
        print("ODOMETRY QUALITY ANALYSIS")
        print(f"{'='*80}\n")
        
        if 'odometry' not in self.sensor_data or len(self.sensor_data['odometry']) < 2:
            print("No odometry data available")
            return None
        
        odom_data = self.sensor_data['odometry']
        
        # Extract positions and velocities
        positions = []
        velocities = []
        timestamps = []
        
        for msg_data in odom_data:
            pose = msg_data['data'].pose.pose
            twist = msg_data['data'].twist.twist
            
            positions.append([pose.position.x, pose.position.y, pose.position.z])
            velocities.append([twist.linear.x, twist.linear.y, twist.linear.z])
            timestamps.append(msg_data['timestamp'])
        
        positions = np.array(positions)
        velocities = np.array(velocities)
        timestamps = np.array(timestamps)
        
        # Calculate trajectory metrics
        distances = np.linalg.norm(np.diff(positions, axis=0), axis=1)
        total_distance = np.sum(distances)
        
        # Calculate speeds
        time_diffs = np.diff(timestamps)
        speeds = distances / time_diffs
        
        results = {
            'total_distance': float(total_distance),
            'duration': float(timestamps[-1] - timestamps[0]),
            'average_speed': float(np.mean(speeds)),
            'max_speed': float(np.max(speeds)),
            'position_range_x': [float(np.min(positions[:, 0])), float(np.max(positions[:, 0]))],
            'position_range_y': [float(np.min(positions[:, 1])), float(np.max(positions[:, 1]))],
            'position_range_z': [float(np.min(positions[:, 2])), float(np.max(positions[:, 2]))],
            'update_rate': float(len(odom_data) / (timestamps[-1] - timestamps[0]))
        }
        
        print(f"Total Distance Traveled: {results['total_distance']:.2f} m")
        print(f"Duration: {results['duration']:.2f} s ({results['duration']/60:.2f} min)")
        print(f"Average Speed: {results['average_speed']:.3f} m/s")
        print(f"Max Speed: {results['max_speed']:.3f} m/s")
        print(f"Update Rate: {results['update_rate']:.2f} Hz")
        print(f"X Range: [{results['position_range_x'][0]:.2f}, {results['position_range_x'][1]:.2f}] m")
        print(f"Y Range: [{results['position_range_y'][0]:.2f}, {results['position_range_y'][1]:.2f}] m")
        print(f"Z Range: [{results['position_range_z'][0]:.2f}, {results['position_range_z'][1]:.2f}] m")
        
        self.results['metrics']['odometry'] = results
        return results
    
    def analyze_imu_data(self):
        """Analyze IMU data quality"""
        print(f"\n{'='*80}")
        print("IMU DATA ANALYSIS")
        print(f"{'='*80}\n")
        
        if 'imu' not in self.sensor_data or len(self.sensor_data['imu']) < 2:
            print("No IMU data available")
            return None
        
        imu_data = self.sensor_data['imu']
        
        # Extract accelerations and angular velocities
        accel = []
        gyro = []
        
        for msg_data in imu_data:
            imu_msg = msg_data['data']
            accel.append([imu_msg.linear_acceleration.x,
                         imu_msg.linear_acceleration.y,
                         imu_msg.linear_acceleration.z])
            gyro.append([imu_msg.angular_velocity.x,
                        imu_msg.angular_velocity.y,
                        imu_msg.angular_velocity.z])
        
        accel = np.array(accel)
        gyro = np.array(gyro)
        
        # Calculate statistics
        results = {
            'message_count': len(imu_data),
            'acceleration': {
                'mean': accel.mean(axis=0).tolist(),
                'std': accel.std(axis=0).tolist(),
                'magnitude_mean': float(np.linalg.norm(accel, axis=1).mean()),
                'magnitude_std': float(np.linalg.norm(accel, axis=1).std())
            },
            'gyroscope': {
                'mean': gyro.mean(axis=0).tolist(),
                'std': gyro.std(axis=0).tolist(),
                'magnitude_mean': float(np.linalg.norm(gyro, axis=1).mean()),
                'magnitude_std': float(np.linalg.norm(gyro, axis=1).std())
            }
        }
        
        print(f"IMU Messages: {results['message_count']:,}")
        print(f"\nAcceleration (m/s²):")
        print(f"  Mean: [{results['acceleration']['mean'][0]:.3f}, "
              f"{results['acceleration']['mean'][1]:.3f}, "
              f"{results['acceleration']['mean'][2]:.3f}]")
        print(f"  Std:  [{results['acceleration']['std'][0]:.3f}, "
              f"{results['acceleration']['std'][1]:.3f}, "
              f"{results['acceleration']['std'][2]:.3f}]")
        print(f"  Magnitude: {results['acceleration']['magnitude_mean']:.3f} ± "
              f"{results['acceleration']['magnitude_std']:.3f} m/s²")
        
        print(f"\nGyroscope (rad/s):")
        print(f"  Mean: [{results['gyroscope']['mean'][0]:.3f}, "
              f"{results['gyroscope']['mean'][1]:.3f}, "
              f"{results['gyroscope']['mean'][2]:.3f}]")
        print(f"  Std:  [{results['gyroscope']['std'][0]:.3f}, "
              f"{results['gyroscope']['std'][1]:.3f}, "
              f"{results['gyroscope']['std'][2]:.3f}]")
        
        self.results['metrics']['imu'] = results
        return results
    
    def analyze_slam_performance(self):
        """Analyze SLAM performance metrics"""
        print(f"\n{'='*80}")
        print("SLAM PERFORMANCE ANALYSIS")
        print(f"{'='*80}\n")
        
        results = {}
        
        # Analyze SLAM info messages
        if 'slam_info' in self.sensor_data:
            slam_info = self.sensor_data['slam_info']
            results['slam_updates'] = len(slam_info)
            
            if len(slam_info) > 0:
                duration = slam_info[-1]['timestamp'] - slam_info[0]['timestamp']
                results['slam_update_rate'] = len(slam_info) / duration
                print(f"SLAM Updates: {results['slam_updates']}")
                print(f"SLAM Update Rate: {results['slam_update_rate']:.2f} Hz")
        
        # Analyze map updates
        if 'occupancy_map' in self.sensor_data:
            map_updates = len(self.sensor_data['occupancy_map'])
            results['map_updates'] = map_updates
            print(f"2D Map Updates: {map_updates}")
        
        if 'point_cloud' in self.sensor_data:
            cloud_updates = len(self.sensor_data['point_cloud'])
            results['point_cloud_updates'] = cloud_updates
            print(f"3D Point Cloud Updates: {cloud_updates}")
        
        # Analyze pose graph
        if 'pose_graph' in self.sensor_data:
            graph_updates = len(self.sensor_data['pose_graph'])
            results['pose_graph_updates'] = graph_updates
            print(f"Pose Graph Updates: {graph_updates}")
        
        # Analyze localization
        if 'slam_pose' in self.sensor_data:
            loc_updates = len(self.sensor_data['slam_pose'])
            results['localization_updates'] = loc_updates
            
            if len(self.sensor_data['slam_pose']) > 0:
                duration = (self.sensor_data['slam_pose'][-1]['timestamp'] - 
                           self.sensor_data['slam_pose'][0]['timestamp'])
                results['localization_rate'] = loc_updates / duration
                print(f"Localization Updates: {loc_updates}")
                print(f"Localization Rate: {results['localization_rate']:.2f} Hz")
        
        self.results['metrics']['slam'] = results
        return results
    
    def calculate_drift(self):
        """Calculate drift between odometry and SLAM"""
        print(f"\n{'='*80}")
        print("DRIFT ANALYSIS")
        print(f"{'='*80}\n")
        
        if 'odometry' not in self.sensor_data or 'slam_pose' not in self.sensor_data:
            print("Insufficient data for drift analysis")
            return None
        
        odom_data = self.sensor_data['odometry']
        slam_data = self.sensor_data['slam_pose']
        
        if len(odom_data) < 2 or len(slam_data) < 2:
            print("Insufficient data points")
            return None
        
        # Get final positions
        odom_final = odom_data[-1]['data'].pose.pose.position
        slam_final = slam_data[-1]['data'].pose.pose.position
        
        # Calculate drift
        drift_x = odom_final.x - slam_final.x
        drift_y = odom_final.y - slam_final.y
        drift_z = odom_final.z - slam_final.z
        
        drift_2d = np.sqrt(drift_x**2 + drift_y**2)
        drift_3d = np.sqrt(drift_x**2 + drift_y**2 + drift_z**2)
        
        # Calculate trajectory length for drift percentage
        odom_positions = np.array([[msg['data'].pose.pose.position.x,
                                   msg['data'].pose.pose.position.y,
                                   msg['data'].pose.pose.position.z] 
                                  for msg in odom_data])
        
        distances = np.linalg.norm(np.diff(odom_positions, axis=0), axis=1)
        total_distance = np.sum(distances)
        
        drift_percentage = (drift_2d / total_distance * 100) if total_distance > 0 else 0
        
        results = {
            'drift_2d': float(drift_2d),
            'drift_3d': float(drift_3d),
            'drift_x': float(drift_x),
            'drift_y': float(drift_y),
            'drift_z': float(drift_z),
            'total_distance': float(total_distance),
            'drift_percentage': float(drift_percentage)
        }
        
        print(f"2D Drift: {drift_2d:.3f} m")
        print(f"3D Drift: {drift_3d:.3f} m")
        print(f"Drift Components: X={drift_x:.3f}, Y={drift_y:.3f}, Z={drift_z:.3f} m")
        print(f"Total Distance: {total_distance:.2f} m")
        print(f"Drift Percentage: {drift_percentage:.2f}%")
        
        self.results['metrics']['drift'] = results
        return results
    
    def generate_plots(self):
        """Generate research-grade visualization plots"""
        print(f"\n{'='*80}")
        print("GENERATING VISUALIZATIONS")
        print(f"{'='*80}\n")
        
        plots_dir = self.output_dir / 'plots'
        plots_dir.mkdir(exist_ok=True)
        
        # 1. Sensor frequency timeline
        self._plot_sensor_frequencies(plots_dir)
        
        # 2. Trajectory comparison
        self._plot_trajectories(plots_dir)
        
        # 3. IMU data visualization
        self._plot_imu_data(plots_dir)
        
        # 4. SLAM metrics over time
        self._plot_slam_metrics(plots_dir)
        
        # 5. Drift over distance (Level 2 validation)
        self._plot_drift_over_distance(plots_dir)
        
        # 6. Loop closure visualization
        self._plot_loop_closures(plots_dir)
        
        # 7. Feature density comparison
        self._plot_feature_density(plots_dir)
        
        print(f"\nPlots saved to: {plots_dir}")
    
    def _plot_sensor_frequencies(self, output_dir):
        """Plot sensor message frequencies over time"""
        fig, axes = plt.subplots(3, 1, figsize=(14, 10))
        fig.suptitle(f'Sensor Message Frequencies - {self.bag_path.name}', 
                     fontsize=14, fontweight='bold')
        
        sensor_groups = {
            'Primary Sensors': ['lidar', 'imu', 'odometry'],
            'Camera Sensors': ['rgb_camera', 'depth_camera'],
            'SLAM Outputs': ['slam_pose', 'occupancy_map', 'point_cloud']
        }
        
        for idx, (group_name, sensors) in enumerate(sensor_groups.items()):
            ax = axes[idx]
            
            for sensor_type in sensors:
                if sensor_type in self.sensor_data and len(self.sensor_data[sensor_type]) > 1:
                    timestamps = np.array([msg['timestamp'] for msg in self.sensor_data[sensor_type]])
                    timestamps = timestamps - timestamps[0]  # Relative time
                    
                    # Calculate rolling frequency
                    window = 1.0  # 1 second window
                    times = []
                    freqs = []
                    
                    for i in range(len(timestamps)):
                        t = timestamps[i]
                        count = np.sum((timestamps >= t - window) & (timestamps <= t))
                        times.append(t)
                        freqs.append(count / window)
                    
                    ax.plot(times, freqs, label=sensor_type, linewidth=1.5, alpha=0.7)
            
            ax.set_ylabel('Frequency (Hz)', fontsize=10)
            ax.set_title(group_name, fontsize=11, fontweight='bold')
            ax.legend(loc='best', fontsize=9)
            ax.grid(True, alpha=0.3)
        
        axes[-1].set_xlabel('Time (seconds)', fontsize=10)
        plt.tight_layout()
        
        plot_file = output_dir / f'{self.bag_path.name}_frequencies.png'
        plt.savefig(plot_file, dpi=150, bbox_inches='tight')
        print(f"  Saved: {plot_file.name}")
        plt.close()
    
    def _plot_trajectories(self, output_dir):
        """Plot odometry and SLAM trajectories"""
        if 'odometry' not in self.sensor_data and 'slam_pose' not in self.sensor_data:
            return
        
        fig = plt.figure(figsize=(14, 6))
        gs = gridspec.GridSpec(1, 2, figure=fig)
        
        # 2D trajectory
        ax1 = fig.add_subplot(gs[0, 0])
        
        if 'odometry' in self.sensor_data:
            odom_pos = np.array([[msg['data'].pose.pose.position.x,
                                 msg['data'].pose.pose.position.y]
                                for msg in self.sensor_data['odometry']])
            ax1.plot(odom_pos[:, 0], odom_pos[:, 1], 'b-', 
                    label='Wheel Odometry', linewidth=2, alpha=0.7)
            ax1.plot(odom_pos[0, 0], odom_pos[0, 1], 'go', 
                    markersize=10, label='Start')
            ax1.plot(odom_pos[-1, 0], odom_pos[-1, 1], 'ro', 
                    markersize=10, label='End')
        
        if 'slam_pose' in self.sensor_data:
            slam_pos = np.array([[msg['data'].pose.pose.position.x,
                                 msg['data'].pose.pose.position.y]
                                for msg in self.sensor_data['slam_pose']])
            ax1.plot(slam_pos[:, 0], slam_pos[:, 1], 'r--', 
                    label='SLAM Localization', linewidth=2, alpha=0.7)
        
        ax1.set_xlabel('X (meters)', fontsize=11)
        ax1.set_ylabel('Y (meters)', fontsize=11)
        ax1.set_title('2D Trajectory Comparison', fontsize=12, fontweight='bold')
        ax1.legend(fontsize=10)
        ax1.grid(True, alpha=0.3)
        ax1.axis('equal')
        
        # Height profile
        ax2 = fig.add_subplot(gs[0, 1])
        
        if 'odometry' in self.sensor_data:
            odom_data = self.sensor_data['odometry']
            odom_times = np.array([msg['timestamp'] for msg in odom_data])
            odom_times = odom_times - odom_times[0]
            odom_z = np.array([msg['data'].pose.pose.position.z for msg in odom_data])
            ax2.plot(odom_times, odom_z, 'b-', label='Odometry Z', linewidth=2, alpha=0.7)
        
        if 'slam_pose' in self.sensor_data:
            slam_data = self.sensor_data['slam_pose']
            slam_times = np.array([msg['timestamp'] for msg in slam_data])
            slam_times = slam_times - slam_times[0]
            slam_z = np.array([msg['data'].pose.pose.position.z for msg in slam_data])
            ax2.plot(slam_times, slam_z, 'r--', label='SLAM Z', linewidth=2, alpha=0.7)
        
        ax2.set_xlabel('Time (seconds)', fontsize=11)
        ax2.set_ylabel('Z Height (meters)', fontsize=11)
        ax2.set_title('Height Profile Over Time', fontsize=12, fontweight='bold')
        ax2.legend(fontsize=10)
        ax2.grid(True, alpha=0.3)
        
        plt.tight_layout()
        
        plot_file = output_dir / f'{self.bag_path.name}_trajectories.png'
        plt.savefig(plot_file, dpi=150, bbox_inches='tight')
        print(f"  Saved: {plot_file.name}")
        plt.close()
    
    def _plot_imu_data(self, output_dir):
        """Plot IMU data"""
        if 'imu' not in self.sensor_data:
            return
        
        imu_data = self.sensor_data['imu']
        timestamps = np.array([msg['timestamp'] for msg in imu_data])
        timestamps = timestamps - timestamps[0]
        
        accel = np.array([[msg['data'].linear_acceleration.x,
                          msg['data'].linear_acceleration.y,
                          msg['data'].linear_acceleration.z]
                         for msg in imu_data])
        
        gyro = np.array([[msg['data'].angular_velocity.x,
                         msg['data'].angular_velocity.y,
                         msg['data'].angular_velocity.z]
                        for msg in imu_data])
        
        fig, axes = plt.subplots(2, 1, figsize=(14, 8))
        fig.suptitle(f'IMU Data - {self.bag_path.name}', fontsize=14, fontweight='bold')
        
        # Acceleration
        axes[0].plot(timestamps, accel[:, 0], 'r-', label='X', linewidth=1, alpha=0.7)
        axes[0].plot(timestamps, accel[:, 1], 'g-', label='Y', linewidth=1, alpha=0.7)
        axes[0].plot(timestamps, accel[:, 2], 'b-', label='Z', linewidth=1, alpha=0.7)
        axes[0].set_ylabel('Acceleration (m/s²)', fontsize=11)
        axes[0].set_title('Linear Acceleration', fontsize=12, fontweight='bold')
        axes[0].legend(fontsize=10)
        axes[0].grid(True, alpha=0.3)
        
        # Angular velocity
        axes[1].plot(timestamps, gyro[:, 0], 'r-', label='X', linewidth=1, alpha=0.7)
        axes[1].plot(timestamps, gyro[:, 1], 'g-', label='Y', linewidth=1, alpha=0.7)
        axes[1].plot(timestamps, gyro[:, 2], 'b-', label='Z', linewidth=1, alpha=0.7)
        axes[1].set_xlabel('Time (seconds)', fontsize=11)
        axes[1].set_ylabel('Angular Velocity (rad/s)', fontsize=11)
        axes[1].set_title('Angular Velocity', fontsize=12, fontweight='bold')
        axes[1].legend(fontsize=10)
        axes[1].grid(True, alpha=0.3)
        
        plt.tight_layout()
        
        plot_file = output_dir / f'{self.bag_path.name}_imu.png'
        plt.savefig(plot_file, dpi=150, bbox_inches='tight')
        print(f"  Saved: {plot_file.name}")
        plt.close()
    
    def _plot_slam_metrics(self, output_dir):
        """Plot SLAM performance metrics"""
        if 'slam_info' not in self.sensor_data:
            return
        
        # This would require parsing the slam_info messages
        # Placeholder for now
        print(f"  SLAM metrics plot: Not implemented (requires slam_info parsing)")
    def _plot_drift_over_distance(self, output_dir):
        """Plot localization error accumulation over distance traveled"""
        print(f"  Generating drift over distance plot...")
        
        if 'odometry' not in self.sensor_data or 'slam_pose' not in self.sensor_data:
            print(f"    Skipped: Insufficient data (need both odometry and SLAM pose)")
            return
        
        odom_data = self.sensor_data['odometry']
        slam_data = self.sensor_data['slam_pose']
        
        if len(odom_data) < 2 or len(slam_data) < 2:
            print(f"    Skipped: Not enough data points")
            return
        
        # Extract odometry trajectory
        odom_positions = np.array([[msg['data'].pose.pose.position.x,
                                   msg['data'].pose.pose.position.y,
                                   msg['data'].pose.pose.position.z] 
                                  for msg in odom_data])
        odom_times = np.array([msg['timestamp'] for msg in odom_data])
        
        # Extract SLAM trajectory
        slam_positions = np.array([[msg['data'].pose.pose.position.x,
                                   msg['data'].pose.pose.position.y,
                                   msg['data'].pose.pose.position.z] 
                                  for msg in slam_data])
        slam_times = np.array([msg['timestamp'] for msg in slam_data])
        
        # Calculate cumulative distance for odometry
        odom_distances = np.zeros(len(odom_positions))
        for i in range(1, len(odom_positions)):
            segment_dist = np.linalg.norm(odom_positions[i] - odom_positions[i-1])
            odom_distances[i] = odom_distances[i-1] + segment_dist
        
        # Interpolate SLAM positions to match odometry timestamps
        slam_interp_x = np.interp(odom_times, slam_times, slam_positions[:, 0])
        slam_interp_y = np.interp(odom_times, slam_times, slam_positions[:, 1])
        slam_interp_z = np.interp(odom_times, slam_times, slam_positions[:, 2])
        
        # Calculate drift at each point
        drift_2d = np.sqrt((odom_positions[:, 0] - slam_interp_x)**2 + 
                          (odom_positions[:, 1] - slam_interp_y)**2)
        drift_3d = np.sqrt((odom_positions[:, 0] - slam_interp_x)**2 + 
                          (odom_positions[:, 1] - slam_interp_y)**2 +
                          (odom_positions[:, 2] - slam_interp_z)**2)
        
        # Convert to centimeters
        drift_2d_cm = drift_2d * 100
        drift_3d_cm = drift_3d * 100
        
        # Create plot
        fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(14, 10))
        fig.suptitle(f'Localization Error Over Distance - {self.bag_path.name}', 
                     fontsize=14, fontweight='bold')
        
        # Plot 1: 2D Drift
        ax1.plot(odom_distances, drift_2d_cm, 'r-', linewidth=2, label='Odometry Drift (2D)')
        ax1.axhline(y=15, color='orange', linestyle='--', linewidth=2, 
                   label='Level 2 Target (<15cm/100m)')
        ax1.fill_between(odom_distances, 0, 15, alpha=0.2, color='green', 
                        label='Acceptable Range')
        ax1.set_ylabel('2D Position Error (cm)', fontsize=11)
        ax1.set_title('2D Localization Drift', fontsize=12, fontweight='bold')
        ax1.legend(fontsize=10, loc='upper left')
        ax1.grid(True, alpha=0.3)
        
        # Add statistics annotation
        max_drift = np.max(drift_2d_cm)
        mean_drift = np.mean(drift_2d_cm)
        final_drift = drift_2d_cm[-1]
        total_dist = odom_distances[-1]
        
        stats_text = f'Max: {max_drift:.1f} cm\nMean: {mean_drift:.1f} cm\n'
        stats_text += f'Final: {final_drift:.1f} cm\nDistance: {total_dist:.1f} m'
        ax1.text(0.98, 0.98, stats_text, transform=ax1.transAxes,
                fontsize=10, verticalalignment='top', horizontalalignment='right',
                bbox=dict(boxstyle='round', facecolor='wheat', alpha=0.8))
        
        # Plot 2: 3D Drift
        ax2.plot(odom_distances, drift_3d_cm, 'b-', linewidth=2, label='Odometry Drift (3D)')
        ax2.axhline(y=15, color='orange', linestyle='--', linewidth=2, 
                   label='Level 2 Target (<15cm/100m)')
        ax2.fill_between(odom_distances, 0, 15, alpha=0.2, color='green',
                        label='Acceptable Range')
        ax2.set_xlabel('Distance Traveled (meters)', fontsize=11)
        ax2.set_ylabel('3D Position Error (cm)', fontsize=11)
        ax2.set_title('3D Localization Drift', fontsize=12, fontweight='bold')
        ax2.legend(fontsize=10, loc='upper left')
        ax2.grid(True, alpha=0.3)
        
        # Add drift percentage
        drift_pct = (final_drift / (total_dist * 100)) * 100 if total_dist > 0 else 0
        stats_text2 = f'Drift Rate: {drift_pct:.2f}%\n'
        stats_text2 += f'Per 50m: {(final_drift/total_dist)*50:.1f} cm' if total_dist > 0 else 'N/A'
        ax2.text(0.98, 0.98, stats_text2, transform=ax2.transAxes,
                fontsize=10, verticalalignment='top', horizontalalignment='right',
                bbox=dict(boxstyle='round', facecolor='lightblue', alpha=0.8))
        
        plt.tight_layout()
        
        plot_file = output_dir / f'{self.bag_path.name}_drift_over_distance.png'
        plt.savefig(plot_file, dpi=150, bbox_inches='tight')
        print(f"  Saved: {plot_file.name}")
        plt.close()
    
    def _plot_loop_closures(self, output_dir):
        """Visualize loop closure events on trajectory"""
        print(f"  Generating loop closure visualization...")
        
        if 'slam_pose' not in self.sensor_data:
            print(f"    Skipped: No SLAM pose data available")
            return
        
        # Extract SLAM trajectory
        slam_positions = np.array([[msg['data'].pose.pose.position.x,
                                   msg['data'].pose.pose.position.y] 
                                  for msg in self.sensor_data['slam_pose']])
        slam_times = np.array([msg['timestamp'] for msg in self.sensor_data['slam_pose']])
        
        # Try to extract loop closure events from slam_info
        loop_closure_times = []
        if 'slam_info' in self.sensor_data and len(self.sensor_data['slam_info']) > 0:
            try:
                for msg_data in self.sensor_data['slam_info']:
                    info_msg = msg_data['data']
                    # Check if this message indicates a loop closure
                    # This is message-type dependent - may need adjustment
                    if hasattr(info_msg, 'loop_closure_id') or hasattr(info_msg, 'loop_closures'):
                        loop_closure_times.append(msg_data['timestamp'])
            except Exception as e:
                print(f"    Note: Could not parse loop closures from slam_info: {e}")
        
        # Create visualization
        fig, ax = plt.subplots(figsize=(12, 10))
        
        # Plot trajectory
        ax.plot(slam_positions[:, 0], slam_positions[:, 1], 'b-', 
               linewidth=2, alpha=0.6, label='SLAM Trajectory')
        
        # Mark start and end
        ax.plot(slam_positions[0, 0], slam_positions[0, 1], 'go', 
               markersize=15, label='Start', zorder=5)
        ax.plot(slam_positions[-1, 0], slam_positions[-1, 1], 'ro', 
               markersize=15, label='End', zorder=5)
        
        # Mark loop closure locations (if we found any)
        if loop_closure_times:
            # Find positions corresponding to loop closure times
            for lc_time in loop_closure_times:
                # Find closest SLAM pose
                idx = np.argmin(np.abs(slam_times - lc_time))
                ax.plot(slam_positions[idx, 0], slam_positions[idx, 1], 'r*', 
                       markersize=20, markeredgecolor='black', markeredgewidth=1.5,
                       zorder=10)
            
            # Add legend entry for loop closures
            ax.plot([], [], 'r*', markersize=15, markeredgecolor='black', 
                   markeredgewidth=1.5, label=f'Loop Closures ({len(loop_closure_times)})')
        
        # Add trajectory direction arrows
        arrow_interval = max(1, len(slam_positions) // 10)
        for i in range(0, len(slam_positions) - arrow_interval, arrow_interval):
            dx = slam_positions[i + arrow_interval, 0] - slam_positions[i, 0]
            dy = slam_positions[i + arrow_interval, 1] - slam_positions[i, 1]
            ax.arrow(slam_positions[i, 0], slam_positions[i, 1], dx*0.3, dy*0.3,
                    head_width=0.3, head_length=0.2, fc='gray', ec='gray', 
                    alpha=0.5, zorder=3)
        
        ax.set_xlabel('X (meters)', fontsize=12)
        ax.set_ylabel('Y (meters)', fontsize=12)
        ax.set_title(f'Loop Closure Visualization - {self.bag_path.name}', 
                    fontsize=14, fontweight='bold')
        ax.legend(fontsize=11, loc='best')
        ax.grid(True, alpha=0.3)
        ax.axis('equal')
        
        # Add info box
        total_dist = np.sum(np.linalg.norm(np.diff(slam_positions, axis=0), axis=1))
        info_text = f'Total Distance: {total_dist:.1f} m\n'
        info_text += f'Loop Closures: {len(loop_closure_times)}\n'
        info_text += f'Trajectory Points: {len(slam_positions)}'
        ax.text(0.02, 0.98, info_text, transform=ax.transAxes,
               fontsize=10, verticalalignment='top',
               bbox=dict(boxstyle='round', facecolor='lightyellow', alpha=0.8))
        
        plt.tight_layout()
        
        plot_file = output_dir / f'{self.bag_path.name}_loop_closures.png'
        plt.savefig(plot_file, dpi=150, bbox_inches='tight')
        print(f"  Saved: {plot_file.name}")
        plt.close()
    
    def _plot_feature_density(self, output_dir):
        """Compare visual feature density across conditions"""
        print(f"  Generating feature density comparison...")
        
        # This plot is most useful when comparing multiple sessions
        # For a single session, we'll show camera frame statistics
        
        if 'rgb_camera' not in self.sensor_data and 'depth_camera' not in self.sensor_data:
            print(f"    Skipped: No camera data available")
            return
        
        fig, axes = plt.subplots(2, 2, figsize=(14, 10))
        fig.suptitle(f'Visual Sensor Performance - {self.bag_path.name}', 
                     fontsize=14, fontweight='bold')
        
        # Plot 1: Camera message rates over time
        ax1 = axes[0, 0]
        window = 10.0  # 10 second window
        
        if 'rgb_camera' in self.sensor_data:
            rgb_times = np.array([msg['timestamp'] for msg in self.sensor_data['rgb_camera']])
            rgb_times = rgb_times - rgb_times[0]
            
            # Calculate rolling rate
            rates = []
            times = []
            for i in range(len(rgb_times)):
                t = rgb_times[i]
                count = np.sum((rgb_times >= t - window) & (rgb_times <= t))
                rates.append(count / window)
                times.append(t)
            
            ax1.plot(times, rates, 'r-', linewidth=2, label='RGB Camera', alpha=0.7)
        
        if 'depth_camera' in self.sensor_data:
            depth_times = np.array([msg['timestamp'] for msg in self.sensor_data['depth_camera']])
            depth_times = depth_times - depth_times[0]
            
            # Calculate rolling rate
            rates = []
            times = []
            for i in range(len(depth_times)):
                t = depth_times[i]
                count = np.sum((depth_times >= t - window) & (depth_times <= t))
                rates.append(count / window)
                times.append(t)
            
            ax1.plot(times, rates, 'b-', linewidth=2, label='Depth Camera', alpha=0.7)
        
        ax1.set_xlabel('Time (seconds)', fontsize=10)
        ax1.set_ylabel('Frame Rate (Hz)', fontsize=10)
        ax1.set_title('Camera Frame Rates Over Time', fontsize=11, fontweight='bold')
        ax1.legend(fontsize=9)
        ax1.grid(True, alpha=0.3)
        
        # Plot 2: Message count comparison
        ax2 = axes[0, 1]
        sensor_counts = {}
        if 'rgb_camera' in self.sensor_data:
            sensor_counts['RGB'] = len(self.sensor_data['rgb_camera'])
        if 'depth_camera' in self.sensor_data:
            sensor_counts['Depth'] = len(self.sensor_data['depth_camera'])
        if 'lidar' in self.sensor_data:
            sensor_counts['LiDAR'] = len(self.sensor_data['lidar'])
        
        if sensor_counts:
            bars = ax2.bar(sensor_counts.keys(), sensor_counts.values(), 
                          color=['red', 'blue', 'green'][:len(sensor_counts)])
            ax2.set_ylabel('Message Count', fontsize=10)
            ax2.set_title('Sensor Message Counts', fontsize=11, fontweight='bold')
            ax2.grid(True, alpha=0.3, axis='y')
            
            # Add value labels on bars
            for bar in bars:
                height = bar.get_height()
                ax2.text(bar.get_x() + bar.get_width()/2., height,
                        f'{int(height):,}',
                        ha='center', va='bottom', fontsize=9)
        
        # Plot 3: Average frame rates
        ax3 = axes[1, 0]
        sensor_rates = {}
        if 'rgb_camera' in self.sensor_data and len(self.sensor_data['rgb_camera']) > 1:
            rgb_times = np.array([msg['timestamp'] for msg in self.sensor_data['rgb_camera']])
            duration = rgb_times[-1] - rgb_times[0]
            sensor_rates['RGB'] = len(rgb_times) / duration
        
        if 'depth_camera' in self.sensor_data and len(self.sensor_data['depth_camera']) > 1:
            depth_times = np.array([msg['timestamp'] for msg in self.sensor_data['depth_camera']])
            duration = depth_times[-1] - depth_times[0]
            sensor_rates['Depth'] = len(depth_times) / duration
        
        if 'lidar' in self.sensor_data and len(self.sensor_data['lidar']) > 1:
            lidar_times = np.array([msg['timestamp'] for msg in self.sensor_data['lidar']])
            duration = lidar_times[-1] - lidar_times[0]
            sensor_rates['LiDAR'] = len(lidar_times) / duration
        
        if sensor_rates:
            bars = ax3.bar(sensor_rates.keys(), sensor_rates.values(),
                          color=['red', 'blue', 'green'][:len(sensor_rates)])
            ax3.set_ylabel('Average Rate (Hz)', fontsize=10)
            ax3.set_title('Average Sensor Rates', fontsize=11, fontweight='bold')
            ax3.grid(True, alpha=0.3, axis='y')
            
            # Add value labels
            for bar in bars:
                height = bar.get_height()
                ax3.text(bar.get_x() + bar.get_width()/2., height,
                        f'{height:.1f} Hz',
                        ha='center', va='bottom', fontsize=9)
        
        # Plot 4: Session statistics summary
        ax4 = axes[1, 1]
        ax4.axis('off')
        
        # Create summary text
        summary_lines = [
            f"Session: {self.bag_path.name}",
            "",
            "Visual Sensor Summary:",
            "─" * 40
        ]
        
        if 'rgb_camera' in self.sensor_data:
            count = len(self.sensor_data['rgb_camera'])
            rate = sensor_rates.get('RGB', 0)
            summary_lines.append(f"RGB Camera:")
            summary_lines.append(f"  • Messages: {count:,}")
            summary_lines.append(f"  • Rate: {rate:.2f} Hz")
            summary_lines.append("")
        
        if 'depth_camera' in self.sensor_data:
            count = len(self.sensor_data['depth_camera'])
            rate = sensor_rates.get('Depth', 0)
            summary_lines.append(f"Depth Camera:")
            summary_lines.append(f"  • Messages: {count:,}")
            summary_lines.append(f"  • Rate: {rate:.2f} Hz")
            summary_lines.append("")
        
        if 'lidar' in self.sensor_data:
            count = len(self.sensor_data['lidar'])
            rate = sensor_rates.get('LiDAR', 0)
            summary_lines.append(f"LiDAR:")
            summary_lines.append(f"  • Messages: {count:,}")
            summary_lines.append(f"  • Rate: {rate:.2f} Hz")
        
        summary_text = '\n'.join(summary_lines)
        ax4.text(0.1, 0.9, summary_text, transform=ax4.transAxes,
                fontsize=10, verticalalignment='top', family='monospace',
                bbox=dict(boxstyle='round', facecolor='lightgray', alpha=0.8))
        
        plt.tight_layout()
        
        plot_file = output_dir / f'{self.bag_path.name}_feature_density.png'
        plt.savefig(plot_file, dpi=150, bbox_inches='tight')
        print(f"  Saved: {plot_file.name}")
        plt.close()
    
    def save_results(self):
        """Save analysis results to JSON"""
        results_file = self.output_dir / f'{self.bag_path.name}_analysis_results.json'
        
        with open(results_file, 'w') as f:
            json.dump(self.results, f, indent=2)
        
        print(f"\nResults saved to: {results_file}")
        return results_file
    
    def generate_report(self):
        """Generate comprehensive analysis report"""
        report_file = self.output_dir / f'{self.bag_path.name}_analysis_report.txt'
        
        with open(report_file, 'w') as f:
            f.write("="*80 + "\n")
            f.write("SLAM DATA ANALYSIS REPORT\n")
            f.write("="*80 + "\n\n")
            f.write(f"Session: {self.bag_path.name}\n")
            f.write(f"Analysis Date: {datetime.now().strftime('%Y-%m-%d %H:%M:%S')}\n")
            f.write(f"Analyzer: SLAM Analyzer v1.0\n")
            f.write("\n" + "="*80 + "\n\n")
            
            # Write all metrics
            f.write(json.dumps(self.results['metrics'], indent=2))
        
        print(f"Report saved to: {report_file}")
        return report_file


def main():
    parser = argparse.ArgumentParser(
        description='SLAM Data Analyzer - Research-Grade Analysis Tool',
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="""
Examples:
  # Full analysis with all visualizations
  python comprehensive_slam_analyzer.py ~/slam_ws/data/session1_welllit/welllit_20251201_025554/
  
  # Specify output directory
  python comprehensive_slam_analyzer.py ~/slam_ws/data/session1_welllit/welllit_20251201_025554/ --output ./results
  
  # Quick analysis without plots
  python comprehensive_slam_analyzer.py ~/slam_ws/data/session1_welllit/welllit_20251201_025554/ --no-plots
        """
    )
    
    parser.add_argument('bag_path', type=str, help='Path to ROS2 bag directory')
    parser.add_argument('--output', type=str, help='Output directory for results')
    parser.add_argument('--no-plots', action='store_true', help='Skip plot generation')
    
    args = parser.parse_args()
    
    # Create analyzer
    analyzer = SLAMAnalyzer(args.bag_path, args.output)
    
    print("\n" + "="*80)
    print("SLAM DATA ANALYZER")
    print("="*80)
    print(f"Bag Path: {args.bag_path}")
    print(f"Output Directory: {analyzer.output_dir}")
    print("="*80 + "\n")
    
    # Extract data
    analyzer.extract_all_data()
    
    # Run analyses
    analyzer.analyze_sensor_frequencies()
    analyzer.analyze_odometry_quality()
    analyzer.analyze_imu_data()
    analyzer.analyze_slam_performance()
    analyzer.calculate_drift()
    
    # Generate plots
    if not args.no_plots:
        analyzer.generate_plots()
    else:
        print("\nSkipping plot generation (--no-plots flag set)")
    
    # Save results
    analyzer.save_results()
    analyzer.generate_report()
    
    print("\n" + "="*80)
    print("ANALYSIS COMPLETE")
    print("="*80)
    print(f"\nResults saved to: {analyzer.output_dir}")
    print(f"  - JSON results: {analyzer.bag_path.name}_analysis_results.json")
    print(f"  - Text report: {analyzer.bag_path.name}_analysis_report.txt")
    if not args.no_plots:
        print(f"  - Plots: plots/ directory")
    print("\n")


if __name__ == '__main__':
    main()
