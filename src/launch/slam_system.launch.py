#!/usr/bin/env python3

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
import os

def generate_launch_description():
    
    # Launch arguments
    use_sim_time = LaunchConfiguration('use_sim_time', default='false')
    
    return LaunchDescription([
        
        # Declare launch arguments
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        
        # 1. RPLiDAR A1 Node
        Node(
            package='sllidar_ros2',
            executable='sllidar_node',
            name='sllidar_node',
            parameters=[{
                'serial_port': '/dev/rplidar',
                'serial_baudrate': 256000,
                'frame_id': 'laser_frame',
                'angle_compensate': True,
                'scan_mode': 'Sensitivity'
            }],
            output='screen'
        ),

        # 2. RealSense D435i Camera
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource([
                PathJoinSubstitution([
                    FindPackageShare('realsense2_camera'),
                    'launch',
                    'rs_launch.py'
                ])
            ]),
            launch_arguments={
                'align_depth.enable': 'true',
                'enable_gyro': 'true',
                'enable_accel': 'true',
                'unite_imu_method': '1',
                'depth_module.profile': '640x480x30',
                'rgb_camera.profile': '640x480x30'
            }.items()
        ),
        
        # 3. VN-100 IMU
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource([
                PathJoinSubstitution([
                    FindPackageShare('vn100_driver'),
                    'launch',
                    'vn100.launch.py'
                ])
            ]),
            launch_arguments={
                'port': '/dev/vn100',
                'baudrate': '115200',
                'frame_id': 'imu_link',
                'rate': '40'
            }.items()
        ),
        
        # 4. GoPiGo3 Robot Node
        Node(
            package='ros2_gopigo3_node',
            executable='gopigo3_node',
            name='gopigo3_node',
            output='screen'
        ),
        
        # 5. Static TF transforms for sensor frames
        # Base_link to laser_frame
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='base_to_laser',
            arguments=['0', '0', '0.1', '0', '0', '0', 'base_link', 'laser_frame']
        ),
        
        # Base_link to camera_link
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='base_to_camera',
            arguments=['0.05', '0', '0.15', '0', '0', '0', 'base_link', 'camera_link']
        ),
        
        # Base_link to imu_link
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='base_to_imu',
            arguments=['0', '0', '0.05', '0', '0', '0', 'base_link', 'imu_link']
        ),
        
        # 6. RTAB-Map SLAM Node
        Node(
            package='rtabmap_slam',
            executable='rtabmap',
            name='rtabmap',
            output='screen',
            parameters=[{
                'frame_id': 'base_link',
                'use_sim_time': use_sim_time,
                'subscribe_depth': True,
                'subscribe_rgb': True,
                'subscribe_scan': True,
                'subscribe_odom_info': False,
                
                # RTAB-Map parameters
                'Rtabmap/DetectionRate': '1.0',
                'RGBD/NeighborLinkRefining': 'true',
                'RGBD/ProximityBySpace': 'true',
                'RGBD/ProximityMaxGraphDepth': '0',
                'RGBD/ProximityPathMaxNeighbors': '10',
                'RGBD/AngularUpdate': '0.01',
                'RGBD/LinearUpdate': '0.01',
                'Mem/NotLinkedNodesKept': 'false',
                'Mem/STMSize': '30',
                
                # Optimization
                'Optimizer/Strategy': '0',
                'Optimizer/Slam2D': 'true',
                
                # Visual odometry
                'Odom/Strategy': '0',  # 0=Frame-to-Map, 1=Frame-to-Frame
                'Odom/ResetCountdown': '1',
                'Vis/MinInliers': '15',
                'Vis/InlierDistance': '0.1',
            }],
            remappings=[
                ('rgb/image', '/camera/camera/color/image_raw'),
                ('rgb/camera_info', '/camera/camera/color/camera_info'),
                ('depth/image', '/camera/camera/depth/image_rect_raw'),
                ('scan', '/scan'),
                ('odom', '/odom'),
                ('imu', '/imu/data')
            ],
            arguments=['--delete_db_on_start']
        ),
        
        # 7. RTAB-Map Visualization
        Node(
            package='rtabmap_viz',
            executable='rtabmap_viz',
            name='rtabmap_viz',
            output='screen',
            parameters=[{
                'frame_id': 'base_link',
                'use_sim_time': use_sim_time,
                'subscribe_depth': True,
                'subscribe_rgb': True,
                'subscribe_scan': True,
                'subscribe_odom_info': False,
            }],
            remappings=[
                ('rgb/image', '/camera/camera/color/image_raw'),
                ('rgb/camera_info', '/camera/camera/color/camera_info'),
                ('depth/image', '/camera/camera/depth/image_rect_raw'),
                ('scan', '/scan'),
                ('odom', '/odom')
            ]
        ),
    ])
