#!/bin/bash
# Launch script for GoPiGo3 ROS2 node with proper sudo environment

# Source ROS2 environment
source /home/ubuntu/slam_ws/install/setup.bash

# Run the node with sudo, preserving the environment
sudo -E env "PATH=$PATH" "PYTHONPATH=$PYTHONPATH" "LD_LIBRARY_PATH=$LD_LIBRARY_PATH" "ROS_DISTRO=$ROS_DISTRO" ros2 run ros2_gopigo3_node gopigo3_node
