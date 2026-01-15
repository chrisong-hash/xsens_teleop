#!/bin/bash
# Launch script for Xsens to GMR Bridge

# Source ROS2
source /opt/ros/humble/setup.bash

# Set ROS domain ID (must match Windows machine)
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0}

# Run the bridge node
python3 src/xsens_gmr_bridge/xsens_to_gmr_bridge.py \
    --ros-args \
    -p robot_type:=unitree_g1 \
    -p human_height:=1.6 \
    -p retarget_rate:=100.0 \
    -p use_viewer:=true \
    -p xsens_frame_prefix:=/xsens

