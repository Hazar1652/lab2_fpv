#!/bin/bash
pkill -f "ros2 launch ardupilot_gz_bringup"
pkill -f "gz sim"
pkill -f arducopter
pkill -f micro_ros_agent
pkill -f parameter_bridge
pkill -f robot_state_publisher
sleep 2
pgrep -fa "gz sim|arducopter|micro_ros_agent" || echo "Simulation stopped"