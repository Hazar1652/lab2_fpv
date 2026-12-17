#!/bin/bash
source "$(dirname "$0")/setup_env.sh"
mkdir -p "$WS_DIR/run"
cd "$WS_DIR/run"
ros2 launch ardupilot_gz_bringup iris_maze.launch.py rviz:=false