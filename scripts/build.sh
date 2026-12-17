#!/bin/bash
set -e
source "$(dirname "$0")/setup_env.sh"
cd "$WS_DIR"
colcon build --symlink-install --packages-select fpv_lab2