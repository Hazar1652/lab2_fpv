#!/bin/bash
source "$(dirname "$0")/setup_env.sh"
until timeout 10 ros2 service call /ap/v1/prearm_check std_srvs/srv/Trigger 2>/dev/null | grep -q "success=True"; do
    echo "Waiting for the vehicle to become armable..."
    sleep 5
done
mkdir -p "$WS_DIR/logs"
LOG="$WS_DIR/logs/flight_test_$(date +%Y%m%d_%H%M%S).log"
ros2 run fpv_lab2 flight_test 2>&1 | tee "$LOG"