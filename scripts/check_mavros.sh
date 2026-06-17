#!/usr/bin/env bash
# Quick diagnostics: ROS domain, mavros topics, heartbeat, local_position rate.
set -eo pipefail

# shellcheck disable=SC1091
source /opt/ros/humble/setup.bash

echo "=== ROS_DOMAIN_ID ==="
echo "${ROS_DOMAIN_ID:-<not set — using 0>}"

echo ""
echo "=== mavros topics (first 30) ==="
ros2 topic list 2>/dev/null | grep -E 'mavros|uav' | head -30 || echo "(no mavros topics — is mavros running? same ROS_DOMAIN_ID?)"

echo ""
echo "=== /mavros/state (once) ==="
timeout 3 ros2 topic echo /mavros/state --once 2>/dev/null || echo "timeout / no /mavros/state"

echo ""
echo "=== /mavros/local_position/pose rate (3 s) ==="
timeout 3 ros2 topic hz /mavros/local_position/pose 2>/dev/null || echo "no messages on /mavros/local_position/pose"

echo ""
echo "If state works but pose has no hz: FCU may not send LOCAL_POSITION_NED yet"
echo "(arm + takeoff in sim, or use port 14591: run_mavros_uav1.sh)"
