#!/usr/bin/env bash
# Print MAVROS local position (python3).
set -eo pipefail

WS="${MAVROS_MONITOR_WS:-$HOME/mavros_monitor_ws}"
TOPIC="${1:-/mavros/local_position/pose}"

# shellcheck disable=SC1091
source /opt/ros/humble/setup.bash
if [[ -f "$WS/install/setup.bash" ]]; then
  # shellcheck source=/dev/null
  source "$WS/install/setup.bash"
fi

echo "ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-<not set, default 0>}"
echo "Topic: $TOPIC"
echo ""

if command -v local_position_echo >/dev/null 2>&1; then
  exec local_position_echo --topic "$TOPIC" "${@:2}"
fi

exec python3 "$WS/src/mavros_monitor/mavros_monitor/local_position_echo.py" --topic "$TOPIC" "${@:2}"
