#!/usr/bin/env bash
set -eo pipefail

WS="${MAVROS_MONITOR_WS:-$HOME/mavros_monitor_ws}"
TOPIC="${1:-/mavros/local_position/pose}"
EXTRA=("${@:2}")

# shellcheck disable=SC1091
source /opt/ros/humble/setup.bash
if [[ -f "$WS/install/setup.bash" ]]; then
  # shellcheck source=/dev/null
  source "$WS/install/setup.bash"
fi

if command -v local_position_ned_echo >/dev/null 2>&1; then
  exec local_position_ned_echo --topic "$TOPIC" "${EXTRA[@]}"
fi

exec python3 "$WS/src/mavros_monitor/mavros_monitor/local_position_ned_echo.py" \
  --topic "$TOPIC" "${EXTRA[@]}"
