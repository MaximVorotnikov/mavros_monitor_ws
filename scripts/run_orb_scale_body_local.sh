#!/usr/bin/env bash
set -eo pipefail

WS="${MAVROS_MONITOR_WS:-$HOME/mavros_monitor_ws}"

# shellcheck disable=SC1091
source /opt/ros/humble/setup.bash
if [[ -f "$WS/install/setup.bash" ]]; then
  # shellcheck source=/dev/null
  source "$WS/install/setup.bash"
fi

# Default: MAVROS on host (no namespace). Override: --altitude-topic /uav1/mavros/altitude
exec python3 "$WS/src/mavros_monitor/mavros_monitor/orb_scale_body_local.py" "$@"
