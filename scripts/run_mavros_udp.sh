#!/usr/bin/env bash
# Start MAVROS on UDP (default: listen on 14590 for agrolab sim).
# Note: do not use "set -u" — sourcing ROS setup.bash fails on unset AMENT_* vars.
set -eo pipefail

WS="${MAVROS_MONITOR_WS:-$HOME/mavros_monitor_ws}"
FCU_URL="${MAVROS_FCU_URL:-udp://:14590@}"
NS="${MAVROS_NAMESPACE:-mavros}"
TGT_SYSTEM="${MAVROS_TGT_SYSTEM:-1}"

# shellcheck disable=SC1091
source /opt/ros/humble/setup.bash
if [[ -f "$WS/install/setup.bash" ]]; then
  # shellcheck source=/dev/null
  source "$WS/install/setup.bash"
fi

echo "ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-<not set, default 0>}"
echo "MAVROS: fcu_url=$FCU_URL namespace=/$NS tgt_system=$TGT_SYSTEM"
echo "Wait for: CON: Got HEARTBEAT, connected"
echo "Then in another terminal: ~/mavros_monitor_ws/scripts/echo_local_position.sh"
echo ""

exec ros2 launch mavros apm.launch \
  "fcu_url:=$FCU_URL" \
  "namespace:=$NS" \
  "tgt_system:=$TGT_SYSTEM"
