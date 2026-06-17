#!/usr/bin/env bash
# MAVROS for a single drone (uav1) — less mavlink noise than port 14590 (all drones).
set -eo pipefail

export MAVROS_FCU_URL="${MAVROS_FCU_URL:-udp://:14591@127.0.0.1:14591}"
export MAVROS_TGT_SYSTEM="${MAVROS_TGT_SYSTEM:-1}"

exec "$(dirname "$0")/run_mavros_udp.sh"
