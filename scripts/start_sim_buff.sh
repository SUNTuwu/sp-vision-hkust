#!/usr/bin/env bash
# SP auto_buff simulation frontend
set -eo pipefail
ROOT="$(cd -- "$(dirname -- "$(readlink -f -- "${BASH_SOURCE[0]}")")/.." && pwd)"
export SP_PROFILE="${SP_PROFILE:-sentry_buff.yaml}"
source "${ROS_SETUP:-/opt/ros/jazzy/setup.bash}"
source "${SP_SIM_SETUP:?Set SP_SIM_SETUP to the configured simulator local setup}"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-174}" ROS_LOCALHOST_ONLY=1 OPENBLAS_NUM_THREADS=1
[[ -x "$ROOT/build/sentry_sim" ]] || { echo 'Build sp_vision sentry_sim first' >&2; exit 1; }
cd "$ROOT"
STATE_DIR="${SP_STATE_DIR:-${XDG_STATE_HOME:-$HOME/.local/state}/sp_vision/domain-${ROS_DOMAIN_ID}}"
mkdir -p "$STATE_DIR"
SIM_CONFIG="$STATE_DIR/sentry_sim.yaml"
python3 scripts/prepare_sim_config.py "$SIM_CONFIG"
exec ros2 launch scripts/sim_buff.launch.py config:="$SIM_CONFIG" "$@"
