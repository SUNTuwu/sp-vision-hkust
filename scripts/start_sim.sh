#!/usr/bin/env bash
set -eo pipefail
ROOT="$(cd -- "$(dirname -- "$(readlink -f -- "${BASH_SOURCE[0]}")")/.." && pwd)"
SIM_DEV_ROOT="${SIM_DEV_ROOT:-$(dirname "$ROOT")}"; export SIM_DEV_ROOT
source "$SIM_DEV_ROOT/RM2027-sentry-ws/install/setup.bash"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-174}" ROS_LOCALHOST_ONLY=1 OPENBLAS_NUM_THREADS=1
[[ -x "$ROOT/build/sentry_sim" ]] || { echo 'Build TEST-RV sentry_sim first' >&2; exit 1; }
cd "$ROOT"
python3 scripts/prepare_sim_config.py build/sentry_sim.yaml
exec ros2 launch scripts/sim.launch.py "$@"
