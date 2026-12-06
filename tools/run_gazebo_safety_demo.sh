#!/usr/bin/env bash
# Local, simulator-only ROS graph. Exit the launcher to stop the demo.
set -eo pipefail
cd "$(dirname "$0")/.."
root=$PWD
source /opt/ros/jazzy/setup.bash
source install/setup.bash

export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-188}"
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export GZ_PARTITION="hand_safety_demo_$ROS_DOMAIN_ID"
bridge="$(ros2 pkg prefix ros_gz_bridge)/lib/ros_gz_bridge/parameter_bridge"

case "${1:-}" in
  '') gz_args=() ;;
  --headless) gz_args=(-s) ;;
  *) echo 'Usage: bash tools/run_gazebo_safety_demo.sh [--headless]' >&2; exit 2 ;;
esac

children=()
cleanup() {
  if (( ${#children[@]} )); then
    kill -TERM "${children[@]}" 2>/dev/null || true
    wait "${children[@]}" 2>/dev/null || true
  fi
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

gz sim -r -v 2 "${gz_args[@]}" "$root/sim/safety_demo.sdf" &
children+=("$!")
"$bridge" --ros-args -p "config_file:=$root/sim/bridge.yaml" &
children+=("$!")
python3 -B -m tools.mock_safety_controller --ros-args \
  -p input_source:=hand_state -p gazebo:=true -p use_sim_time:=true &
children+=("$!")
wait -n "${children[@]}"
