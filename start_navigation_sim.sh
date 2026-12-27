#!/usr/bin/env bash
set -eo pipefail

WORKSPACE="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
TARGET_CONFIG="${SENTRY_TARGET_CONFIG:-$WORKSPACE/config/navigation_targets.yaml}"

if [[ "${1:-}" == "--help" || "${1:-}" == "-h" ]]; then
  echo "Usage: ./start_navigation_sim.sh [use_rviz:=False]"
  echo "Listen for target numbers using $TARGET_CONFIG. No automatic route."
  exit 0
fi
for arg in "$@"; do
  case "$arg" in
    use_rviz:=True|use_rviz:=False) ;;
    *) echo "Unsupported simulation option: $arg" >&2; exit 2 ;;
  esac
done
source "$WORKSPACE/tools/sentry_session.sh"
select_navigation_map
simulation_domain="${SENTRY_SIM_DOMAIN_ID:-71}"
if [[ ! "$simulation_domain" =~ ^[0-9]{1,3}$ ]] || (( 10#$simulation_domain > 232 )); then
  echo "SENTRY_SIM_DOMAIN_ID must be an integer from 0 to 232." >&2
  exit 2
fi
simulation_domain="$((10#$simulation_domain))"
real_domain="${ROS_DOMAIN_ID:-0}"
if [[ "$real_domain" =~ ^[0-9]+$ ]] && (( simulation_domain == 10#$real_domain )); then
  echo "Choose a simulation DDS domain different from the real robot's ROS_DOMAIN_ID." >&2
  exit 2
fi
export ROS_DOMAIN_ID="$simulation_domain"
echo "Simulation map: $MAP_YAML"
echo "Simulation DDS domain: $ROS_DOMAIN_ID; velocity output: sim/cmd_vel."
echo "The map opens first. Use RViz 2D Pose Estimate to place the virtual robot."
echo "Nav2 starts after the initial pose and TF are ready; then send navigation goals."

exec ros2 launch lqy_nav_bringup map_simulation_launch.py \
  map:="$MAP_YAML" use_rviz:="${SENTRY_USE_RVIZ:-True}" \
  enable_command_nav:=True target_config:="$TARGET_CONFIG" "$@"
