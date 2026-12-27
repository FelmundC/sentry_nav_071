#!/usr/bin/env bash
set -eo pipefail

WORKSPACE="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
TARGET_CONFIG="${SENTRY_TARGET_CONFIG:-$WORKSPACE/config/navigation_targets.yaml}"

if [[ "${1:-}" == "--help" || "${1:-}" == "-h" ]]; then
  echo "Usage: ./start_navigation.sh [use_rviz:=False]"
  echo "Listen for target numbers using $TARGET_CONFIG. No automatic route."
  exit 0
fi
for arg in "$@"; do
  case "$arg" in
    mode:=*|slam:=*|map:=*|prior_pcd_file:=*|enable_command_nav:=*|target_config:=*)
      echo "Do not override mode, map paths or route launch arguments in start_navigation.sh." >&2
      exit 2
      ;;
    *:=*) ;;
    *)
      echo "Unexpected argument: $arg. Use name:=value options." >&2
      exit 2
      ;;
  esac
done

source "$WORKSPACE/tools/sentry_session.sh"
select_navigation_map
echo "Navigation map: $MAP_YAML"
echo "Navigation PCD: $MAP_PCD"

exec ros2 launch lqy_nav_bringup rm_navigation_reality_launch.py \
  mode:=navigation use_robot_state_pub:=True \
  use_rviz:="${SENTRY_USE_RVIZ:-True}" \
  enable_mcu_status_nav:="${SENTRY_ENABLE_MCU_SERIAL:-True}" \
  mcu_serial_port:="${SENTRY_SERIAL_PORT:-/dev/serial_port}" \
  map:="$MAP_YAML" prior_pcd_file:="$MAP_PCD" \
  enable_command_nav:=True target_config:="$TARGET_CONFIG" "$@"
