#!/usr/bin/env bash
set -eo pipefail

WORKSPACE="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"

if [[ "${1:-}" == "--help" || "${1:-}" == "-h" ]]; then
  echo "Usage: ./lqy_mapping.sh [--check] [name:=value ...]"
  echo "--check validates installed mapping software/model and map output without starting nodes."
  exit 0
fi
check_only=0
if [[ "${1:-}" == "--check" ]]; then
  check_only=1
  shift
fi

for arg in "$@"; do
  case "$arg" in
    mode:=*|slam:=*|map:=*|prior_pcd_file:=*)
      echo "Do not override mode or map paths when using lqy_mapping.sh." >&2
      exit 2
      ;;
  esac
done

source "$WORKSPACE/tools/runtime/lqy_session.sh"
if (( check_only )); then
  exec python3 "$WORKSPACE/tools/mapping/lqy_mapping_check.py" --map-root "$MAP_ROOT"
fi

lock_sentry_session

SESSION="$(mktemp -d "$MAP_ROOT/map_$(date +%Y%m%d_%H%M%S)_XXXXXX")"
MAP_YAML="$SESSION/map.yaml"
MAP_PCD="$SESSION/map.pcd"
echo "Mapping session: $SESSION"
echo "Press Ctrl+C once and wait for PGM/YAML and PCD to finish saving."

exec python3 "$WORKSPACE/tools/mapping/lqy_mapping_session.py" \
  --manifest "$MAP_ROOT/latest.json" --map "$MAP_YAML" --pcd "$MAP_PCD" -- \
  ros2 launch lqy_nav_bringup lqy_hardware.launch.py \
  mode:=mapping use_robot_state_pub:=True \
  use_rviz:="${SENTRY_USE_RVIZ:-True}" \
  enable_auto_explore:="${SENTRY_AUTO_EXPLORE:-False}" \
  mapping_enable_mcu_serial:="${SENTRY_ENABLE_MCU_SERIAL:-True}" \
  mcu_serial_port:="${SENTRY_SERIAL_PORT:-/dev/serial_port}" \
  map:="$MAP_YAML" prior_pcd_file:="$MAP_PCD" "$@"
