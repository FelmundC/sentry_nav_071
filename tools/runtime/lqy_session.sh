# Shared environment and session selection for the three workspace launchers.
ROS_SETUP="${SENTRY_ROS_SETUP:-/opt/ros/humble/setup.bash}"
INSTALL_SETUP="${SENTRY_INSTALL_SETUP:-$WORKSPACE/install/setup.bash}"
MAP_ROOT="${SENTRY_MAP_ROOT:-$HOME/sentry_maps}"

if [[ ! -r "$ROS_SETUP" ]]; then
  echo "ROS setup is missing or unreadable: $ROS_SETUP" >&2
  exit 2
fi
if [[ ! -r "$INSTALL_SETUP" ]]; then
  echo "Workspace setup is missing or unreadable: $INSTALL_SETUP. Build this workspace first." >&2
  exit 2
fi
source "$ROS_SETUP"
source "$INSTALL_SETUP"
set -u

lock_sentry_session() {
  mkdir -p -- "$MAP_ROOT"
  MAP_ROOT="$(cd -- "$MAP_ROOT" && pwd)"
  exec 9>"$MAP_ROOT/.navigation.lock"
  if ! flock -n 9; then
    echo "Another mapping, navigation or simulation session holds $MAP_ROOT/.navigation.lock" >&2
    exit 2
  fi
}

select_navigation_map() {
  local selected
  lock_sentry_session
  selected="$(python3 "$WORKSPACE/tools/mapping/lqy_map_manifest.py" select --manifest "$MAP_ROOT/latest.json")" || exit 1
  mapfile -t paths <<< "${selected//$'\r'/}"
  MAP_YAML="${paths[0]}"
  MAP_PCD="${paths[1]}"
  python3 "$WORKSPACE/src/application/lqy_sentry_nav/scripts/navigation/lqy_command_router.py" \
    --config "$TARGET_CONFIG" --map-yaml "$MAP_YAML" --check || exit 2
}
