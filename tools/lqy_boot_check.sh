#!/usr/bin/env bash
set -euo pipefail

wait_seconds="${SENTRY_BOOT_WAIT_SEC:-90}"
if [[ ! "$wait_seconds" =~ ^[1-9][0-9]*$ ]]; then
  echo "SENTRY_BOOT_WAIT_SEC must be a positive number of seconds." >&2
  exit 2
fi

ready() {
  local serial_port="${SENTRY_SERIAL_PORT:-/dev/serial_port}"
  [[ -c "$serial_port" && -r "$serial_port" && -w "$serial_port" ]] &&
    [[ -r "${XAUTHORITY:-/run/user/1000/gdm/Xauthority}" ]] &&
    timeout 2 xdpyinfo -display "${DISPLAY:-:0}" >/dev/null 2>&1
}

deadline=$((SECONDS + wait_seconds))
next_report=0
until ready; do
  if (( SECONDS >= deadline )); then
    echo "Timed out waiting for navigation devices/display; systemd will retry." >&2
    exit 1
  fi
  if (( SECONDS >= next_report )); then
    echo "Waiting for navigation devices/display ($SECONDS/$wait_seconds s)."
    next_report=$((SECONDS + 10))
  fi
  sleep 2
done
echo "navigation devices/display are ready."
