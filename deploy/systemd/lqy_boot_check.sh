#!/usr/bin/env bash
set -euo pipefail

wait_seconds="${SENTRY_BOOT_WAIT_SEC:-90}"
if [[ ! "$wait_seconds" =~ ^[1-9][0-9]*$ ]]; then
  echo "SENTRY_BOOT_WAIT_SEC must be a positive number of seconds." >&2
  exit 2
fi

serial_port="${SENTRY_SERIAL_PORT:-/dev/serial_port}"
serial="${SENTRY_ENABLE_MCU_SERIAL:-True}"
rviz="${SENTRY_USE_RVIZ:-True}"
display="${DISPLAY:-:0}"

ready() {
  case "${serial,,}" in
    true|1|yes|on)
      if [[ ! -c "$serial_port" || ! -r "$serial_port" || ! -w "$serial_port" ]]; then
        waiting_for="read/write access to serial port $serial_port"
        return 1
      fi
      ;;
  esac
  case "${rviz,,}" in
    true|1|yes|on)
      if [[ ! -r "${XAUTHORITY:-/run/user/1000/gdm/Xauthority}" ]] ||
         ! timeout 2 xdpyinfo -display "$display" >/dev/null 2>&1; then
        waiting_for="RViz display $display (XAUTHORITY and xdpyinfo)"
        return 1
      fi
      ;;
  esac
  return 0
}

deadline=$((SECONDS + wait_seconds))
next_report=0
until ready; do
  if (( SECONDS >= deadline )); then
    echo "Timed out waiting for $waiting_for." >&2
    exit 1
  fi
  if (( SECONDS >= next_report )); then
    echo "Waiting for $waiting_for ($SECONDS/$wait_seconds s)."
    next_report=$((SECONDS + 10))
  fi
  sleep 2
done
echo "Navigation startup checks passed."
