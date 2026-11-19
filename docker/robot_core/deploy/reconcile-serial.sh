#!/usr/bin/env bash
set -euo pipefail
umask 077

project_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../../.." && pwd)
state_dir=${ROBOT_SERIAL_STATE_DIR:-/run/zkxs-robot-core}
serial_link=${ROBOT_STM32_BY_ID:-}
network_mode=${ROBOT_CORE_NETWORK_MODE:-field}
mkdir -p -- "$state_dir"
exec 9>"$state_dir/reconcile.lock"
flock -n 9 || exit 0

if [[ -n "$serial_link" && ! "$serial_link" =~ ^/dev/serial/by-id/[A-Za-z0-9_.:+-]+$ ]]; then
    printf 'ROBOT_STM32_BY_ID must be one exact /dev/serial/by-id path\n' >&2
    exit 2
fi

compose=(docker compose --project-directory "$project_dir" -p "${ROBOT_COMPOSE_PROJECT:-zkxs}"
    -f "$project_dir/docker/robot_core/compose.yaml")
case "$network_mode" in
    field) ;;
    host) compose+=(-f "$project_dir/docker/robot_core/compose.host.yaml") ;;
    *) printf 'ROBOT_CORE_NETWORK_MODE must be field or host\n' >&2; exit 2 ;;
esac
usb_camera_enabled=${ROBOT_USB_CAMERA_ENABLED:-0}
case "$usb_camera_enabled" in
    0) ;;
    1) compose+=(-f "$project_dir/docker/robot_core/compose.usb-camera.yaml") ;;
    *) printf 'ROBOT_USB_CAMERA_ENABLED must be 0 or 1\n' >&2; exit 2 ;;
esac

device=
identity=absent
if [[ -n "$serial_link" ]] && candidate=$(readlink -e -- "$serial_link") \
    && [[ "$candidate" =~ ^/dev/tty(ACM|USB)[0-9]+$ && -c "$candidate" ]] \
    && [[ "$serial_link" -ef "$candidate" ]] \
    && stamp=$(stat -Lc '%d:%i:%t:%T:%Z' -- "$candidate") \
    && group=$(stat -Lc '%g' -- "$candidate"); then
    device=$candidate
    properties=$(udevadm info --query=property --name "$device" 2>/dev/null) || properties=
    initialized=$(sed -n 's/^USEC_INITIALIZED=//p' <<< "$properties")
    identity="$device:$stamp:$group:$initialized"
fi

fingerprint="$network_mode:$serial_link:$identity:${ROBOT_LAN_BIND_IP:-}:${ROBOT_GATEWAY_PORT:-}:${ROBOT_SENSOR_NETWORK:-}:${ROBOT_SENSOR_IP:-}:${ROS_DOMAIN_ID:-}"
if [[ "$usb_camera_enabled" == 1 ]]; then
    fingerprint+=":usb-camera:${ROBOT_USB_CAMERA_DIR:-/dev/zkxs-usb-camera}:${ROBOT_USB_CAMERA_GID:-}"
fi
export ROBOT_SERIAL_BINDINGS_FILE="$state_dir/serial.runtime.yaml"
applied="$state_dir/applied"
if [[ -f "$applied" && -f "$ROBOT_SERIAL_BINDINGS_FILE" && "$(cat -- "$applied")" == "$fingerprint" ]] \
    && [[ -n "$("${compose[@]}" ps --status running -q robot_core)" ]]; then
    exit 0
fi

temp=$(mktemp "$state_dir/serial.XXXXXX")
trap 'rm -f -- "$temp"' EXIT
if [[ -n "$device" ]]; then
    printf 'services:\n  robot_core_serial:\n    devices:\n      - "%s:/dev/robot-base:rw"\n    group_add:\n      - "%s"\n' \
        "$device" "$group" > "$temp"
else
    printf 'services:\n  robot_core_serial: {}\n' > "$temp"
fi
mv -- "$temp" "$ROBOT_SERIAL_BINDINGS_FILE"

"${compose[@]}" up -d --no-deps --no-build --pull never --force-recreate robot_core
printf '%s\n' "$fingerprint" > "$applied"
printf 'robot_core serial state applied: %s\n' "${device:-absent}"
