#!/usr/bin/env bash
set -euo pipefail

directory=${ROBOT_USB_CAMERA_DIR:-/dev/zkxs-usb-camera}
usb_id=${ROBOT_USB_CAMERA_ID:-}
serial=${ROBOT_USB_CAMERA_SERIAL:-}
interface=${ROBOT_USB_CAMERA_INTERFACE:-}
index=${ROBOT_USB_CAMERA_VIDEO_INDEX:-}
gid=${ROBOT_USB_CAMERA_GID:-}

if [[ ! "$directory" =~ ^/dev/zkxs-usb-camera(-[A-Za-z0-9_.]+)?$ || -L "$directory" ]]; then
    printf 'USB camera projection requires a dedicated directory under /dev\n' >&2
    exit 2
fi
if [[ ! "$usb_id" =~ ^[0-9a-f]{4}:[0-9a-f]{4}$ || ! "$serial" =~ ^[A-Za-z0-9_.-]+$ \
    || ! "$interface" =~ ^[0-9a-f]{2}$ || ! "$index" =~ ^[0-9]+$ \
    || ! "$gid" =~ ^[1-9][0-9]*$ ]]; then
    printf 'Set the exact USB VID:PID, serial, interface, V4L2 index and non-root group ID\n' >&2
    exit 2
fi

install -d -o root -g root -m 0755 -- "$directory"
exec 9>"/run/lock/${directory##*/}.lock"
flock -n 9 || exit 0
target="$directory/depth"
matches=()

for device in /dev/video*; do
    [[ "$device" =~ ^/dev/video[0-9]+$ && -c "$device" ]] || continue
    properties=$(udevadm info -q property -n "$device" 2>/dev/null) || continue
    grep -Fxq "ID_VENDOR_ID=${usb_id%:*}" <<< "$properties" || continue
    grep -Fxq "ID_MODEL_ID=${usb_id#*:}" <<< "$properties" || continue
    grep -Fxq "ID_SERIAL_SHORT=$serial" <<< "$properties" || continue
    grep -Fxq "ID_USB_INTERFACE_NUM=$interface" <<< "$properties" || continue
    grep -Eq '^ID_V4L_CAPABILITIES=.*:capture:' <<< "$properties" || continue
    actual_index=$(cat "/sys/class/video4linux/${device##*/}/index" 2>/dev/null) || continue
    [[ "$actual_index" == "$index" ]] && matches+=("$device")
done

if ((${#matches[@]} != 1)); then
    if [[ -e "$target" || -L "$target" ]]; then
        rm -f -- "$target"
        printf 'USB camera depth node detached\n'
    fi
    if ((${#matches[@]} > 1)); then
        printf 'Multiple V4L2 nodes matched the configured camera identity\n' >&2
        exit 1
    fi
    exit 0
fi

if ! devno=$(stat -Lc '%t:%T' -- "${matches[0]}") || [[ "${devno%:*}" != 51 ]]; then
    rm -f -- "$target"
    exit 1
fi
if [[ -c "$target" && ! -L "$target" ]] \
    && [[ "$(stat -Lc '%t:%T:%u:%g:%a' -- "$target")" == "$devno:0:$gid:660" ]]; then
    exit 0
fi

temporary=$(mktemp -d "$directory/.new.XXXXXX")
trap 'rm -f -- "$temporary/depth"; rmdir -- "$temporary"' EXIT
mknod -m 0660 "$temporary/depth" c 81 "$((16#${devno#*:}))"
chown "0:$gid" -- "$temporary/depth"
mv -T -- "$temporary/depth" "$target"
printf 'USB camera depth node projected: %s -> %s\n' "${matches[0]}" "$target"
