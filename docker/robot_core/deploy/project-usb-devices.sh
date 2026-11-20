#!/usr/bin/env bash
set -euo pipefail
umask 022
shopt -s nullglob

directory=${ROBOT_USB_DEV_DIR:-/dev/zkxs-robot-core-dev}
base_link=${ROBOT_STM32_BY_ID:-}
orbbec_serial=${ROBOT_ORBBEC_SERIAL:-}
usb_user_gid=${ROBOT_USB_USER_GID:-46}

if [[ ! "$directory" =~ ^/dev/zkxs-robot-core-dev(-[A-Za-z0-9_.]+)?$ || -L "$directory" ]]; then
    echo 'ROBOT_USB_DEV_DIR must be a dedicated directory on the host devtmpfs' >&2
    exit 2
fi
if [[ -n "$base_link" && ! "$base_link" =~ ^/dev/serial/by-(id|path)/[A-Za-z0-9_.:+-]+$ ]]; then
    echo 'ROBOT_STM32_BY_ID must be one exact /dev/serial/by-id or by-path link' >&2
    exit 2
fi
if [[ -n "$orbbec_serial" ]] &&
   { [[ ! "$orbbec_serial" =~ ^[A-Za-z0-9_.:-]+$ || ! "$usb_user_gid" =~ ^[1-9][0-9]*$ ]] ||
     ! getent group "$usb_user_gid" >/dev/null; }; then
    echo 'Set a valid ROBOT_ORBBEC_SERIAL and an existing non-root ROBOT_USB_USER_GID' >&2
    exit 2
fi

exec 9>"/run/lock/${directory##*/}.lock"
flock -n 9 || exit 0
install -d -o root -g root -m 0755 -- "$directory"
if [[ "$(stat -c %d -- "$directory")" != "$(stat -c %d /dev)" ]]; then
    echo 'The USB device directory must be on the same devtmpfs as /dev' >&2
    exit 2
fi
mkdir -p -- "$directory"/{pts,shm,bus/usb,serial/by-{id,path},v4l/by-{id,path}}

# The bind replaces Docker's default /dev. Give this deployment its own PTYs.
if ! mountpoint -q -- "$directory/pts"; then
    mount -t devpts -o newinstance,nosuid,noexec,mode=0620,ptmxmode=0666,gid=5 devpts "$directory/pts"
fi
for name in null zero full random urandom tty; do
    [[ "/dev/$name" -ef "$directory/$name" ]] || ln -fT -- "/dev/$name" "$directory/$name"
done
for link in ptmx:pts/ptmx fd:/proc/self/fd stdin:/proc/self/fd/0 stdout:/proc/self/fd/1 stderr:/proc/self/fd/2; do
    name=${link%%:*}
    target=${link#*:}
    [[ "$(readlink -- "$directory/$name")" == "$target" ]] || ln -sfT -- "$target" "$directory/$name"
done

declare -A present=()
for source in /dev/ttyUSB[0-9]* /dev/ttyACM[0-9]* /dev/video[0-9]* /dev/bus/usb/[0-9][0-9][0-9]/[0-9][0-9][0-9]; do
    [[ -c "$source" && ! -L "$source" ]] || continue
    numbers=$(stat -c '%t:%T' -- "$source") || continue
    major=$((16#${numbers%:*}))
    minor=$((16#${numbers#*:}))
    path=${source#/dev/}
    case "$path" in
        ttyUSB*) expected_major=188 ;;
        ttyACM*) expected_major=166 ;;
        video*) expected_major=81 ;;
        bus/usb/*) expected_major=189 ;;
    esac
    [[ "$major" == "$expected_major" ]] || continue
    if [[ "$major" != 189 ]]; then
        hardware=$(readlink -e -- "/sys/dev/char/$major:$minor/device") || continue
        [[ "$hardware" =~ /usb[0-9]+/ ]] || continue
    elif [[ -n "$orbbec_serial" ]]; then
        usb_sysfs="/sys/dev/char/$major:$minor"
        if [[ "$(cat "$usb_sysfs/idVendor" 2>/dev/null)" == 2bc5 &&
              "$(cat "$usb_sysfs/idProduct" 2>/dev/null)" == 0813 &&
              "$(cat "$usb_sysfs/serial" 2>/dev/null)" == "$orbbec_serial" ]]; then
            current=$(stat -c '%g:%a' -- "$source") || continue
            if [[ "$current" != "$usb_user_gid:660" ]]; then
                # Change only the selected camera's usbfs character node, before projecting it.
                chgrp -- "$usb_user_gid" "$source" && chmod 0660 -- "$source" || continue
                printf 'Orbbec USB group access: %s gid=%s mode=0660\n' "$source" "$usb_user_gid"
            fi
        fi
    fi

    target="$directory/$path"
    mkdir -p -- "${target%/*}"
    # Link the original inode so udev's ownership, permissions and ACL stay intact.
    if [[ ! "$source" -ef "$target" ]] && ! ln -fT -- "$source" "$target"; then
        continue
    fi
    [[ "$source" -ef "$target" ]] && present["$path"]=1
done

for source in /dev/{serial,v4l}/by-{id,path}/*; do
    [[ -L "$source" ]] || continue
    target=$(readlink -e -- "$source") || continue
    [[ "$target" =~ ^/dev/(ttyUSB|ttyACM|video)[0-9]+$ && ${present[${target#/dev/}]:-} ]] || continue
    path=${source#/dev/}
    relative="../../${target#/dev/}"
    [[ "$(readlink -- "$directory/$path")" == "$relative" ]] || ln -sfT -- "$relative" "$directory/$path"
    present["$path"]=1
done

for target in "$directory"/{ttyUSB[0-9]*,ttyACM[0-9]*,video[0-9]*,bus/usb/*/*,{serial,v4l}/by-{id,path}/*}; do
    path=${target#"$directory"/}
    [[ ${present[$path]:-} ]] || rm -f -- "$target"
done

if [[ -n "$base_link" && ${present[${base_link#/dev/}]:-} ]]; then
    relative=${base_link#/dev/}
    [[ "$(readlink -- "$directory/robot-base")" == "$relative" ]] || ln -sfT -- "$relative" "$directory/robot-base"
else
    rm -f -- "$directory/robot-base"
fi
