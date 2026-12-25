#!/usr/bin/env bash
# Run on the Jetson host with Avahi, alongside the HTTPS listener.
set -euo pipefail
if [[ $# -ne 3 || ! $1 =~ ^[a-zA-Z0-9_.-]{1,64}$ || ! $2 =~ ^[0-9]{1,5}$ ]]; then
    echo "Usage: bash $0 VEHICLE_ID PORT DISPLAY_NAME" >&2
    exit 2
fi
if (( 10#$2 < 1024 || 10#$2 > 65535 )); then
    echo 'Expected an unprivileged TCP port' >&2
    exit 2
fi
# DNS-SD limits the instance label to 63 bytes. Keep the full vehicle ID in TXT.
instance=$1
if (( ${#instance} > 56 )); then
    suffix=$(printf '%s' "$instance" | sha256sum)
    instance="${instance:0:39}-${suffix:0:16}"
fi
exec avahi-publish-service "Aether $instance" _aether-robot._tcp "$2" "id=$1" "api=1" "name=$3"
