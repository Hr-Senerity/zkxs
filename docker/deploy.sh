#!/usr/bin/env bash
set -euo pipefail

build=false
case "${1:-}" in
    '') ;;
    --build) build=true ;;
    -h|--help)
        printf 'Usage: sudo docker/deploy.sh [--build]\n'
        exit 0
        ;;
    *) printf 'Usage: sudo docker/deploy.sh [--build]\n' >&2; exit 2 ;;
esac
if (( $# > 1 )); then
    printf 'Usage: sudo docker/deploy.sh [--build]\n' >&2
    exit 2
fi

repo_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)
if [[ "$EUID" != 0 || "$repo_dir" != /opt/zkxs ]]; then
    printf 'Run this script with sudo from the root-managed Jetson checkout /opt/zkxs.\n' >&2
    exit 1
fi
if [[ "$(uname -m)" != aarch64 || ! -r /etc/nv_tegra_release ]]; then
    printf 'This deployment requires an ARM64 Jetson host.\n' >&2
    exit 1
fi

docker compose version >/dev/null
if [[ "$(docker info --format '{{if index .Runtimes "nvidia"}}yes{{end}}')" != yes ]]; then
    printf 'Register the NVIDIA container runtime before deploying.\n' >&2
    exit 1
fi

env_file=/etc/zkxs/robot-core.env
[[ -f "$env_file" ]] || env_file=/dev/null
compose=(docker compose --project-directory "$repo_dir" --env-file "$env_file"
    -f "$repo_dir/docker/robot_core/compose.yaml"
    -f "$repo_dir/docker/vision/compose.yaml"
    -f "$repo_dir/docker/compose.deploy.yaml")
"${compose[@]}" config --quiet

for legacy_timer in zkxs-robot-core-serial.timer zkxs-robot-core-usb-camera.timer; do
    if systemctl is-active --quiet "$legacy_timer"; then
        printf 'Stop the old %s during the deployment window before continuing.\n' "$legacy_timer" >&2
        exit 1
    fi
done

if [[ "$build" == true ]]; then
    "${compose[@]}" build robot_core vision
else
    image_list=$("${compose[@]}" config --images)
    while IFS= read -r image; do
        if ! docker image inspect "$image" >/dev/null 2>&1; then
            printf 'Local image %s is missing. Set the NX build sources and rerun with --build.\n' "$image" >&2
            exit 1
        fi
    done <<< "$image_list"
fi

units="$repo_dir/docker/robot_core/deploy"
install -m 0644 "$units/zkxs-robot-core-usb.service" "$units/zkxs-robot-core-usb.timer" /etc/systemd/system/
systemctl daemon-reload
systemctl start zkxs-robot-core-usb.service
systemctl enable --now zkxs-robot-core-usb.timer

"${compose[@]}" up -d --no-build --pull never --wait --wait-timeout 60 robot_core vision
"${compose[@]}" ps
