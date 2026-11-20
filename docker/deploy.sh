#!/usr/bin/env bash
set -euo pipefail

source_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)
runtime_dir=/opt/zkxs
env_file=/etc/zkxs/robot-core.env
mode=${1:-install}

case "$mode" in
    -h|--help) echo 'Usage: sudo bash docker/deploy.sh [install|--build|start|stop]'; exit ;;
    install|--build|start|stop) ;;
    *) echo "Unknown deployment operation: $mode" >&2; exit 2 ;;
esac
if (( $# > 1 )) || [[ "$EUID" != 0 || "$(uname -m)" != aarch64 || ! -r /etc/nv_tegra_release ]]; then
    echo 'Run on the ARM64 Jetson as root.' >&2
    exit 2
fi
if [[ ! -r "$env_file" ]]; then
    echo "Set the deployment paths and project in $env_file before starting." >&2
    exit 2
fi

compose_at() {
    local dir=$1
    shift
    docker compose --project-directory "$dir" --env-file "$env_file" \
        -f "$dir/docker/robot_core/compose.yaml" -f "$dir/docker/vision/compose.yaml" \
        -f "$dir/docker/compose.deploy.yaml" "$@"
}

stop_services() {
    local failed=0
    compose_at "$runtime_dir" stop vision || failed=1
    compose_at "$runtime_dir" stop robot_core || failed=1
    return "$failed"
}

case "$mode" in
    start)
        compose_at "$runtime_dir" config --quiet
        if ! compose_at "$runtime_dir" up -d --no-build --pull never --wait --wait-timeout 60 robot_core vision; then
            stop_services || true
            exit 1
        fi
        compose_at "$runtime_dir" ps
        exit
        ;;
    stop)
        stop_services
        exit
        ;;
esac

for legacy in zkxs-robot-core.service zkxs-robot-core-serial.timer \
    zkxs-robot-core-usb-camera.timer zkxs-dev-robot-core-usb.timer; do
    if systemctl is-active --quiet "$legacy" || systemctl is-enabled --quiet "$legacy" 2>/dev/null; then
        echo "Stop and disable the old $legacy before installing the joint service." >&2
        exit 1
    fi
done
if [[ -n "$(docker ps -q --filter label=com.docker.compose.project=zkxs-dev-robot-core)" ||
      -n "$(docker ps -q --filter label=com.docker.compose.project=zkxs-dev-vision)" ]]; then
    echo 'Stop the previous standalone development projects before installing the joint service.' >&2
    exit 1
fi

compose_at "$source_dir" config --quiet
if [[ "$mode" == --build ]]; then
    compose_at "$source_dir" build robot_core vision
else
    images=$(compose_at "$source_dir" config --images)
    while IFS= read -r image; do docker image inspect "$image" >/dev/null; done <<< "$images"
fi

if [[ "$source_dir" != "$runtime_dir" ]]; then
    for asset in config/fastdds/profiles.xml docker/deploy.sh docker/compose.deploy.yaml \
        docker/{robot_core,vision}/compose.yaml docker/robot_core/deploy/project-usb-devices.sh; do
        install -D -o root -g root -m 0644 "$source_dir/$asset" "$runtime_dir/$asset"
    done
fi
units="$source_dir/docker/robot_core/deploy"
install -m 0644 "$units/zkxs-robot-core-usb.service" "$units/zkxs-robot-core-usb.timer" /etc/systemd/system/
install -m 0644 "$source_dir/docker/zkxs.service" /etc/systemd/system/
systemctl daemon-reload
systemctl enable zkxs.service
systemctl restart zkxs.service
