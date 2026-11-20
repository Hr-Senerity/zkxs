#!/usr/bin/env bash
set -euo pipefail

root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)
runtime=/opt/zkxs
env_file=/etc/zkxs/robot-core.env
mode=prepare
build_images=none

case "$#" in
    0) ;;
    1)
        case "$1" in
            --update) mode=update ;;
            -h|--help) echo 'Usage: sudo bash scripts/deploy.sh [--update | --build-images robot_core|vision|all]'; exit ;;
            *) exit 2 ;;
        esac
        ;;
    2)
        [[ "$1" == --build-images && "$2" =~ ^(robot_core|vision|all)$ ]] || exit 2
        build_images=$2
        ;;
    *) exit 2 ;;
esac
if (( EUID != 0 )) || [[ $(uname -m) != aarch64 || ! -r /etc/nv_tegra_release ]]; then
    echo "Run on the ARM64 Jetson as root." >&2
    exit 2
fi
test -r "$env_file" || { echo "Configure $env_file before deployment." >&2; exit 2; }
exec 9>/run/lock/zkxs-deploy.lock
flock 9

compose() {
    docker compose --project-directory "$root" --env-file "$env_file" \
        -f "$root/docker/robot_core/compose.yaml" -f "$root/docker/vision/compose.yaml" \
        -f "$root/docker/compose.deploy.yaml" "$@"
}

config=$(mktemp)
trap 'rm -f -- "$config"' EXIT
compose config --format json >"$config"
service_value() {
    python3 -c '
import json, sys
service = json.load(open(sys.argv[1]))["services"][sys.argv[2]]
value = service["image"] if sys.argv[3] == "image" else next(
    v["source"] for v in service["volumes"] if v["target"] == "/workspace/zkxs")
print(value)
' "$config" "$1" "$2"
}

image_inputs() {
    local role=$1
    local inputs=("$root/docker/$role/Dockerfile")
    if [[ "$role" == vision ]]; then inputs+=("$root/docker/vision/jetson-runtime.sha256"); fi
    cat "${inputs[@]}" | sha256sum | cut -d ' ' -f 1
}

legacy_services=(
    zkxs-robot-core.service zkxs-robot-core-serial.timer
    zkxs-robot-core-usb-camera.timer zkxs-dev-robot-core-usb.timer
)
if [[ "$mode" == prepare ]]; then
    for legacy in "${legacy_services[@]}"; do
        if systemctl is-active --quiet "$legacy" || systemctl is-enabled --quiet "$legacy" 2>/dev/null; then
            echo "Stop and disable the old $legacy before joint deployment." >&2
            exit 1
        fi
    done
    if [[ -n "$(docker ps -q --filter label=com.docker.compose.project=zkxs-dev-robot-core)" ||
          -n "$(docker ps -q --filter label=com.docker.compose.project=zkxs-dev-vision)" ]]; then
        echo "Stop the old standalone development Compose projects before joint deployment." >&2
        exit 1
    fi
fi

runtime_assets=(
    config/fastdds/profiles.xml docker/deploy.sh docker/compose.deploy.yaml
    docker/robot_core/compose.yaml docker/vision/compose.yaml
    docker/robot_core/deploy/project-usb-devices.sh
)
units=(zkxs.service zkxs-robot-core-usb.service zkxs-robot-core-usb.timer)
if [[ "$mode" == prepare ]]; then
    install -d -m 0700 /var/backups/zkxs
    backup=$(mktemp -d /var/backups/zkxs/deploy.XXXXXX)
    paths=(etc/zkxs/robot-core.env)
    for asset in "${runtime_assets[@]}"; do
        [[ ! -e "$runtime/$asset" ]] || paths+=("opt/zkxs/$asset")
    done
    for unit in "${units[@]}"; do
        [[ ! -e "/etc/systemd/system/$unit" ]] || paths+=("etc/systemd/system/$unit")
    done
    for role in robot_core vision; do
        [[ ! -e "$runtime/.image-inputs-$role" ]] || paths+=("opt/zkxs/.image-inputs-$role")
    done
    tar -C / -cf "$backup/runtime.tar" "${paths[@]}"
    for role in robot_core vision; do
        image=$(service_value "$role" image)
        running=$(compose ps --status running -q "$role")
        if [[ -n "$running" ]]; then
            old=$(docker inspect --format '{{.Image}}' "$running")
        else
            old=$(docker image inspect --format '{{.Id}}' "$image" 2>/dev/null || true)
        fi
        if [[ -n "$old" ]]; then
            rollback="zkxs/rollback-$role:${backup##*/}"
            docker tag "$old" "$rollback"
            printf '%s %s %s\n' "$role" "$image" "$rollback" >> "$backup/images.txt"
        fi
    done
    echo "Previous settings and image tags saved in $backup"
fi

for role in robot_core vision; do
    image=$(service_value "$role" image)
    workspace=$(service_value "$role" workspace)
    test -r "$workspace/scripts/build-workspace.sh"
    stamp="$runtime/.image-inputs-$role"
    fingerprint="$(image_inputs "$role")"
    if [[ "$build_images" == "$role" || "$build_images" == all ]] ||
        { [[ "$mode" == prepare ]] && ! docker image inspect "$image" >/dev/null 2>&1; }; then
        compose build "$role"
    elif [[ -r "$stamp" ]] && [[ "$(<"$stamp")" != "$fingerprint" ]]; then
        echo "Image inputs changed for $role. Run scripts/deploy.sh --build-images $role." >&2
        exit 1
    fi
    docker image inspect "$image" >/dev/null
done

if [[ "$(docker image inspect -f '{{index .Config.Labels "org.zkxs.nav2.source"}}' "$(service_value robot_core image)")" != true ]]; then
    echo "Build the source-Nav2 core image with scripts/deploy.sh --build-images robot_core." >&2
    exit 1
fi

if [[ "$mode" == prepare ]]; then
    for asset in "${runtime_assets[@]}"; do
        if [[ "$root" != "$runtime" ]]; then
            install -D -m 0644 "$root/$asset" "$runtime/$asset"
        fi
    done
    install -m 0644 "$root/docker/zkxs.service" /etc/systemd/system/
    install -m 0644 "$root/docker/robot_core/deploy/"zkxs-robot-core-usb.{service,timer} /etc/systemd/system/
    systemctl daemon-reload
    systemctl start zkxs-robot-core-usb.service zkxs-robot-core-usb.timer
fi

for role in robot_core vision; do
    workspace=$(service_value "$role" workspace)
    image=$(service_value "$role" image)
    desired=$(docker image inspect --format '{{.Id}}' "$image")
    container=$(compose ps --status running -q "$role")
    if [[ -n "$container" ]]; then
        actual_workspace=$(docker inspect -f '{{range .Mounts}}{{if eq .Destination "/workspace/zkxs"}}{{.Source}}{{end}}{{end}}' "$container")
        [[ "$actual_workspace" == "$workspace" ]] || { echo "$role workspace mismatch" >&2; exit 1; }
        actual_image=$(docker inspect -f '{{.Image}}' "$container")
    else
        actual_image=
    fi
    if [[ "$actual_image" == "$desired" ]]; then
        compose exec -T "$role" bash /workspace/zkxs/scripts/build-workspace.sh "$role"
    elif [[ "$mode" == update ]]; then
        echo "$role is not running on the configured image. Run a full deploy." >&2
        exit 1
    else
        compose run --rm --no-deps --pull never --entrypoint /bin/bash "$role" \
            /workspace/zkxs/scripts/build-workspace.sh "$role"
    fi
done

if [[ "$mode" == prepare ]]; then
    for role in robot_core vision; do image_inputs "$role" >"$runtime/.image-inputs-$role"; done
    systemctl enable zkxs.service
fi
echo 'Builds ready. Start business services with sudo bash scripts/start.sh.'
