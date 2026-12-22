#!/usr/bin/env bash
set -euo pipefail

root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)
runtime=/opt/zkxs
settings="$root/docker/zkxs.env"
runtime_env=/etc/zkxs/robot-core.env
connect_env=/etc/zkxs/connect-runtime.env
usb_rule=/etc/udev/rules.d/99-zkxs-usb.rules
mode=prepare
build_images=none
check_only=false

case "$#" in
    0) ;;
    1)
        case "$1" in
            --update) mode=update ;;
            --check) check_only=true ;;
            -h|--help) echo 'Usage: sudo bash scripts/deploy.sh [--check | --update | --build-images robot_core|vision|all]'; exit ;;
            *) exit 2 ;;
        esac
        ;;
    2)
        [[ "$1" == --build-images && "$2" =~ ^(robot_core|vision|all)$ ]] || exit 2
        build_images=$2
        ;;
    *) exit 2 ;;
esac
report_colors=false
if [[ -t 1 && "${TERM:-}" != dumb && -z "${NO_COLOR:-}" ]]; then
    report_colors=true
fi
report() {
    local level=$1 color=
    shift
    if [[ "$report_colors" == true ]]; then
        case "$level" in
            PASS) color=32 ;;
            INFO) color=97 ;;
            WARN) color=33 ;;
        esac
    fi
    if [[ -n "$color" ]]; then
        printf '\033[%sm[%s] %s\033[0m\n' "$color" "$level" "$*"
    else
        printf '[%s] %s\n' "$level" "$*"
    fi
}
block() {
    printf '[BLOCK] %s\n' "$*" >&2
    exit 2
}
for tool in uname python3 docker systemctl ip ss flock git runuser; do
    command -v "$tool" >/dev/null || block "Required dependency missing: $tool"
done
if [[ "$mode" == prepare ]]; then
    command -v udevadm >/dev/null || block 'Required dependency missing: udevadm'
fi
if (( EUID != 0 )) || [[ $(uname -m) != aarch64 || ! -r /etc/nv_tegra_release ]]; then
    block 'Run on the ARM64 Jetson as root.'
fi
read -r tegra < /etc/nv_tegra_release
if [[ "$tegra" =~ ^#[[:space:]]R36[[:space:]] ]] && grep -qx 'VERSION_ID="22.04"' /etc/os-release; then
    report PASS 'ARM64 Jetson Linux R36, Ubuntu 22.04'
else
    report WARN 'ARM64 Jetson differs from the validated Jetson Linux R36 / Ubuntu 22.04 baseline.'
fi
test -r "$settings" || block "Cannot read $settings. Restore it from the checkout."
if [[ "$mode" == prepare ]]; then
    report INFO "Configuration file: $settings"
fi
systemctl is-active --quiet docker.service || block 'Docker service is not active.'
compose_version=$(docker compose version --short 2>/dev/null) || block 'Docker Compose plugin is unavailable.'
report PASS "Docker service active and Compose $compose_version available"

if [[ "$check_only" == false ]]; then
    exec 9>/run/lock/zkxs-deploy.lock
    flock 9
fi

source "$root/docker/deploy-compose.sh"

runtime_assets=(
    config/fastdds/profiles.xml config/fastdds/shm/profiles.xml
    docker/deploy.sh docker/deploy-compose.sh docker/compose.deploy.yaml docker/compose.dds-shm.yaml
    docker/robot_core/compose.yaml docker/vision/compose.yaml
    docker/robot_core/deploy/project-usb-devices.sh
    scripts/connect.sh scripts/connect_identity.py scripts/preflight_deploy.py scripts/vehicle_config.py
    model/connect/zkxs_vehicle_gateway/scripts/publish_discovery.sh
    model/connect/zkxs_vehicle_gateway/scripts/publish_bound_addresses.py
)
if [[ "$mode" == update ]]; then
    check_runtime_assets "${runtime_assets[@]}"
fi

config=$(mktemp)
generated_env=$(mktemp)
resolved_sources=$(mktemp)
generated_usb_rule=$(mktemp)
trap 'rm -f -- "$config" "$generated_env" "$resolved_sources" "$generated_usb_rule"' EXIT
if [[ "$mode" == update ]]; then
    test -r "$runtime_env" || block 'Run a full deploy before using --update.'
    env_file=$runtime_env
else
    env_file=$generated_env
    [[ "$root" != *$'\n'* && "$root" != *$'\r'* ]] || block 'The checkout path must fit on one line.'
    cat -- "$settings" >"$env_file"
    printf "\nZKXS_WORKTREE='%s'\n" "${root//\'/\\\'}" >>"$env_file"
fi
export ZKXS_WORKTREE="$root"
/usr/bin/python3 -B -c 'import yaml' || block 'Install python3-yaml on the host.'
# Use Compose dotenv expansion, never source user configuration as shell code.
compose_cli -f - config --format json <<'YAML' | /usr/bin/python3 -B "$root/scripts/vehicle_config.py" --retired
services:
  retired:
    image: scratch
    environment:
      ZKXS_AIRY_CONFIG: "${ZKXS_AIRY_CONFIG:-}"
      ZKXS_AIRY_HOST_CIDR: "${ZKXS_AIRY_HOST_CIDR:-}"
      ZKXS_TRACK_CONFIG: "${ZKXS_TRACK_CONFIG:-}"
      ZKXS_ORBBEC_ENABLED: "${ZKXS_ORBBEC_ENABLED:-}"
      ZKXS_SENSOR_KIT_ENABLED: "${ZKXS_SENSOR_KIT_ENABLED:-}"
      ZKXS_ORBBEC_SERIAL: "${ZKXS_ORBBEC_SERIAL:-}"
      ROBOT_ORBBEC_SERIAL: "${ROBOT_ORBBEC_SERIAL:-}"
      ZKXS_APRILTAG_SIDE_M: "${ZKXS_APRILTAG_SIDE_M:-}"
      ZKXS_QR_SIDE_M: "${ZKXS_QR_SIDE_M:-}"
      ZKXS_GATEWAY_CONFIG: "${ZKXS_GATEWAY_CONFIG:-}"
      ZKXS_TASK_EXECUTOR_CONFIG: "${ZKXS_TASK_EXECUTOR_CONFIG:-}"
YAML
select_dds_mode
compose config --format json >"$config" || block 'Compose configuration could not be resolved.'
running=$(compose ps --status running -q robot_core) || block 'Could not identify the running Core for this deployment.'
running_core=()
if [[ -n "$running" ]]; then mapfile -t running_core <<< "$running"; fi
ZKXS_PREFLIGHT_COLOR="$report_colors" \
    /usr/bin/python3 -B "$root/scripts/preflight_deploy.py" "$config" "$build_images" "$dds_mode" "${running_core[@]}"
service_value() {
    python3 -c '
import json, sys
service = json.load(open(sys.argv[1]))["services"][sys.argv[2]]
key = sys.argv[3]
if key == "workspace":
    value = next(v["source"] for v in service["volumes"] if v["target"] == "/workspace/zkxs")
elif key == "image":
    value = service["image"]
elif key == "usb_access_gid":
    # The first supplemental group is ROBOT_USB_SERIAL_GID in Core Compose.
    value = service["group_add"][0]
else:
    value = service["environment"][key]
print(value)
' "$config" "$1" "$2"
}

# Never move outputs: running symlink installs may still depend on them.
core_tree=$(service_value robot_core workspace)
for dir in build build/robot_core install install/robot_core; do
    [[ ! -L "$core_tree/$dir" ]] || block "Refusing symlink for Core output: $core_tree/$dir"
done
for legacy in _mola_build _p1_orbbec; do
    path="$core_tree/build/robot_core/$legacy"
    if [[ -L "$path" || -e "$path" ]]; then
        block "Legacy Core layout: $path. Preserve old outputs and use a clean checkout for a full deployment."
    fi
done

deploy_user=$(service_value robot_core ZKXS_DEPLOY_USER)
vehicle=$(service_value robot_core ZKXS_VEHICLE_ID)
workspace_git=(runuser -u "$deploy_user" -- git -C "$root")
using_defaults=false
if [[ "$mode" == prepare ]]; then
    airy_config() { /usr/bin/python3 -B "$root/scripts/airy_network.py" "$1" "$config"; }
    airy_file=$(/usr/bin/python3 -B "$root/scripts/vehicle_config.py" --lidar-file < "$config")
    airy_checksum=$(sha256sum -- "$airy_file")
    airy_config check
    report INFO "Checkout: $root"
    report INFO "LiDAR: $(service_value robot_core ZKXS_LIDAR_MODEL) | IMU: $(service_value robot_core ZKXS_IMU_MODEL) | Camera: $(service_value robot_core ZKXS_CAMERA_MODEL) | Compute: $(service_value robot_core ZKXS_COMPUTE_MODEL)"
    report INFO "Type: $(service_value robot_core ZKXS_VEHICLE_TYPE) | User: $deploy_user | Vehicle: $vehicle | Gateway: $(service_value robot_core ZKXS_GATEWAY_ADDRESSES) | Port: $(service_value robot_core ZKXS_GATEWAY_PORT)"
    usb_gid=$(service_value robot_core usb_access_gid)
    [[ "$usb_gid" =~ ^[1-9][0-9]*$ ]] && getent group "$usb_gid" >/dev/null ||
        block 'ROBOT_USB_SERIAL_GID must be an existing non-root numeric host group.'
    printf 'SUBSYSTEM=="usb", ENV{DEVTYPE}=="usb_device", ATTR{bDeviceClass}!="09", GROUP="%s", MODE="0660"\n' \
        "$usb_gid" >"$generated_usb_rule"
    if cmp -s "$generated_usb_rule" "$usb_rule"; then
        report PASS "USB access rule present for Core device group $usb_gid."
    else
        report INFO "Deployment will grant Core device group $usb_gid read/write access to non-hub USB device nodes."
    fi
    if GIT_OPTIONAL_LOCKS=0 "${workspace_git[@]}" diff --quiet HEAD -- docker/zkxs.env; then
        using_defaults=true
        report WARN 'Using the default configuration file. Edit docker/zkxs.env if these values need changing.'
    fi
fi
if [[ "$check_only" == true ]]; then
    submodules=$("${workspace_git[@]}" submodule status --recursive -- model/planning/navigation2) || block 'Could not inspect the Git submodules.'
    if grep -qE '^[-+U]' <<< "$submodules"; then
        report INFO 'Deployment will initialize or update submodules to the commits pinned by this checkout.'
    fi
fi

image_inputs() {
    local role=$1
    local inputs=("$root/docker/$role/Dockerfile")
    if [[ "$role" == vision ]]; then inputs+=("$root/docker/vision/jetson-runtime.sha256"); fi
    cat "${inputs[@]}" | sha256sum | cut -d ' ' -f 1
}

core_image_issues() {
    local image=$1
    local -n issues=$2
    if [[ $(docker image inspect -f '{{index .Config.Labels "org.zkxs.nav2.source"}}' "$image") != true ]]; then
        issues+=('source-built Nav2 is required (org.zkxs.nav2.source=true)')
    fi
    if [[ $(docker image inspect -f '{{index .Config.Labels "org.zkxs.mola.dependencies"}}' "$image") != system-apt ]]; then
        issues+=('APT-managed MOLA dependencies are required (org.zkxs.mola.dependencies=system-apt)')
    fi
}

legacy_services=(
    zkxs-robot-core.service zkxs-robot-core-serial.timer
    zkxs-robot-core-usb-camera.timer zkxs-dev-robot-core-usb.timer
)
if [[ "$mode" == prepare ]]; then
    for legacy in "${legacy_services[@]}"; do
        if systemctl is-active --quiet "$legacy" || systemctl is-enabled --quiet "$legacy" 2>/dev/null; then
            block "Stop and disable the old $legacy before joint deployment."
        fi
    done
    if [[ -n "$(docker ps -q --filter label=com.docker.compose.project=zkxs-dev-robot-core)" ||
          -n "$(docker ps -q --filter label=com.docker.compose.project=zkxs-dev-vision)" ]]; then
        block 'Stop the old standalone development Compose projects before joint deployment.'
    fi
fi
build_roles=()
requires_rebuild=false
update_missing=false
for role in robot_core vision; do
    image=$(service_value "$role" image)
    desired=$(docker image inspect --format '{{.Id}}' "$image" 2>/dev/null || true)
    reasons=()
    if [[ -z "$desired" ]]; then
        reasons+=("configured image $image is missing")
        if [[ "$mode" == update ]]; then update_missing=true; fi
    else
        stamp="$runtime/.image-inputs-$role"
        if [[ -r "$stamp" && "$(<"$stamp")" != "$(image_inputs "$role")" ]]; then
            reasons+=('image build inputs have changed')
        fi
        if [[ "$role" == robot_core ]]; then core_image_issues "$image" reasons; fi
    fi
    for reason in "${reasons[@]}"; do report WARN "$role: $reason"; done
    if [[ "$build_images" == "$role" || "$build_images" == all ]]; then
        report INFO "$role image rebuild explicitly requested"
        build_roles+=("$role")
    elif ((${#reasons[@]})); then
        build_roles+=("$role")
        if [[ -n "$desired" ]]; then requires_rebuild=true; fi
    fi
done
if [[ "$requires_rebuild" == true ]]; then
    target=${build_roles[0]}
    if ((${#build_roles[@]} > 1)); then target=all; fi
    block "To rebuild the deployment images listed above, run: sudo bash scripts/deploy.sh --build-images $target"
fi
if [[ "$update_missing" == true ]]; then block 'A configured image is unavailable. Run a full deploy.'; fi
for role in "${build_roles[@]}"; do report PASS "$role image is scheduled to build"; done
if [[ "$mode" == update ]]; then
    for role in robot_core vision; do
        desired=$(docker image inspect --format '{{.Id}}' "$(service_value "$role" image)")
        container=$(compose ps --status running -q "$role")
        [[ -n "$container" ]] || block "$role is not running. Run a full deploy."
        actual_image=$(docker inspect -f '{{.Image}}' "$container")
        actual_workspace=$(docker inspect -f '{{range .Mounts}}{{if eq .Destination "/workspace/zkxs"}}{{.Source}}{{end}}{{end}}' "$container")
        [[ "$actual_image" == "$desired" && "$actual_workspace" == "$(service_value "$role" workspace)" ]] ||
            block "$role is not running on the configured image and checkout. Run a full deploy."
    done
fi
if ((${#build_roles[@]})) || [[ "$check_only" == true ]]; then
    ZKXS_PREFLIGHT_COLOR="$report_colors" python3 -B "$root/scripts/resolve_docker_sources.py" \
        "$config" "$resolved_sources" "$check_only" "${build_roles[@]}"
else
    report INFO 'Deployment images are present; no base registry access is needed.'
fi
report PASS 'Deployment preflight complete.'
if [[ "$check_only" == true ]]; then exit 0; fi
if [[ "$using_defaults" == true ]]; then
    printf '%s\n' 'Press Enter to deploy with the default configuration (Ctrl+C to cancel).' >&2
    if ! IFS= read -r confirmation || [[ -n "$confirmation" ]]; then
        block 'Deployment canceled. The default configuration was not confirmed.'
    fi
fi
"${workspace_git[@]}" submodule update --init --recursive -- model/planning/navigation2 || block 'Could not prepare the pinned Git submodules.'

units=(zkxs.service zkxs-discovery.service zkxs-nx-resources.service zkxs-robot-core-usb.service zkxs-robot-core-usb.timer)
discovery_changed=false
if [[ "$mode" == prepare ]]; then
    if ! cmp -s "$root/docker/zkxs-discovery.service" /etc/systemd/system/zkxs-discovery.service ||
       ! cmp -s "$env_file" "$runtime_env"; then
        discovery_changed=true
    fi
    install -d -m 0700 /var/backups/zkxs
    backup=$(mktemp -d /var/backups/zkxs/deploy.XXXXXX)
    paths=()
    [[ ! -r "$runtime_env" ]] || paths+=("${runtime_env#/}")
    [[ ! -r "$connect_env" ]] || paths+=(etc/zkxs/connect-runtime.env)
    [[ ! -e "$usb_rule" ]] || paths+=("${usb_rule#/}")
    [[ ! -x "$runtime/bin/nx_resource_sampler" ]] || paths+=(opt/zkxs/bin/nx_resource_sampler)
    for asset in "${runtime_assets[@]}"; do
        [[ ! -e "$runtime/$asset" ]] || paths+=("opt/zkxs/$asset")
    done
    for unit in "${units[@]}"; do
        [[ ! -e "/etc/systemd/system/$unit" ]] || paths+=("etc/systemd/system/$unit")
    done
    for role in robot_core vision; do
        [[ ! -e "$runtime/.image-inputs-$role" ]] || paths+=("opt/zkxs/.image-inputs-$role")
    done
    if ((${#paths[@]})); then tar -C / -cf "$backup/runtime.tar" "${paths[@]}"; fi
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
    if [[ -f "$backup/runtime.tar" || -f "$backup/images.txt" ]]; then
        echo "Previous settings and image tags saved in $backup"
    else
        rmdir -- "$backup"
    fi
fi

for role in "${build_roles[@]}"; do
    workspace=$(service_value "$role" workspace)
    test -r "$workspace/scripts/build-workspace.sh"
    build_args=()
    if [[ "${ZKXS_COLD_BUILD:-false}" == true ]]; then
        build_args+=(--no-cache)
    fi
    while IFS=$'\t' read -r source_role key reference; do
        if [[ "$source_role" == "$role" ]]; then build_args+=(--build-arg "$key=$reference"); fi
    done < "$resolved_sources"
    compose build "${build_args[@]}" "$role"
done
for role in robot_core vision; do
    docker image inspect "$(service_value "$role" image)" >/dev/null
done

reasons=()
core_image_issues "$(service_value robot_core image)" reasons
if ((${#reasons[@]})); then
    printf '[BLOCK] robot_core: %s\n' "${reasons[@]}" >&2
    block 'The built Core image does not meet the deployment requirements.'
fi

if [[ ! "$deploy_user" =~ ^[a-z_][a-z0-9_-]*$ || ! "$vehicle" =~ ^[A-Za-z0-9_.-]{1,64}$ ||
      "$vehicle" == . || "$vehicle" == .. ]]; then
    echo 'Invalid deployment user or vehicle ID.' >&2
    exit 2
fi
IFS=: read -r _ _ deploy_uid deploy_gid _ deploy_home _ < <(getent passwd "$deploy_user")
[[ "$deploy_uid" =~ ^[1-9][0-9]*$ && "$deploy_gid" =~ ^[0-9]+$ &&
   "$deploy_home" =~ ^/[A-Za-z0-9_./-]+$ ]] || exit 2
legacy=$(service_value robot_core ZKXS_GATEWAY_LEGACY_DIR)
connect=(bash "$root/scripts/connect.sh" --user "$deploy_user" --vehicle "$vehicle")
if [[ -z "$legacy" ]]; then
    legacy="$(service_value robot_core workspace)/maps/vehicle_gateway"
    if [[ -e "$legacy/gateway.sqlite3" || -e "$legacy/certificate.pem" ||
          -e "$legacy/private-key.pem" ]]; then
        connect+=(--legacy-dir "$legacy")
    fi
else
    connect+=(--legacy-dir "$legacy")
fi
"${connect[@]}" init
if [[ "$mode" == prepare ]]; then
    install -d -m 0755 /etc/zkxs
    runtime_tmp=$(mktemp /etc/zkxs/robot-core.XXXXXX)
    install -m 0644 "$env_file" "$runtime_tmp"
    mv -f -- "$runtime_tmp" "$runtime_env"
fi
connect_tmp=$(mktemp /etc/zkxs/connect-runtime.XXXXXX)
printf 'ZKXS_CONNECT_HOST_DIR=%s/connect/%s\nZKXS_CONNECT_UID=%s\nZKXS_CONNECT_GID=%s\n' \
    "$deploy_home" "$vehicle" "$deploy_uid" "$deploy_gid" >"$connect_tmp"
if cmp -s "$connect_tmp" "$connect_env"; then
    rm -f -- "$connect_tmp"
else
    mv -f -- "$connect_tmp" "$connect_env"
    compose config --format json >"$config"
fi

if [[ "$mode" == prepare ]]; then
    for asset in "${runtime_assets[@]}"; do
        if [[ "$root" != "$runtime" ]]; then
            install -D -m 0644 "$root/$asset" "$runtime/$asset"
        fi
    done
    install -m 0644 "$root/docker/zkxs.service" /etc/systemd/system/
    install -m 0644 "$root/docker/zkxs-discovery.service" /etc/systemd/system/
    install -m 0644 "$root/docker/zkxs-nx-resources.service" /etc/systemd/system/
    install -m 0644 "$root/docker/robot_core/deploy/"zkxs-robot-core-usb.{service,timer} /etc/systemd/system/
    bash "$runtime/scripts/connect.sh" --user "$deploy_user" --vehicle "$vehicle" install-desktop
    systemctl daemon-reload
    if ! cmp -s "$generated_usb_rule" "$usb_rule"; then
        install -D -m 0644 "$generated_usb_rule" "$usb_rule"
    fi
    udevadm control --reload-rules
    udevadm trigger --action=change --subsystem-match=usb --attr-match=idVendor --attr-nomatch=bDeviceClass=09
    udevadm settle --timeout=15
    report PASS "USB access rule loaded for Core device group $usb_gid."
    systemctl start zkxs-robot-core-usb.service zkxs-robot-core-usb.timer
fi

prepare_camera_directory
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
    if [[ "$role" == robot_core && "$actual_image" == "$desired" ]] &&
        ! docker inspect -f '{{range .Mounts}}{{println .Destination}}{{end}}' "$container" | grep -Fx /run/zkxs-camera >/dev/null; then
        # A full deploy can still be building alongside a pre-upgrade container.
        actual_image=
    fi
    if [[ "$actual_image" == "$desired" ]]; then
        compose exec -T "$role" bash /workspace/zkxs/scripts/build-workspace.sh "$role"
    elif [[ "$mode" == update ]]; then
        echo "$role is not running on the configured image. Run a full deploy." >&2
        exit 1
    else
        # The Core projects /dev read-only, so runc cannot mount a TTY console there.
        compose run -T --rm --no-deps --pull never --entrypoint /bin/bash "$role" \
            /workspace/zkxs/scripts/build-workspace.sh "$role"
    fi
done

# Read the build output directly because symlink-install uses container paths.
workspace=$(service_value robot_core workspace)
install -D -m 0755 "$workspace/build/robot_core/zkxs_vehicle_gateway/nx_resource_sampler" \
    "$runtime/bin/nx_resource_sampler.new"
mv -f -- "$runtime/bin/nx_resource_sampler.new" "$runtime/bin/nx_resource_sampler"
if [[ -f /etc/systemd/system/zkxs-nx-resources.service ]]; then
    systemctl restart zkxs-nx-resources.service
fi

if [[ "$mode" == prepare ]]; then
    for role in robot_core vision; do image_inputs "$role" >"$runtime/.image-inputs-$role"; done
    systemctl enable zkxs.service
    if [[ "$discovery_changed" == true ]] && systemctl is-active --quiet zkxs.service; then
        systemctl restart zkxs-discovery.service
    fi
    [[ "$(sha256sum -- "$airy_file")" == "$airy_checksum" ]] ||
        block 'Airy configuration changed during deployment. Check and deploy again.'
    airy_config apply
fi
echo 'Builds ready. Start business services with sudo bash scripts/start.sh.'
