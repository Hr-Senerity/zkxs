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
    case "$level" in
        PASS) color=32 ;;
        INFO) color=97 ;;
        WARN) color=33 ;;
        DEFAULT_ENV) level=WARN; color=31 ;;
    esac
    if [[ "$report_colors" == true && -n "$color" ]]; then
        printf '\033[%sm[%s] %s\033[0m\n' "$color" "$level" "$*"
    else
        printf '[%s] %s\n' "$level" "$*"
    fi
}
block() {
    printf '[BLOCK] %s\n' "$*" >&2
    exit 2
}

# nmcli prints either a numeric enum (e.g. "2 (disable)") or its name.
wifi_power_save_disabled() {
    case "${1%% *}" in
        2|disable) return 0 ;;
        *) return 1 ;;
    esac
}

# Keep the SSH link up. NetworkManager persists the profile, iw updates the live radio.
wifi_power_save() {
    local action=$1 active uuid type iface mode saved live found=false
    local -x LC_ALL=C
    if ! command -v nmcli >/dev/null || ! active=$(nmcli -t -f UUID,TYPE,DEVICE connection show --active); then
        report WARN 'Cannot inspect NetworkManager Wi-Fi profiles. Skipping Wi-Fi power saving.'
        return 0
    fi
    while IFS=: read -r uuid type iface; do
        [[ "$type" == 802-11-wireless || "$type" == wifi ]] || continue
        [[ -n "$uuid" && "$iface" =~ ^[[:alnum:]_][[:alnum:]_.-]{0,14}$ ]] || continue
        if ! mode=$(nmcli -g 802-11-wireless.mode connection show uuid "$uuid"); then
            report WARN "Wi-Fi $iface: cannot read connection mode."
            continue
        fi
        [[ "$mode" == infrastructure || -z "$mode" || "$mode" == -- ]] || continue
        found=true
        if ! saved=$(nmcli -g 802-11-wireless.powersave connection show uuid "$uuid"); then
            report WARN "Wi-Fi $iface: cannot read profile power saving."
            continue
        fi
        live=$(iw dev "$iface" get power_save 2>/dev/null) || live=unknown
        if [[ "$action" == check ]]; then
            if wifi_power_save_disabled "$saved" && [[ "$live" == 'Power save: off' ]]; then
                report PASS "Wi-Fi $iface: power saving disabled (profile and radio)."
            else
                report INFO "Wi-Fi $iface: profile=$saved, radio=$live. Full deployment will disable power saving."
                if [[ "$live" == unknown ]]; then
                    report WARN "Wi-Fi $iface: cannot verify live power saving. Check iw and driver support."
                fi
            fi
            continue
        fi
        if [[ $(nmcli -g GENERAL.CON-UUID device show "$iface") != "$uuid" ]]; then
            report WARN "Wi-Fi $iface: connection changed. Skipping power saving."
            continue
        fi
        if ! wifi_power_save_disabled "$saved"; then
            if ! nmcli connection modify uuid "$uuid" 802-11-wireless.powersave 2 ||
               ! saved=$(nmcli -g 802-11-wireless.powersave connection show uuid "$uuid") ||
               ! wifi_power_save_disabled "$saved"; then
                report WARN "Wi-Fi $iface: could not persist the power saving setting."
                continue
            fi
        fi
        if [[ "$live" != 'Power save: off' ]]; then
            if ! command -v iw >/dev/null || ! iw dev "$iface" set power_save off ||
               [[ $(iw dev "$iface" get power_save 2>/dev/null) != 'Power save: off' ]]; then
                report WARN "Wi-Fi $iface: profile saved, live setting unconfirmed. Check iw and driver support."
                continue
            fi
        fi
        report PASS "Wi-Fi $iface: power saving disabled (profile and radio)."
    done <<< "$active"
    if [[ "$found" == false ]]; then report INFO 'No active Wi-Fi client profile to configure.'; fi
}

for tool in uname python3 docker systemctl ip ss flock git runuser; do
    command -v "$tool" >/dev/null || block "Required dependency missing: $tool"
done
if [[ "$mode" == prepare ]]; then
    command -v udevadm >/dev/null || block 'Required dependency missing: udevadm'
fi
(( EUID == 0 )) || block 'Run deployment as root.'
/usr/bin/python3 -B -c 'import yaml' || block 'Install python3-yaml on the host.'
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

# The project identity is pinned by the dotenv, never by the invoking shell.
unset COMPOSE_PROJECT_NAME ROBOT_COMPOSE_PROJECT
source "$root/docker/deploy-compose.sh"

runtime_assets=(
    config/fastdds/profiles.xml config/fastdds/shm/profiles.xml
    scripts/start.sh docker/deploy-compose.sh docker/compose.deploy.yaml docker/compose.dds-shm.yaml
    docker/robot_core/compose.yaml docker/vision/compose.yaml
    docker/robot_core/deploy/project-usb-devices.sh
    scripts/compute_backend.py scripts/jetson_vic.py
    scripts/deployment.py scripts/vehicle_identity.py scripts/connect.sh scripts/connect_identity.py scripts/preflight_deploy.py scripts/vehicle_config.py
    model/connect/zkxs_vehicle_gateway/scripts/publish_discovery.sh
    model/connect/zkxs_vehicle_gateway/scripts/publish_bound_addresses.py
)
if [[ "$mode" == update ]]; then
    check_runtime_assets "${runtime_assets[@]}"
    cmp -s "$root/docker/zkxs.service" /etc/systemd/system/zkxs.service ||
        block 'Installed zkxs.service differs. Run sudo bash scripts/deploy.sh.'
fi

config=$(mktemp)
generated_env=$(mktemp)
resolved_sources=$(mktemp)
generated_usb_rule=$(mktemp)
target_connect=$(mktemp)
old_config=$(mktemp)
build_config=$(mktemp)
installed_connect=$connect_env
batch=$(cat /proc/sys/kernel/random/uuid)
transaction=false
state() { /usr/bin/python3 -B "$root/scripts/deployment.py" "$@" <"$config"; }
stage() { state stage "$batch" "$1"; }
cleanup() {
    local rc=$?
    trap - INT TERM HUP
    if [[ $transaction == true ]]; then
        state fail "$batch" "$rc" || true
        echo '[BLOCK] Deployment interrupted. Start disabled; repair and rerun sudo bash scripts/deploy.sh.' >&2
    fi
    rm -f -- "$config" "$generated_env" "$resolved_sources" "$generated_usb_rule" "$target_connect" "$old_config" "$build_config"
    exit "$rc"
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
trap 'exit 129' HUP
# Always resolve the current template, even for --update.
env_file=$generated_env
[[ "$root" != *$'\n'* && "$root" != *$'\r'* ]] || block 'The checkout path must fit on one line.'
cat -- "$settings" >"$env_file"
printf "\nZKXS_WORKTREE='%s'\n" "${root//\'/\\\'}" >>"$env_file"
installed_model() (
    root=${1:-$runtime}
    env_file=$runtime_env
    connect_env=$installed_connect
    unset ZKXS_WORKTREE COMPOSE_PROJECT_NAME ROBOT_COMPOSE_PROJECT
    if [[ ${2:-} == previous && $mode != update ]]; then
        # Keep the checkout's Compose helpers, already sourced by deploy.sh.
        # Read only the previous files/dotenv: old helpers may predate compose_base
        # or require a backend that is no longer installed.
        select_dds_mode
        compose_base config --format json
    else
        source "$root/docker/deploy-compose.sh"
        select_dds_mode
        compose config --format json
    fi
)
previous=
if [[ -r "$runtime_env" ]]; then
    # An interrupted first installation may have written the environment
    # before copying Compose assets. Resolve the old project using the same
    # installed dotenv, never the new template, in that recovery case.
    if [[ ! -s "$runtime/docker/deploy-compose.sh" || ! -s "$runtime/docker/robot_core/compose.yaml" ||
          ! -s "$runtime/docker/vision/compose.yaml" || ! -s "$runtime/docker/compose.deploy.yaml" ||
          ! -s "$runtime/docker/compose.dds-shm.yaml" ]]; then
        installed_model "$root" previous >"$old_config"
    else
        installed_model "$runtime" previous >"$old_config"
    fi
    previous=$(/usr/bin/python3 -B "$root/scripts/deployment.py" old <"$old_config")
elif [[ $mode == update ]]; then
    block 'Run a full deploy before using --update.'
fi
connect_env=$target_connect
export ZKXS_WORKTREE="$root"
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
state bootstrap >"$target_connect"
compose config --format json >"$config" || block 'Cannot resolve the target vehicle identity.'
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
elif key in ("image", "platform"):
    value = service[key]
elif key == "usb_access_gid":
    # The first supplemental group is ROBOT_USB_SERIAL_GID in Core Compose.
    value = service["group_add"][0]
else:
    value = service["environment"][key]
print(value)
' "$config" "$1" "$2"
}

deploy_user=$(service_value robot_core ZKXS_DEPLOY_USER)
workspace_git=(runuser -u "$deploy_user" -- git -C "$root")
using_defaults=false
if [[ "$mode" == prepare ]] && GIT_OPTIONAL_LOCKS=0 "${workspace_git[@]}" diff --quiet HEAD -- docker/zkxs.env; then
    using_defaults=true
    report DEFAULT_ENV 'Using the default configuration file. Edit docker/zkxs.env if these values need changing.'
fi
if [[ "$check_only" == true ]]; then wifi_power_save check; fi

backend() { /usr/bin/python3 -B "$root/scripts/compute_backend.py" "$@" <"$config"; }
vic_required=$(backend required)
if [[ "$vic_required" == on ]]; then
    if [[ "$check_only" == true ]]; then
        backend check
    elif [[ "$mode" == update ]]; then
        backend update
    fi
else
    report INFO 'Selected platform/camera does not require an NV12 writer.'
fi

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

vehicle=$(service_value robot_core ZKXS_VEHICLE_ID)
if [[ "$mode" == prepare ]]; then
    lidar_config() { /usr/bin/python3 -B "$root/scripts/lidar_network.py" "$1" "$config"; }
    lidar_file=$(/usr/bin/python3 -B "$root/scripts/vehicle_config.py" --lidar-file < "$config")
    lidar_checksum=$(sha256sum -- "$lidar_file")
    lidar_config check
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
fi
if [[ "$check_only" == true ]]; then
    submodules=$("${workspace_git[@]}" submodule status --recursive -- model/planning/navigation2) || block 'Could not inspect the Git submodules.'
    if grep -qE '^[-+U]' <<< "$submodules"; then
        report INFO 'Deployment will initialize or update submodules to the commits pinned by this checkout.'
    fi
fi

image_inputs() { backend image-inputs "$1"; }

core_image_issues() {
    local image=$1
    local -n issues=$2
    if [[ $(docker image inspect -f '{{index .Config.Labels "org.zkxs.nav2.source"}}' "$image") != true ]]; then
        issues+=('source-built Nav2 is required (org.zkxs.nav2.source=true)')
    fi
    if [[ $(docker image inspect -f '{{index .Config.Labels "org.zkxs.mola.dependencies"}}' "$image") != system-apt ]]; then
        issues+=('APT-managed MOLA dependencies are required (org.zkxs.mola.dependencies=system-apt)')
    fi
    if [[ $(docker image inspect -f '{{index .Config.Labels "org.zkxs.foxglove.source"}}' "$image") != colcon-v1 ]]; then
        issues+=('Core must support the workspace-built read-only Foxglove bridge (org.zkxs.foxglove.source=colcon-v1)')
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
        platform=$(service_value "$role" platform)
        if [[ "$(docker image inspect --format '{{.Os}}/{{.Architecture}}' "$image")" != "$platform" ]]; then
            reasons+=("configured image $image does not target $platform")
        fi
        stamp="$runtime/.image-inputs-$role"
        fingerprint=$(image_inputs "$role")
        if [[ -r "$stamp" && "$(<"$stamp")" != "$fingerprint" ]]; then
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
expected=$(state snapshot)
if [[ -s "$old_config" ]]; then
    python3 -c 'import json,sys
if json.load(open(sys.argv[1]))["name"] != json.load(open(sys.argv[2]))["name"]:
    sys.exit("Compose project changed; retire the previous project explicitly before switching.")' "$old_config" "$config"
else
    cp "$config" "$old_config"
fi
# Use the deployed DDS mount location when comparing long-lived containers.
for role in robot_core vision; do
    state report "$role"
done
if [[ "$mode" == update ]]; then
    cmp -s "$target_connect" "$installed_connect" || block 'Connection settings changed. Run a full deploy.'
    state check
    /usr/bin/python3 -B "$root/scripts/deployment.py" check <"$old_config"
    for role in robot_core vision; do
        /usr/bin/python3 -B "$root/scripts/deployment.py" before "$role" <"$old_config" >/dev/null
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
units=(zkxs.service zkxs-discovery.service zkxs-nx-resources.service zkxs-robot-core-usb.service zkxs-robot-core-usb.timer)
if [[ "$mode" == prepare ]]; then
    install -d -m 0700 /var/backups/zkxs
    backup=$(mktemp -d /var/backups/zkxs/deploy.XXXXXX)
    paths=()
    [[ ! -f "$runtime/docker/deploy.sh" ]] || paths+=(opt/zkxs/docker/deploy.sh)
    [[ ! -r "$runtime_env" ]] || paths+=("${runtime_env#/}")
    [[ ! -r "$installed_connect" ]] || paths+=(etc/zkxs/connect-runtime.env)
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
    if [[ "$role" == robot_core ]]; then
        ROBOT_CORE_IMAGE="zkxs/deploy-$role:$batch" compose build "${build_args[@]}" "$role"
    else
        ROBOT_VISION_IMAGE="zkxs/deploy-$role:$batch" compose build "${build_args[@]}" "$role"
    fi
done
declare -A candidate
for role in robot_core vision; do candidate[$role]=$(service_value "$role" image); done
for role in "${build_roles[@]}"; do candidate[$role]="zkxs/deploy-$role:$batch"; done
for role in robot_core vision; do
    docker image inspect "${candidate[$role]}" >/dev/null
done

reasons=()
backend images "${candidate[robot_core]}" "${candidate[vision]}"
core_image_issues "${candidate[robot_core]}" reasons
if ((${#reasons[@]})); then
    printf '[BLOCK] robot_core: %s\n' "${reasons[@]}" >&2
    block 'The built Core image does not meet the deployment requirements.'
fi

if [[ ! "$deploy_user" =~ ^[a-z_][a-z0-9_-]*$ || ! "$vehicle" =~ ^[A-Za-z0-9_.-]{1,64}$ ||
      "$vehicle" == . || "$vehicle" == .. ]]; then
    echo 'Invalid deployment user or vehicle ID.' >&2
    exit 2
fi
# Serialize against boot-time ExecStart independently of the public CLI.
exec 8>/run/lock/zkxs-activation.lock
flock 8
old_state() { /usr/bin/python3 -B "$root/scripts/deployment.py" "$@" <"$old_config"; }
maintenance() {
    local active rc answer
    active=$(old_state active)
    [[ -n "$active" ]] || return 0
    [[ "$active" != vision ]] || block 'Vision without a running Core: verify shutdown and stop it before deployment.'
    if timeout 15 docker exec -i "$active" bash -ec \
        'source /opt/ros/jazzy/setup.bash; source /workspace/zkxs/install/robot_core/setup.bash; exec python3 -B - maintenance' \
        <"$root/scripts/deployment.py"; then
        return 0
    else
        rc=$?
    fi
    [[ "$rc" == 75 && -t 0 ]] || block 'Cannot confirm a stopped vehicle and idle Task. No deployment changes applied.'
    echo 'No chassis publisher. Physically verify standstill and disabled drive. Type STANDSTILL to confirm:' >&2
    IFS= read -r answer && [[ $answer == STANDSTILL ]] || block 'Standstill not confirmed.'
    # Recheck Task after the interactive pause.
    timeout 15 docker exec -i "$active" bash -ec \
        'source /opt/ros/jazzy/setup.bash; source /workspace/zkxs/install/robot_core/setup.bash; exec python3 -B - maintenance' \
        <"$root/scripts/deployment.py" || [[ $? == 75 ]] || block 'Vehicle state changed.'
}
[[ "$(state snapshot)" == "$expected" ]] || block 'Configuration changed during image preparation.'
revision=$("${workspace_git[@]}" rev-parse HEAD)
maintenance
# A durable systemd override protects even a legacy ExecStart after power loss.
# Guard the installed CLI too. The stop branch still uses the old Compose
# assets and dotenv, without requiring a receipt or the new Python helper.
if [[ "$root" != "$runtime" && ( -f "$runtime/scripts/start.sh" || -f "$runtime/docker/deploy.sh" ) ]]; then
    install -d -m 0755 "$runtime/scripts"
    guarded=$(mktemp "$runtime/scripts/.start.XXXXXX")
    install -m 0644 "$root/scripts/start.sh" "$guarded"
    mv -fT "$guarded" "$runtime/scripts/start.sh"
    sync -f "$runtime/scripts/start.sh"
fi
# Older units and active CLI wrappers could call docker/deploy.sh directly.
# Keep only their stop verb until the systemd unit has been replaced.
legacy_entry="$runtime/docker/deploy.sh"
if [[ -f "$legacy_entry" ]]; then
    guarded=$(mktemp "$runtime/docker/.stop.XXXXXX")
    cat >"$guarded" <<'SH'
#!/usr/bin/env bash
[[ ${1:-} == stop ]] || exit 2
exec bash /opt/zkxs/scripts/start.sh --runtime stop
SH
    mv -fT "$guarded" "$legacy_entry"
    sync -f "$legacy_entry"
fi
gate=/etc/systemd/system/zkxs.service.d/90-zkxs-deploy.conf
install -d -m 0755 "${gate%/*}"
tmp_gate=$(mktemp "${gate%/*}/.gate.XXXXXX")
printf '[Service]\nExecStart=\nExecStart=/bin/false\n' >"$tmp_gate"
mv -fT "$tmp_gate" "$gate"
sync -f "$gate"
systemctl daemon-reload
state begin "$previous" "$batch" "$revision"
transaction=true
if systemctl is-active --quiet zkxs.service; then systemctl stop zkxs.service; fi
if [[ -n "$(old_state active)" ]]; then
    old_state compile-model >"$build_config"
    docker compose -f "$build_config" stop vision
    docker compose -f "$build_config" stop robot_core
fi
for role in robot_core vision; do old_state stopped "$role"; done
stage dependencies
"${workspace_git[@]}" submodule update --init --recursive -- model/planning/navigation2 || block 'Could not prepare the pinned Git submodules.'
for role in "${build_roles[@]}"; do
    docker tag "zkxs/deploy-$role:$batch" "$(service_value "$role" image)"
done
if [[ "$vic_required" == on && "$mode" == prepare ]]; then
    # Only a confirmed full deployment may install host packages.
    backend prepare
    compose config --format json >"$config" || block 'Failed to refresh VIC mounts.'
    expected=$(state refresh-vic "$expected")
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
# Use a one-shot container from the validated target, never exec a running service.
# Recheck selection after installing prerequisites. Only VIC mounts may appear.
[[ "$(state snapshot)" == "$expected" ]] || block 'Deployment inputs changed during preparation.'
state build "$batch"
state compile-model >"$build_config"
for role in robot_core vision; do
    stage "$role"
    docker compose -f "$build_config" run -T --rm --no-deps --pull never --entrypoint /bin/bash "$role" \
        /workspace/zkxs/scripts/build-workspace.sh "$role" "$vic_required" "$batch"
    state verified "$batch" "$role"
done
stage verification
compose config --format json >"$config"
[[ "$(state snapshot)" == "$expected" ]] || block 'Configuration changed during deployment.'
/usr/bin/python3 -B "$root/scripts/preflight_deploy.py" --runtime "$dds_mode" <"$config"
for role in robot_core vision; do state verified "$batch" "$role"; done
stage identity
"${connect[@]}" init
if [[ "$mode" == prepare ]]; then
    install -d -m 0755 /etc/zkxs
    runtime_tmp=$(mktemp /etc/zkxs/robot-core.XXXXXX)
    install -m 0644 "$env_file" "$runtime_tmp"
    mv -f -- "$runtime_tmp" "$runtime_env"
fi
connect_env=$installed_connect
connect_tmp=$(mktemp /etc/zkxs/connect-runtime.XXXXXX)
install -m 0600 "$target_connect" "$connect_tmp"
mv -fT "$connect_tmp" "$connect_env"
stage runtime
if [[ "$mode" == prepare ]]; then
    for asset in "${runtime_assets[@]}"; do
        if [[ "$root" != "$runtime" ]]; then
            install -D -m 0644 "$root/$asset" "$runtime/$asset.new"
            mv -fT "$runtime/$asset.new" "$runtime/$asset"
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

stage resources
# Read the build output directly because symlink-install uses container paths.
workspace=$(service_value robot_core workspace)
install -D -m 0755 "$workspace/build/robot_core/zkxs_vehicle_gateway/nx_resource_sampler" \
    "$runtime/bin/nx_resource_sampler.new"
mv -f -- "$runtime/bin/nx_resource_sampler.new" "$runtime/bin/nx_resource_sampler"
if [[ -f /etc/systemd/system/zkxs-nx-resources.service ]]; then
    systemctl restart zkxs-nx-resources.service
fi

if [[ "$mode" == prepare ]]; then
    for role in robot_core vision; do
        fingerprint=$(image_inputs "$role")
        printf '%s\n' "$fingerprint" >"$runtime/.image-inputs-$role"
    done
    stage network
    wifi_power_save apply
    systemctl enable zkxs.service
    [[ "$(sha256sum -- "$lidar_file")" == "$lidar_checksum" ]] ||
        block 'LiDAR configuration changed during deployment. Check and deploy again.'
    lidar_config apply
fi
stage activation
installed_model >"$config"
check_runtime_assets "${runtime_assets[@]}"
cmp -s "$root/docker/zkxs.service" /etc/systemd/system/zkxs.service
/usr/bin/python3 -B "$runtime/scripts/preflight_deploy.py" --runtime "$dds_mode" <"$config"
# The installed entry now checks DEPLOYING independently of the old unit.
unlink "$gate"
systemctl daemon-reload
systemctl show -p ExecStart --value zkxs.service | grep -Fq '/opt/zkxs/scripts/start.sh --runtime start'
if [[ -f "$legacy_entry" ]]; then unlink "$legacy_entry"; fi
state success "$batch"
transaction=false
echo 'Builds ready. Start business services with sudo bash scripts/start.sh.'
