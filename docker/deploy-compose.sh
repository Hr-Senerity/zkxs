# Shared by the checkout deployment and the installed systemd entry point.
dds_overrides=()

# Never stop a former installation automatically. Hold any existing legacy
# locks through activation, including the systemd entry. --check creates none.
guard_legacy() {
    local units projects lock fd
    # Lexical udev ordering would apply 99-zkxs-usb.rules last.
    local old_rule=/etc/udev/rules.d/99-zkxs-usb.rules
    if [[ -e "$old_rule" || -L "$old_rule" ]]; then
        echo "[BLOCK] Back up and retire $old_rule before enabling Aether USB access." >&2
        return 2
    fi
    local -a old=(zkxs.service zkxs-discovery.service zkxs-nx-resources.service
        zkxs-robot-core.service zkxs-robot-core-usb.service zkxs-robot-core-usb.timer
        zkxs-robot-core-serial.{service,timer} zkxs-robot-core-usb-camera.{service,timer}
        zkxs-dev-robot-core-usb.{service,timer})
    for lock in /run/lock/zkxs-{deploy,activation}.lock; do
        [[ -e $lock ]] || continue
        exec {fd}<"$lock"
        flock -n "$fd" || { echo "[BLOCK] Legacy lock in use: $lock" >&2; return 2; }
    done
    units=$(systemctl list-units --no-legend --plain --state=active,activating,reloading,deactivating "${old[@]}") || return 2
    if [[ -z $units ]]; then
        # On Jammy a filtered list-unit-files returns 1 when all named files
        # are absent. Query the inventory first so a real query failure blocks.
        local inventory
        inventory=$(systemctl list-unit-files --no-legend --no-pager) || return 2
        units=$(awk -v names="${old[*]}" '
            BEGIN { n = split(names, a); for (i = 1; i <= n; ++i) old[a[i]] = 1 }
            ($1 in old) && ($2 == "enabled" || $2 == "enabled-runtime")
        ' <<<"$inventory") || return 2
    fi
    if [[ -n $units ]]; then
        echo "[BLOCK] Safely stop and disable legacy services first: $units" >&2
        return 2
    fi
    projects=$(docker ps --no-trunc --format '{{.ID}} {{.Label "com.docker.compose.project"}} {{.Mounts}}')
    local mounted
    mounted=$(docker ps -q --filter volume=/workspace/zkxs)
    if [[ -n "$mounted" ]] || grep -Eq '^[^ ]+ (zkxs|zkxs-dev-robot-core|zkxs-dev-vision|aether-dev-robot-core|aether-dev-vision) |/dev/zkxs-|/run/zkxs-' <<<"$projects"; then
        echo '[BLOCK] Old or standalone project is running. Stop it safely before using Aether OS.' >&2
        return 2
    fi
}

compose_cli() {
    local files=(--env-file "$env_file")
    [[ ! -r "$connect_env" ]] || files+=(--env-file "$connect_env")
    docker compose --project-directory "$root" "${files[@]}" "$@"
}

compose_base() {
    compose_cli -f "$root/docker/robot_core/compose.yaml" -f "$root/docker/vision/compose.yaml" \
        -f "$root/docker/compose.deploy.yaml" "${dds_overrides[@]}" "$@"
}

# The existing standalone Core command pipes this fragment into Compose.
# Resolve its actual dev model; do not add Vision to a single-role project.
camera_overlay() (
    root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)
    docker compose --project-directory "$root" --env-file "$root/docker/aether.env" \
        -f "$root/docker/robot_core/compose.yaml" -f "$root/docker/robot_core/compose.dev.yaml" \
        config --format json | python3 -B "$root/scripts/compute_backend.py" dev-overlay
)

prepare_camera_directory() {
    local user
    user=$(python3 -c '
import json, sys
roles = json.load(sys.stdin)["services"]
user = roles["robot_core"]["user"]
if roles["vision"]["user"] != user:
    sys.exit("Camera socket requires matching Core and Vision UID:GID")
print(user)')
    [[ "$user" =~ ^[1-9][0-9]*:[0-9]+$ && ! -L /run/aether-camera ]] || return 2
    install -d -m 0700 -o "${user%:*}" -g "${user#*:}" /run/aether-camera
}

deployment_overlay() {
    compose_base config --format json | python3 -B "$root/scripts/compute_backend.py" overlay
}

compose() {
    # STOP must work with incomplete installs, including an old hardware table.
    if [[ ${1:-} == stop ]]; then
        compose_base "$@"
        return
    fi
    local overlay
    overlay=$(deployment_overlay) || return 1
    compose_base -f - "$@" <<<"$overlay"
}

select_dds_mode() {
    # Resolve dotenv quoting and precedence without parsing the deployment model twice.
    dds_mode=$(compose_cli -f - config --format json <<'YAML' | python3 -c '
import json
import sys

print(json.load(sys.stdin)["services"]["dds_mode"]["environment"]["AETHER_DDS_MODE"])
'
services:
  dds_mode:
    image: scratch
    environment:
      AETHER_DDS_MODE: "${AETHER_DDS_MODE:-mixed}"
YAML
    ) || return 1
    case "$dds_mode" in
        udp) dds_overrides=() ;;
        mixed) dds_overrides=(-f "$root/docker/compose.dds-shm.yaml") ;;
        *) printf '[BLOCK] Unsupported AETHER_DDS_MODE: %s (expected udp or mixed)\n' "$dds_mode" >&2; return 2 ;;
    esac
}

check_runtime_assets() {
    local asset
    for asset in "$@"; do
        if ! cmp -s "$root/$asset" "$runtime/$asset"; then
            printf '[BLOCK] Installed runtime asset is missing or differs: %s. Run sudo bash scripts/deploy.sh.\n' "$runtime/$asset" >&2
            return 2
        fi
    done
}
