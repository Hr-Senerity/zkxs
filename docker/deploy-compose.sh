# Shared by the checkout deployment and the installed systemd entry point.
dds_overrides=()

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
    docker compose --project-directory "$root" --env-file "$root/docker/zkxs.env" \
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
    [[ "$user" =~ ^[1-9][0-9]*:[0-9]+$ && ! -L /run/zkxs-camera ]] || return 2
    install -d -m 0700 -o "${user%:*}" -g "${user#*:}" /run/zkxs-camera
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

print(json.load(sys.stdin)["services"]["dds_mode"]["environment"]["ZKXS_DDS_MODE"])
'
services:
  dds_mode:
    image: scratch
    environment:
      ZKXS_DDS_MODE: "${ZKXS_DDS_MODE:-mixed}"
YAML
    ) || return 1
    case "$dds_mode" in
        udp) dds_overrides=() ;;
        mixed) dds_overrides=(-f "$root/docker/compose.dds-shm.yaml") ;;
        *) printf '[BLOCK] Unsupported ZKXS_DDS_MODE: %s (expected udp or mixed)\n' "$dds_mode" >&2; return 2 ;;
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
