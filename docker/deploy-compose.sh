# Shared by the checkout deployment and the installed systemd entry point.
dds_overrides=()

compose_cli() {
    local files=(--env-file "$env_file")
    [[ ! -r "$connect_env" ]] || files+=(--env-file "$connect_env")
    docker compose --project-directory "$root" "${files[@]}" "$@"
}

compose() {
    compose_cli -f "$root/docker/robot_core/compose.yaml" -f "$root/docker/vision/compose.yaml" \
        -f "$root/docker/compose.deploy.yaml" "${dds_overrides[@]}" "$@"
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
