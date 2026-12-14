# Shared by the checkout deployment and the installed systemd entry point.
dds_overrides=()

compose_cli() {
    local files=(--env-file "$env_file")
    [[ ! -r "$connect_env" ]] || files+=(--env-file "$connect_env")
    docker compose --project-directory "$root" "${files[@]}" "$@"
}

# Device numbers and render group vary by host. Resolve at each Compose
# invocation, including --check, without creating host files or device nodes.
camera_overlay() {
    python3 - <<'PY'
import json
import os
import stat
from pathlib import Path

core = {}
rules = []
for name in ("nvmap", "host1x-fence", "dri/renderD128", "nvgpu/igpu0/ctrl", "v4l2-nvenc"):
    try:
        info = (Path("/dev") / name).lstat()
    except FileNotFoundError:
        continue
    if not stat.S_ISCHR(info.st_mode):
        continue
    rules.append(f"c {os.major(info.st_rdev)}:{os.minor(info.st_rdev)} rw")
    if name == "dri/renderD128" and info.st_gid:
        core["group_add"] = [str(info.st_gid)]
if rules:
    core["device_cgroup_rules"] = rules
include = "/usr/src/jetson_multimedia_api/include"
libs = "/usr/lib/aarch64-linux-gnu/nvidia"
plugins = "/usr/lib/aarch64-linux-gnu/libv4l/plugins/nv"
for source, target in ((include, include), (libs, libs), (plugins, plugins), (libs, "/opt/zkxs-jetson")):
    if Path(source).is_dir():
        core.setdefault("volumes", []).append(dict(type="bind", source=source,
            target=target, read_only=True, bind=dict(create_host_path=False)))
print(json.dumps({"services": {"robot_core": core}}))
PY
}

prepare_camera_directory() {
    local user
    user=$(compose config --format json | python3 -c '
import json, sys
roles = json.load(sys.stdin)["services"]
user = roles["robot_core"]["user"]
if roles["vision"]["user"] != user:
    sys.exit("Camera socket requires matching Core and Vision UID:GID")
print(user)')
    [[ "$user" =~ ^[1-9][0-9]*:[0-9]+$ && ! -L /run/zkxs-camera ]] || return 2
    install -d -m 0700 -o "${user%:*}" -g "${user#*:}" /run/zkxs-camera
}

compose() {
    local overlay
    overlay=$(camera_overlay) || return 1
    compose_cli -f "$root/docker/robot_core/compose.yaml" -f "$root/docker/vision/compose.yaml" \
        -f "$root/docker/compose.deploy.yaml" "${dds_overrides[@]}" -f - "$@" <<<"$overlay"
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
