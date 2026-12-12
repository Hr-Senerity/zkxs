#!/usr/bin/env bash
set -euo pipefail

root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)
env_file=/etc/zkxs/robot-core.env
connect_env=/etc/zkxs/connect-runtime.env
mode=${1:-install}

case "$mode" in
    install) exec bash "$root/scripts/deploy.sh" ;;
    --build) exec bash "$root/scripts/deploy.sh" --build-images all ;;
    -h|--help) echo 'Use scripts/deploy.sh and scripts/start.sh on the Jetson.'; exit ;;
    start|stop|reload) ;;
    *) exit 2 ;;
esac
(( EUID == 0 )) && test -r "$env_file"
source "$root/docker/deploy-compose.sh"
if [[ "$mode" != stop ]]; then
    select_dds_mode
    compose config --format json | /usr/bin/python3 -B "$root/scripts/preflight_deploy.py" --runtime "$dds_mode"
fi

case "$mode" in
    start)
        test -r "$connect_env" || { echo 'Run scripts/deploy.sh to prepare the gateway identity.' >&2; exit 2; }
        compose config --format json | python3 -c '
import json, pathlib, sys
config = json.load(sys.stdin)
for role in ("robot_core", "vision"):
    service = config["services"][role]
    dds_root = pathlib.Path(next(v["source"] for v in service["volumes"]
                                 if v["target"] == "/etc/zkxs/fastdds"))
    profile = pathlib.Path(service["environment"]["FASTRTPS_DEFAULT_PROFILES_FILE"])
    host_profile = dds_root / profile.relative_to("/etc/zkxs/fastdds")
    if not host_profile.is_file():
        sys.exit(f"Missing Fast DDS profile for {role}: {host_profile}")
    mount = next(v["source"] for v in config["services"][role]["volumes"]
                 if v["target"] == "/workspace/zkxs")
    prefix = pathlib.Path(mount) / "install" / role
    package = service["labels"]["org.zkxs.launch-package"]
    for asset in ("setup.bash", f"{package}/share/{package}/{role}/{role}.launch.py"):
        # A symlink-install target may only resolve inside the container.
        path = prefix / asset
        if not (path.is_file() or path.is_symlink()):
            sys.exit(f"Build {role} with scripts/deploy.sh before starting: {prefix / asset}")
'
        compose up -d --no-build --pull never --wait --wait-timeout 60 robot_core vision
        compose ps
        ;;
    stop)
        failed=0
        compose stop vision || failed=1
        compose stop robot_core || failed=1
        exit "$failed"
        ;;
    reload)
        case "${2:-}" in
            robot_core|vision) compose restart --no-deps "$2" ;;
            all) compose restart --no-deps robot_core vision ;;
            *) exit 2 ;;
        esac
        ;;
esac
