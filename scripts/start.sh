#!/usr/bin/env bash
set -euo pipefail

usage() {
    echo 'Usage: sudo bash scripts/start.sh [--stop | --reload robot_core|vision|all]'
}

if [[ $# == 1 && ( $1 == --help || $1 == -h ) ]]; then
    usage
    exit 0
fi
if (( EUID != 0 )); then
    echo "Run with sudo on the Jetson." >&2
    exit 2
fi

root=/opt/aether
entry="$root/scripts/start.sh"
# Only the public CLI owns the deploy lock. systemd runs the installed
# --runtime branch directly, including while this CLI waits for systemctl.
if [[ ${1:-} != --runtime ]]; then
    if (( $# != 0 )) && ! [[ ( $# == 1 && $1 == --stop ) ||
            ( $# == 2 && $1 == --reload && $2 =~ ^(robot_core|vision|all)$ ) ]]; then
        usage >&2
        exit 2
    fi
    exec 9>/run/lock/aether-deploy.lock
    flock 9
    if [[ ${1:-} == --stop ]]; then
        failed=0
        systemctl stop aether.service || failed=1
        # Inactive oneshots skip ExecStop. A role may still have been restarted manually.
        if [[ -r "$entry" && -r /etc/aether/robot-core.env ]]; then
            bash "$entry" --runtime stop || failed=1
        fi
        exit "$failed"
    fi
    if [[ ! -r "$entry" || ! -r "$root/scripts/deployment.py" ]]; then
        echo 'Missing guarded installation. Run sudo bash scripts/deploy.sh first.' >&2
        exit 2
    fi
    if [[ ${1:-} == --reload ]]; then
        exec bash "$entry" --runtime reload "$2"
    fi
    bash "$entry" --runtime check
    if systemctl is-active --quiet aether.service; then
        bash "$entry" --runtime start
    else
        systemctl start aether.service
    fi
    exit 0
fi

shift
mode=${1:-}
case "$mode" in
    start|stop|check) (( $# == 1 )) || exit 2 ;;
    reload) [[ $# == 2 && $2 =~ ^(robot_core|vision|all)$ ]] || exit 2 ;;
    *) exit 2 ;;
esac
env_file=/etc/aether/robot-core.env
connect_env=/etc/aether/connect-runtime.env
test -r "$env_file" || { echo "Missing $env_file. Run scripts/deploy.sh first." >&2; exit 2; }
unset AETHER_WORKTREE COMPOSE_PROJECT_NAME ROBOT_COMPOSE_PROJECT
source "$root/docker/deploy-compose.sh"
if [[ "$mode" == stop ]]; then
    failed=0
    compose stop vision || failed=1
    compose stop robot_core || failed=1
    exit "$failed"
fi

# ExecStart can run independently at boot. Never wait on the public CLI lock.
exec 8>/run/lock/aether-activation.lock
flock -n 8 || { echo 'Deployment or activation in progress.' >&2; exit 2; }
guard_legacy
select_dds_mode
test -r "$connect_env" || { echo 'Run scripts/deploy.sh to prepare the gateway identity.' >&2; exit 2; }
roles=(robot_core vision)
if [[ $mode == reload && ${2:-} != all ]]; then roles=("$2"); fi
# Use the very same backend overlay for validation and activation. Never
# regenerate the overlay between checking its rules and handing them to Docker.
overlay=$(deployment_overlay)
runtime_compose() { compose_base -f - "$@" <<<"$overlay"; }
configuration=$(runtime_compose config --format json)
guard() { /usr/bin/python3 -B "$root/scripts/deployment.py" "$@" <<<"$configuration"; }
guard check
/usr/bin/python3 -B "$root/scripts/preflight_deploy.py" --runtime "$dds_mode" "${roles[@]}" <<<"$configuration"
if [[ $mode == check ]]; then exit 0; fi

# Re-resolve file and dotenv inputs before and after changes. The backend
# separately checks the pinned overlay against the live device paths.
recheck() {
    local current
    current=$(runtime_compose config --format json)
    [[ "$current" == "$configuration" ]] || { echo '[BLOCK] Compose inputs changed during start.' >&2; return 2; }
    guard runtime "${roles[@]}"
}

# Roll back only roles touched by this invocation, never unrelated live work.
touched=()
rollback() {
    if ((${#touched[@]})); then
        compose_base stop "${touched[@]}" || echo "[BLOCK] Stop failed; inspect ${touched[*]} immediately." >&2
    fi
}
if [[ $mode == reload ]]; then
    declare -A previous
    for role in "${roles[@]}"; do
        previous[$role]=$(guard before "$role")
    done
    prepare_camera_directory <<<"$configuration"
    recheck
    touched=("${roles[@]}")
    trap rollback EXIT
    runtime_compose restart --no-deps "${roles[@]}"
    for role in "${roles[@]}"; do
        read -r id started <<<"${previous[$role]}"
        guard after "$role" "$id" "$started"
    done
else
    # Check both roles before any up. Do not let Compose transitively
    # recreate a healthy Vision when only Core's device numbers changed.
    hashes=$(runtime_compose config --hash '*')
    plan=$(guard launch "$hashes")
    trap rollback EXIT
    while read -r role action; do
        case "$action" in
            keep) continue ;;
            replace) options=(--force-recreate) ;;
            reuse) options=(--no-recreate) ;;
            start) options=() ;;
            *) exit 2 ;;
        esac
        if (( ! ${#touched[@]} )); then prepare_camera_directory <<<"$configuration"; fi
        recheck
        guard stopped "$role"
        remaining=$((60 - SECONDS))
        (( remaining > 0 )) || { echo '[BLOCK] Startup time budget exhausted.' >&2; exit 2; }
        touched=("$role" "${touched[@]}")
        runtime_compose up -d --no-deps --no-build --pull never --wait --wait-timeout "$remaining" "${options[@]}" "$role"
        guard after "$role"
    done <<<"$plan"
    for role in "${roles[@]}"; do guard after "$role"; done
fi
recheck
trap - EXIT
if [[ $mode == start ]]; then runtime_compose ps; fi
