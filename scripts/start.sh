#!/usr/bin/env bash
set -euo pipefail

if (( EUID != 0 )); then
    echo "Run with sudo on the Jetson." >&2
    exit 2
fi
if (( $# > 0 )) && [[ "$1" != --reload ]]; then
    echo "Usage: sudo bash scripts/start.sh [--reload robot_core|vision|all]" >&2
    exit 2
fi
if (( $# != 0 && $# != 2 )) || [[ ! "${2:-all}" =~ ^(robot_core|vision|all)$ ]]; then
    exit 2
fi
exec 9>/run/lock/zkxs-deploy.lock
flock 9
systemctl start zkxs.service
# Also reconcile an already-active oneshot after preparing a new image.
bash /opt/zkxs/docker/deploy.sh start
if (( $# == 2 )); then
    bash /opt/zkxs/docker/deploy.sh reload "$2"
    bash /opt/zkxs/docker/deploy.sh start
fi
