#!/usr/bin/env bash
set -eo pipefail

role=${1:?Usage: build-workspace.sh robot_core or vision}
case "$role" in robot_core|vision) ;; *) exit 2 ;; esac
cd /workspace/zkxs
source /opt/ros/jazzy/setup.bash
export COLCON_DEFAULTS_FILE="$PWD/docker/$role/colcon-defaults.yaml"
export CMAKE_BUILD_PARALLEL_LEVEL=${CMAKE_BUILD_PARALLEL_LEVEL:-2}
colcon build --parallel-workers "${COLCON_PARALLEL_WORKERS:-2}"
if [[ "$role" == robot_core ]]; then
    # The core launch starts the gateway before any localization business is requested.
    # Build the pinned native overlay during deployment so a later business start can find it.
    bash docker/robot_core/build-mola.sh
fi
test -r "install/$role/setup.bash"
test -r "install/$role/track_launch/share/track_launch/$role/$role.launch.py"
# Preserve the retired package for rollback and remove it from active discovery.
legacy="zkxs_${role}_bringup"
prefix="install/$role/$legacy"
if [[ -d "$prefix" && ! -L "$prefix" ]]; then
    retired=$(mktemp -d "$PWD/build/$role/retired-bringup.XXXXXX")
    mv -- "$prefix" "$retired/"
    echo "Retired $legacy setup saved in $retired"
fi
