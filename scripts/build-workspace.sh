#!/usr/bin/env bash
set -eo pipefail

role=${1:?Usage: build-workspace.sh robot_core or vision}
case "$role" in robot_core|vision) ;; *) exit 2 ;; esac
cd /workspace/zkxs
source /opt/ros/jazzy/setup.bash
export COLCON_DEFAULTS_FILE="$PWD/docker/$role/colcon-defaults.yaml"
export CMAKE_BUILD_PARALLEL_LEVEL=${CMAKE_BUILD_PARALLEL_LEVEL:-2}
colcon build --parallel-workers "${COLCON_PARALLEL_WORKERS:-2}"
test -r "install/$role/setup.bash"
test -r "install/$role/track_launch/share/track_launch/$role/$role.launch.py"
