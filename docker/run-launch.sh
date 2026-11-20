#!/usr/bin/env bash
set -eo pipefail

service=${1:?Service name required}
case "$service" in
    robot_core|vision) ;;
    *) echo "Unknown service: $service" >&2; exit 2 ;;
esac

source /opt/ros/jazzy/setup.bash
setup="install/$service/setup.bash"
if [[ ! -r "$setup" ]]; then
    echo "$PWD/$setup is missing; build the mounted workspace with its colcon defaults." >&2
    exit 1
fi
source "$setup"
share=$(ros2 pkg prefix --share track_launch)
entry="$share/$service/$service.launch.py"
test -r "$entry"
echo "Starting track_launch $service/$service.launch.py"
exec ros2 launch "$entry"
