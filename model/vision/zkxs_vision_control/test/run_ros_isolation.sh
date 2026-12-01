#!/usr/bin/env bash
set -eo pipefail

vision_setup=$(realpath "${1:?pass the Vision setup.bash}")
core_setup=$(realpath "${2:?pass the exact Task/Core setup.bash}")
fixture_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
trial=$(mktemp -d)
echo "Evidence: $trial"
export ROS_DOMAIN_ID=${P2_TEST_DOMAIN_ID:-227}
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
unset FASTRTPS_DEFAULT_PROFILES_FILE

launch_vision() {
    source "$vision_setup"
    export ZKXS_VEHICLE_ID=p2-isolated-vision ZKXS_APRILTAG_SIDE_M=0.16 ZKXS_QR_SIDE_M=0.0
    exec ros2 launch "$(ros2 pkg prefix --share track_launch)/vision/vision.launch.py"
}

launch_arbiter() {
    source "$core_setup"
    prefix=$(ros2 pkg prefix zkxs_velocity_arbiter)
    exec "$prefix/lib/zkxs_velocity_arbiter/velocity_arbiter_node" --ros-args \
        --params-file "$prefix/share/zkxs_velocity_arbiter/config/velocity_arbiter.yaml"
}

launch_task() {
    source "$core_setup"
    prefix=$(ros2 pkg prefix zkxs_task_executor)
    exec "$prefix/lib/zkxs_task_executor/task_executor_node" --ros-args \
        -p vehicle_id:=p2-isolated-vision -p state_file:="$trial/task.cbor"
}

launch_vision >"$trial/vision.log" 2>&1 &
vision_pid=$!
launch_arbiter >"$trial/arbiter.log" 2>&1 &
arbiter_pid=$!
launch_task >"$trial/task.log" 2>&1 &
task_pid=$!
cleanup() {
    kill -TERM "$vision_pid" "$arbiter_pid" "$task_pid" 2>/dev/null || true
    wait "$vision_pid" "$arbiter_pid" "$task_pid" 2>/dev/null || true
}
trap cleanup EXIT

source "$core_setup"
P2_VISION_LAUNCH_PID="$vision_pid" python3 -u "$fixture_dir/ros_isolation.py" | tee "$trial/verify.log"
