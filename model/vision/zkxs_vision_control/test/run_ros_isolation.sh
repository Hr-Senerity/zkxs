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
    export ZKXS_VEHICLE_ID=p2-isolated-vision
    # Use the installed algorithm parameters in every case. Only override the vehicle list.
    if [[ -v P0_TEST_IDS || ${P2_COLOR_INPUT:-raw} == nv12 ]]; then
        local index="$trial/share/ament_index/resource_index/packages"
        mkdir -p "$index" "$trial/share/track_launch"
        touch "$index/track_launch"
        cp -rL "$(ros2 pkg prefix --share track_launch)/robot_core" "$trial/share/track_launch/"
        cp -rL "$(ros2 pkg prefix --share track_launch)/vision" "$trial/share/track_launch/"
        if [[ -v P0_TEST_IDS ]]; then
            printf 'vision:\n  allowed_features: %s\n' "$P0_TEST_IDS" \
                > "$trial/share/track_launch/vision/config/capabilities.yaml"
        fi
        if [[ ${P2_COLOR_INPUT:-raw} == nv12 ]]; then
            local pkg=zkxs_vision_control
            mkdir -p "$trial/lib/$pkg"
            touch "$index/$pkg"
            ln -s "$(ros2 pkg prefix --share "$pkg")" "$trial/share/$pkg"
            ln -s "$test_dir/test_nv12_runtime" "$trial/lib/$pkg/vision_control_node"
            local config="$trial/share/track_launch/robot_core/config/devices/orbbec.yaml"
            sed -i -e 's/enable_nv12_pool:.*/enable_nv12_pool: true/' \
                -e "s|nv12_socket:.*|nv12_socket: $trial/pool.sock|" "$config"
        fi
        export AMENT_PREFIX_PATH="$trial:$AMENT_PREFIX_PATH"
    fi
    if [[ ${P2_COLOR_INPUT:-raw} == nv12 ]]; then
        exec setsid ros2 launch track_launch vision.launch.py
    fi
    exec setsid ros2 launch track_launch vision.launch.py "color_input:=${P2_COLOR_INPUT:-raw}"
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

source_pid=
if [[ ${P2_COLOR_INPUT:-raw} == nv12 ]]; then
    test_dir=$(realpath "${NV12_TEST_DIR:?set NV12_TEST_DIR to the Vision test build directory}")
    test -x "$test_dir/test_nv12_source" && test -x "$test_dir/test_nv12_runtime" || {
        echo "Build Vision with BUILD_TESTING=ON first" >&2
        exit 2
    }
    (source "$vision_setup"; exec "$test_dir/test_nv12_source" "$trial/pool.sock") \
        >"$trial/source.log" 2>&1 &
    source_pid=$!
fi
launch_vision >"$trial/vision.log" 2>&1 &
vision_pid=$!
launch_arbiter >"$trial/arbiter.log" 2>&1 &
arbiter_pid=$!
launch_task >"$trial/task.log" 2>&1 &
task_pid=$!
cleanup() {
    if [[ -n $source_pid ]]; then kill -TERM "$source_pid" 2>/dev/null || true; fi
    # The launcher can exit before its child when an assertion fails.
    kill -TERM -- "-$vision_pid" 2>/dev/null || kill -TERM "$vision_pid" 2>/dev/null || true
    kill -TERM "$arbiter_pid" "$task_pid" 2>/dev/null || true
    if [[ -n $source_pid ]]; then wait "$source_pid" 2>/dev/null || true; fi
    wait "$vision_pid" "$arbiter_pid" "$task_pid" 2>/dev/null || true
}
trap cleanup EXIT

if [[ ${P2_COLOR_INPUT:-raw} == nv12 ]]; then source "$vision_setup"; fi
source "$core_setup"
P2_VISION_LAUNCH_PID="$vision_pid" python3 -u "$fixture_dir/ros_isolation.py" | tee "$trial/verify.log"
