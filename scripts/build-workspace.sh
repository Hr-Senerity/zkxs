#!/usr/bin/env bash
set -eo pipefail

role=${1:?Usage: build-workspace.sh robot_core or vision}
case "$role" in robot_core|vision) ;; *) exit 2 ;; esac
cd /workspace/zkxs
source /opt/ros/jazzy/setup.bash
export COLCON_DEFAULTS_FILE="$PWD/docker/$role/colcon-defaults.yaml"
export CMAKE_BUILD_PARALLEL_LEVEL=${CMAKE_BUILD_PARALLEL_LEVEL:-2}
paths=()
cmake_options=()
if [[ "$role" == robot_core ]]; then
    orbbec=model/drivers/OrbbecSDK_ROS2
    pin=$(git ls-tree HEAD -- "$orbbec" | awk '{print $3}')
    test -n "$pin" && test "$(git -C "$orbbec" rev-parse --verify HEAD)" = "$pin"
    overlay="$PWD/build/robot_core/_p1_orbbec"
    patch="$PWD/docker/robot_core/orbbec-p1-rgb.patch"
    source_id="$pin:$(sha256sum "$patch" | cut -d ' ' -f 1)"
    if [[ ! -r "$overlay/.source-id" || "$(<"$overlay/.source-id")" != "$source_id" ]]; then
        mkdir -p "$(dirname "$overlay")"
        stage=$(mktemp -d "$(dirname "$overlay")/_p1_orbbec.XXXXXX")
        trap 'rm -rf -- "$stage"' EXIT
        git -C "$orbbec" archive "$pin" | tar -xf - -C "$stage"
        (cd "$stage"; GIT_CEILING_DIRECTORIES="$(dirname "$overlay")" git apply --no-index "$patch")
        printf '%s\n' "$source_id" >"$stage/.source-id"
        rm -rf -- "$overlay"
        mv -- "$stage" "$overlay"
        trap - EXIT
        cmake_options=(--cmake-clean-cache)
    fi
    for package in orbbec_camera orbbec_camera_msgs; do
        cache="$PWD/build/$role/$package/CMakeCache.txt"
        if [[ -f "$cache" ]] && ! grep -Fxq "CMAKE_HOME_DIRECTORY:INTERNAL=$overlay/$package" "$cache"; then
            cmake_options=(--cmake-clean-cache)
        fi
    done
    paths=(--base-paths "$overlay")
    for source in model/* model/drivers/*; do
        [[ -d "$source" && "$source" != model/drivers && "$source" != "$orbbec" ]] &&
          paths+=("$source")
    done
fi
colcon build --parallel-workers "${COLCON_PARALLEL_WORKERS:-2}" "${paths[@]}" "${cmake_options[@]}"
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
