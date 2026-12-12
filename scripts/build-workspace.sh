#!/usr/bin/env bash
set -eo pipefail

role=${1:?Usage: build-workspace.sh robot_core or vision}
case "$role" in robot_core|vision) ;; *) exit 2 ;; esac
cd /workspace/zkxs
source docker/vehicle-package.sh
source /opt/ros/jazzy/setup.bash
export COLCON_DEFAULTS_FILE="$PWD/docker/$role/colcon-defaults.yaml"
export CMAKE_BUILD_PARALLEL_LEVEL=${CMAKE_BUILD_PARALLEL_LEVEL:-2}
python3 - "$COLCON_DEFAULTS_FILE" "$vehicle_package" <<'PY'
import sys, yaml
with open(sys.argv[1]) as stream:
    targets = yaml.safe_load(stream)['build']['packages-up-to']
if sys.argv[2] not in targets:
    sys.exit(f'{sys.argv[1]}: missing launch package {sys.argv[2]}')
PY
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
share="install/$role/$vehicle_package/share/$vehicle_package"
test -r "$share/$role/$role.launch.py"
# Old symlink-install entries can outlive the source. Only unlink within this install tree.
python3 - "$share" "$role" <<'PY'
from pathlib import Path
import sys
share = Path(sys.argv[1])
root = Path.cwd() / 'install' / sys.argv[2]
for retired in ('track.launch.py', 'vision/launch/function/inference.launch.py',
                'robot_core/launch/function/lidar_pipeline.launch.py'):
    path = share / retired
    if path.is_symlink() or path.exists():
        if not path.parent.resolve().is_relative_to(root):
            sys.exit(f'Refusing cleanup outside {root}: {path}')
        path.unlink()
PY
for entry in robot_core/config/startup.yaml vision/config/capabilities.yaml; do
    test -r "$share/$entry"
done
# Preserve the retired package for rollback and remove it from active discovery.
legacy="zkxs_${role}_bringup"
prefix="install/$role/$legacy"
if [[ -d "$prefix" && ! -L "$prefix" ]]; then
    retired=$(mktemp -d "$PWD/build/$role/retired-bringup.XXXXXX")
    mv -- "$prefix" "$retired/"
    echo "Retired $legacy setup saved in $retired"
fi
