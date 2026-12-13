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
options=()
if [[ "$role" == robot_core ]]; then
    export MAKEFLAGS=${MAKEFLAGS:--j2}
    build="$PWD/build/robot_core"
    mkdir -p "$build"
    exec 9>"$build/_mola-build.lock"
    flock 9
    # Old separate builds left symlinks and cache paths pointing at staged sources.
    # Quarantine the complete pair before the first unified build; never follow links.
    if [[ -e "$build/_mola_build" || -e "$build/_p1_orbbec" ]]; then
        [[ ! -L "$build" && ! -L install/robot_core ]] || exit 2
        backup=$(mktemp -d "$PWD/build/core-legacy.XXXXXX")
        mkdir "$backup/build"
        echo "Moving previous Core outputs to $backup"
        find "$build" -mindepth 1 -maxdepth 1 ! -name _mola-build.lock -exec mv -t "$backup/build" -- {} +
        if [[ -d install/robot_core ]]; then
            mv install/robot_core "$backup/install"
        fi
    fi
    inputs=$({ dpkg-query -W -f='${binary:Package} ${Version}\n'
               sha256sum "$COLCON_DEFAULTS_FILE" docker/robot_core/core-package-options.cmake
             } | sha256sum | cut -d' ' -f1)
    if [[ ! -r "$build/.cmake-inputs" || "$(<"$build/.cmake-inputs")" != "$inputs" ]]; then
        options+=(--cmake-clean-cache)
    fi
else
    options+=(--parallel-workers "${COLCON_PARALLEL_WORKERS:-2}")
fi
colcon build "${options[@]}"
if [[ "$role" == robot_core ]]; then
    install="$PWD/install/robot_core"
    test -s "$install/mola_bridge_ros2/lib/libmola_bridge_ros2.so"
    test -s "$install/mola_state_estimation_smoother/lib/libmola_state_estimation_smoother.so"
    test -x "$install/mola_launcher/lib/mola_launcher/mola-cli"
    test -r "$install/mola_lidar_odometry/share/mola_lidar_odometry/ros2-launchs/ros2-lidar-odometry.launch.py"
    test -s "$install/orbbec_camera/lib/liborbbec_camera.so"
    printf '%s\n' "$inputs" >"$build/.cmake-inputs.tmp"
    mv "$build/.cmake-inputs.tmp" "$build/.cmake-inputs"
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
