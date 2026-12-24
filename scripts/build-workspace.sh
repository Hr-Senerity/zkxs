#!/usr/bin/env bash
set -eo pipefail

role=${1:?Usage: build-workspace.sh robot_core or vision}
case "$role" in robot_core|vision) ;; *) exit 2 ;; esac
cd /workspace/zkxs
source docker/vehicle-package.sh
source /opt/ros/jazzy/setup.bash
export COLCON_DEFAULTS_FILE="$PWD/docker/$role/colcon-defaults.yaml"
export MAKEFLAGS=${MAKEFLAGS:--j4}
export CMAKE_BUILD_PARALLEL_LEVEL=${CMAKE_BUILD_PARALLEL_LEVEL:-4}
python3 - "$COLCON_DEFAULTS_FILE" zkxs_vehicle_selection <<'PY'
import sys, yaml
with open(sys.argv[1]) as stream:
    targets = yaml.safe_load(stream)['build']['packages-up-to']
if sys.argv[2] not in targets:
    sys.exit(f'{sys.argv[1]}: missing launch package {sys.argv[2]}')
PY
options=()
unset ZKXS_BUILD_REQUIRE_VIC
required=$(python3 -B scripts/compute_backend.py build "${@:2:1}")
if [[ -n "${COLCON_PARALLEL_WORKERS:-}" ]]; then
    options+=(--parallel-workers "$COLCON_PARALLEL_WORKERS")
fi
if [[ "$role" == robot_core ]]; then
    if [[ "$required" == on ]]; then export ZKXS_BUILD_REQUIRE_VIC=1; fi
    build="$PWD/build/robot_core"
    for path in build install "$build" install/robot_core "$build/_mola-build.lock" "$build/.cmake-inputs"; do
        if [[ -L "$path" ]]; then
            echo "Refusing symlink for Core output or metadata: $path" >&2
            exit 2
        fi
    done
    # Check before touching existing outputs and again after any concurrent build.
    check_core_layout() {
        local path
        for path in "$build/_mola_build" "$build/_p1_orbbec"; do
            if [[ -L "$path" || -e "$path" ]]; then
                echo "Legacy Core layout: $path. Preserve old outputs and rebuild in a clean checkout." >&2
                exit 2
            fi
        done
    }
    check_core_layout
    mkdir -p "$build"
    exec 9>>"$build/_mola-build.lock"
    flock 9
    check_core_layout
    inputs=$({ dpkg-query -W -f='${binary:Package} ${Version}\n'
               printf 'require_vic=%s\n' "${ZKXS_BUILD_REQUIRE_VIC:-0}"
               if [[ -n "${ZKXS_BUILD_REQUIRE_VIC:-}" ]]; then
                   python3 -B scripts/compute_backend.py headers | xargs -r sha256sum || exit 2
               fi
               sha256sum "$COLCON_DEFAULTS_FILE" docker/robot_core/core-package-options.cmake
               sha256sum model/utils/foxglove_bridge/{CMakeLists.txt,vendor/SHA256SUMS}
             } | sha256sum | cut -d' ' -f1)
    if [[ ! -r "$build/.cmake-inputs" || "$(<"$build/.cmake-inputs")" != "$inputs" ]]; then
        options+=(--cmake-clean-cache)
    fi
fi
# A moved source directory leaves the old path in this package's Makefile.
# Reconfigure only the launch helper, without invalidating the MOLA build.
launch_build="$PWD/build/$role/zkxs_device_launch"
cache="$launch_build/CMakeCache.txt"
if [[ -f "$cache" ]] && grep -Fxq "CMAKE_HOME_DIRECTORY:INTERNAL=$PWD/model/drivers/zkxs_device_launch" "$cache"; then
    if [[ -L "$cache" || "$(realpath "$launch_build")" != "$launch_build" ]]; then
        echo "Refusing symlink in launch helper build path: $cache" >&2
        exit 2
    fi
    unlink "$cache"
fi
colcon build "${options[@]}"
if [[ "$role" == robot_core ]]; then
    install="$PWD/install/robot_core"
    bridge="$install/foxglove_bridge/lib/foxglove_bridge"
    (cd "$bridge" && test -x foxglove_bridge && sha256sum --check --strict bridge.sha256) || {
        echo "[BLOCK] Missing or inconsistent workspace-built Foxglove artifacts in $bridge." >&2
        exit 2
    }
    test -s "$install/mola_bridge_ros2/lib/libmola_bridge_ros2.so"
    test -s "$install/mola_state_estimation_smoother/lib/libmola_state_estimation_smoother.so"
    test -x "$install/mola_launcher/lib/mola_launcher/mola-cli"
    test -r "$install/mola_lidar_odometry/share/mola_lidar_odometry/ros2-launchs/ros2-lidar-odometry.launch.py"
    test -s "$install/orbbec_camera/lib/liborbbec_camera.so"
    if [[ -n "${ZKXS_BUILD_REQUIRE_VIC:-}" ]]; then
        python3 -B scripts/compute_backend.py verify "$build"
    fi
fi
test -r "install/$role/setup.bash"
share="install/$role/$vehicle_package/share/$vehicle_package"
test -r "$share/$role/$role.launch.py"
# Old symlink-install entries can outlive the source. Only unlink within this install tree.
python3 - "$share" "$role" <<'PY'
from pathlib import Path
import runpy
import sys
share = Path(sys.argv[1])
root = Path.cwd() / 'install' / sys.argv[2]
for retired in runpy.run_path('scripts/vehicle_config.py')['RETIRED_ASSETS']:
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
if [[ "$role" == robot_core ]]; then
    stamp=$(mktemp "$build/.cmake-inputs.XXXXXX")
    printf '%s\n' "$inputs" >"$stamp"
    mv -T "$stamp" "$build/.cmake-inputs"
fi

if [[ -n "${3:-}" ]]; then
    source "install/$role/setup.bash"
    python3 -B scripts/deployment.py attest "$role" "$3" "$vehicle_package"
fi
