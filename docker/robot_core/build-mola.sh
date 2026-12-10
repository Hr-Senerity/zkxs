#!/usr/bin/env bash
set -eo pipefail

root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd -P)
cd "$root"
if [[ "$(dpkg --print-architecture)" != arm64 ]] || ! grep -qx 'VERSION_CODENAME=noble' /etc/os-release; then
    echo "Run inside the Ubuntu Noble ARM64 robot_core container." >&2
    exit 2
fi

for module in mola mola_lidar_odometry mola_state_estimation; do
    path="model/localization/$module"
    pin=$(git ls-tree HEAD -- "$path" | awk '{print $3}')
    actual=$(git -C "$path" rev-parse --verify HEAD 2>/dev/null || true)
    if [[ -z "$pin" || "$pin" != "$actual" ]]; then
        printf 'Expected pinned submodule %s at %s. Initialize it on the host before building.\n' "$path" "$pin" >&2
        exit 2
    fi
done
submodules=$(git submodule status --recursive -- model/localization/mola)
if grep -qE '^[-+U]' <<< "$submodules"; then
    echo "Initialize MOLA nested submodules on the host before building." >&2
    exit 2
fi

locks="$root/docker/robot_core"
install="$root/install/robot_core"
build="$root/build/robot_core"
mkdir -p "$build"
exec 9>"$build/_mola-build.lock"
flock 9

# Build local changes from clean copies of the pinned upstream packages.
mola_root="model/localization/mola"
bridge_source="$build/_mola_bridge_source"
odometry_root="model/localization/mola_lidar_odometry"
odometry_source="$build/_mola_odometry_source"
cmake_cache_args=()

stage_patched_source() (
    local upstream=$1 destination=$2 patch=$3
    shift 3
    local source_id stage
    source_id="$(git -C "$upstream" rev-parse HEAD):$(sha256sum "$patch" | cut -d' ' -f1)"
    if [[ "$upstream" == "$odometry_root" ]]; then
        source_id+=":$(sha256sum "$locks/mola-p1-gicp.patch" | cut -d ' ' -f1)"
    fi
    if [[ -r "$destination/.zkxs-source-id" &&
          "$(cat "$destination/.zkxs-source-id")" == "$source_id" ]]; then
        return
    fi
    stage=$(mktemp -d "$build/_mola_source_stage.XXXXXX")
    trap 'rm -rf -- "$stage"' EXIT
    git -C "$upstream" archive HEAD "$@" | tar -xf - -C "$stage"
    (cd "$stage"; GIT_CEILING_DIRECTORIES="$build" git apply --no-index "$patch")
    if [[ "$upstream" == "$odometry_root" ]]; then
        (cd "$stage"; GIT_CEILING_DIRECTORIES="$build" git apply --no-index "$locks/mola-p1-gicp.patch")
    fi
    printf '%s\n' "$source_id" > "$stage/.zkxs-source-id"
    rm -rf -- "$destination"
    mv -- "$stage" "$destination"
)

# The existing CMake cache may still point at the unstaged odometry checkout.
odometry_cache="$build/_mola_build/mola_lidar_odometry/CMakeCache.txt"
if [[ -r "$odometry_cache" ]] &&
   ! grep -Fqx "CMAKE_HOME_DIRECTORY:INTERNAL=$odometry_source" "$odometry_cache"; then
    cmake_cache_args+=(--cmake-clean-cache)
fi
stage_patched_source "$mola_root" "$bridge_source" "$locks/mola-bridge-deskewed-events.patch" mola_bridge_ros2
stage_patched_source "$odometry_root" "$odometry_source" "$locks/mola-odometry-near-navigation.patch"

# Extract each dependency set into a separate prefix keyed by its locks.
key=$(cat "$locks/mola-apt-noble-arm64.lock" "$locks/mola-sources.lock" | sha256sum | cut -d' ' -f1)
inputs="$root/build/robot_core/_mola_inputs/$key"
deps="$install/_mola_deps/$key"
sources="$inputs/src"
mkdir -p "$inputs/cache" "$sources" "$install"

while read -r name url expected; do
    [[ -z "$name" || "$name" == \#* ]] && continue
    archive="$inputs/cache/$name.tgz"
    if [[ ! -f "$archive" ]]; then
        curl --fail --location --retry 2 --max-time 120 "$url" -o "$archive.partial"
        mv -- "$archive.partial" "$archive"
    fi
    printf '%s  %s\n' "$expected" "$archive" | sha256sum --check --status
    if [[ "$name" == robin ]]; then
        dest="$sources/mp2p_icp/mp2p_icp_core/3rdparty/robin-map"
    else
        dest="$sources/$name"
    fi
    if [[ ! -f "$dest/.zkxs-ready" ]]; then
        mkdir -p "$dest"
        tar -xzf "$archive" --strip-components=1 -C "$dest"
        touch "$dest/.zkxs-ready"
    fi
done < "$locks/mola-sources.lock"

if [[ ! -f "$deps/.zkxs-ready" ]]; then
    declare -A downloaded=()
    read_cache() {
        local archive package version
        for archive in "$inputs/cache/"*.deb; do
            [[ -f "$archive" ]] || continue
            read -r package version < <(dpkg-deb -W --showformat='${Package} ${Version}\n' "$archive")
            downloaded["$package=$version"]="$archive"
        done
    }
    mapfile -t packages < <(grep -vE '^#|^$' "$locks/mola-apt-noble-arm64.lock")
    read_cache
    missing=()
    for package in "${packages[@]}"; do
        [[ -n "${downloaded[$package]:-}" ]] || missing+=("$package")
    done
    if (( ${#missing[@]} )); then
        mkdir -p "$inputs/lists/partial"
        opts=(-o "Dir::State::lists=$inputs/lists" -o Debug::NoLocking=true
              -o Acquire::Retries=2 -o Acquire::http::Timeout=30)
        apt-get "${opts[@]}" -o APT::Update::Error-Mode=any update
        (cd "$inputs/cache" && apt-get "${opts[@]}" download "${missing[@]}")
        read_cache
    fi
    mkdir -p "$deps"
    for package in "${packages[@]}"; do
        archive=${downloaded[$package]:?Missing pinned archive for "$package"}
        arch=$(dpkg-deb -f "$archive" Architecture)
        [[ "$arch" == arm64 || "$arch" == all ]] || exit 2
        dpkg-deb -x "$archive" "$deps"
    done
    touch "$deps/.zkxs-ready"
fi

source /opt/ros/jazzy/setup.bash
if [[ -r "$install/local_setup.bash" ]]; then
    source "$install/local_setup.bash"
fi
ros_deps="$deps/opt/ros/jazzy"
system_deps="$deps/usr"
export AMENT_PREFIX_PATH="${AMENT_PREFIX_PATH:+$AMENT_PREFIX_PATH:}$ros_deps"
export CMAKE_PREFIX_PATH="$ros_deps:$system_deps${CMAKE_PREFIX_PATH:+:$CMAKE_PREFIX_PATH}"
export LD_LIBRARY_PATH="$ros_deps/lib:$ros_deps/lib/aarch64-linux-gnu:$system_deps/lib/aarch64-linux-gnu${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
export LIBRARY_PATH="$system_deps/lib/aarch64-linux-gnu${LIBRARY_PATH:+:$LIBRARY_PATH}"
export CPLUS_INCLUDE_PATH="$system_deps/include${CPLUS_INCLUDE_PATH:+:$CPLUS_INCLUDE_PATH}"
export PKG_CONFIG_PATH="$ros_deps/lib/pkgconfig:$system_deps/lib/aarch64-linux-gnu/pkgconfig${PKG_CONFIG_PATH:+:$PKG_CONFIG_PATH}"
export COLCON_DEFAULTS_FILE="$locks/colcon-defaults.yaml"
export MAKEFLAGS="${MAKEFLAGS:--j4}"

model_paths=()
for path in model/* model/localization/* "$mola_root"/*; do
    if [[ -d "$path" && "$path" != model/localization &&
          "$path" != "$mola_root" && "$path" != "$mola_root/mola_bridge_ros2" &&
          "$path" != "$odometry_root" ]]; then
        model_paths+=("$path")
    fi
done
colcon build --base-paths "${model_paths[@]}" "$sources" "$bridge_source/mola_bridge_ros2" "$odometry_source" \
    --build-base "$build/_mola_build" --executor parallel --parallel-workers "${COLCON_PARALLEL_WORKERS:-2}" \
    --packages-up-to track_launch date_adapter zkxs_mola_grid \
        mola_lidar_odometry mola_bridge_ros2 mola_launcher mola_metric_maps \
    "${cmake_cache_args[@]}" --cmake-args -DBUILD_TESTING=OFF -DCMAKE_BUILD_TYPE=Release \
        '-DCMAKE_CXX_FLAGS_RELEASE=-O1 -DNDEBUG' \
        -DMP2PICP_BUILD_TESTING=OFF -DMP2PICP_BUILD_PYTHON=OFF -DMP2PICP_BUILD_APPLICATIONS=OFF

# Publish the runtime prefix only after the required binaries are present.
test -s "$install/mola_bridge_ros2/lib/libmola_bridge_ros2.so"
test -s "$install/mola_state_estimation_smoother/lib/libmola_state_estimation_smoother.so"
test -x "$install/mola_launcher/lib/mola_launcher/mola-cli"
test -r "$install/mola_lidar_odometry/share/mola_lidar_odometry/ros2-launchs/ros2-lidar-odometry.launch.py"
printf '%s\n' "$key" > "$install/_mola_deps/current.partial"
mv -- "$install/_mola_deps/current.partial" "$install/_mola_deps/current"
printf 'MOLA installed in %s\n' "$install"
