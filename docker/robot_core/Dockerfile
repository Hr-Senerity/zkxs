ARG ROS_BASE_IMAGE=ros:jazzy-ros-base-noble
ARG RUST_BASE_IMAGE=rust:1.94.0-bookworm
FROM ${RUST_BASE_IMAGE} AS rust_toolchain
FROM ${ROS_BASE_IMAGE}
LABEL org.zkxs.nav2.source="true"

COPY --from=rust_toolchain /usr/local/rustup/toolchains/ /opt/zkxs/rust-toolchains/
RUN ln -s "$(find /opt/zkxs/rust-toolchains -mindepth 1 -maxdepth 1 -type d)" /opt/zkxs/rust \
    && install -d -o 1000 -g 1000 /opt/zkxs/cargo
ENV CARGO_HOME=/opt/zkxs/cargo
ENV PATH=/opt/zkxs/rust/bin:$PATH

RUN apt-get update \
    && apt-get install -y --no-install-recommends \
        build-essential ca-certificates curl git libgraphicsmagick++1-dev libompl-dev python3-serial \
        ros-jazzy-angles ros-jazzy-behaviortree-cpp ros-jazzy-bondcpp \
        ros-jazzy-diagnostic-updater ros-jazzy-eigen3-cmake-module ros-jazzy-geographic-msgs \
        ros-jazzy-laser-geometry ros-jazzy-map-msgs ros-jazzy-yaml-cpp-vendor \
        ros-jazzy-robot-state-publisher \
        ros-jazzy-pointcloud-to-laserscan \
        ros-jazzy-rmw-fastrtps-cpp \
        ros-jazzy-robot-localization \
        ros-jazzy-vision-msgs \
    && ! dpkg-query -W -f='${Package}\n' | grep -E '^ros-jazzy-(nav2-|dwb-|navigation2$)' \
    && rm -rf /var/lib/apt/lists/* \
    && install -d -o 1000 -g 1000 /workspace

RUN apt-get update \
    && apt-get install -y --no-install-recommends v4l-utils \
    && rm -rf /var/lib/apt/lists/*

RUN apt-get update \
    && apt-get install -y --no-install-recommends \
        libxtensor-dev libxsimd-dev libeigen3-dev libgflags-dev libgl-dev libgoogle-glog-dev libopencv-dev \
        libssl-dev libsqlite3-dev libyaml-cpp-dev libzstd-dev nlohmann-json3-dev pkg-config \
        python3-psutil python3-tabulate \
        ros-jazzy-ament-cmake-gtest ros-jazzy-ament-lint-auto ros-jazzy-ament-lint-common \
        ros-jazzy-backward-ros ros-jazzy-camera-calibration-parsers ros-jazzy-camera-info-manager \
        ros-jazzy-cv-bridge ros-jazzy-image-publisher ros-jazzy-image-transport \
        ros-jazzy-statistics-msgs ros-jazzy-tf2-sensor-msgs ros-jazzy-xacro \
    && rm -rf /var/lib/apt/lists/*

# Ubuntu's OMPL CMake config links the unversioned Boost libraries.
RUN apt-get update \
    && apt-get install -y --no-install-recommends \
        libboost-filesystem-dev libboost-serialization-dev libboost-system-dev \
        libpcap-dev python3-opencv \
    && rm -rf /var/lib/apt/lists/*

# MOLA is built from pinned source. Install its binary build/runtime dependencies
# together so APT selects a compatible set from the image's Noble/Jazzy indexes.
RUN apt-get update \
    && apt-get install -y --no-install-recommends \
        libassimp-dev libboost-all-dev libcli11-dev libevent-dev libglfw3-dev \
        libglu1-mesa-dev libnanoflann-dev liboctomap-dev libpugixml-dev libwxgtk3.2-dev \
        ros-jazzy-gps-msgs ros-jazzy-gtsam ros-jazzy-mrpt-gui ros-jazzy-mrpt-imgui \
        ros-jazzy-mrpt-libros-bridge ros-jazzy-mrpt-maps ros-jazzy-mrpt-msgs \
        ros-jazzy-mrpt-nav-interfaces ros-jazzy-mrpt-opengl ros-jazzy-mrpt-topography \
        ros-jazzy-mrpt-viz ros-jazzy-nanoflann-vendor \
    && rm -rf /var/lib/apt/lists/*
LABEL org.zkxs.mola.dependencies="system-apt"

# The official Jazzy package supplies the SDK shared libraries. Its bridge
# uses case-insensitive regexes even for anchored topic names. Build a private
# strict component from the corresponding signed ROS source package. Upstream
# CMake pins the SDK headers and wrapper archive by SHA-256 for each platform.
RUN /bin/bash <<'BUILD_FOXGLOVE'
set -eo pipefail
apt-get update
apt-get install -y --no-install-recommends 'ros-jazzy-foxglove-bridge=3.6.3-*'
source /opt/ros/jazzy/setup.bash
mkdir /tmp/zkxs-foxglove-build
cd /tmp/zkxs-foxglove-build
apt-get source --tar-only ros-jazzy-foxglove-bridge
echo 'cde6247878f1349e5d4f49f48480057d418793d34e82468f9d299941d34ea31b  ros-jazzy-foxglove-bridge_3.6.3.orig.tar.gz' | sha256sum -c -
tar xzf ros-jazzy-foxglove-bridge_3.6.3.orig.tar.gz --strip-components=1
sed -i 's/ | std::regex_constants::icase//' include/foxglove_bridge/param_utils.hpp
grep -Fq 'return std::regex(pattern, std::regex_constants::ECMAScript);' include/foxglove_bridge/param_utils.hpp
# Release idle DDS readers on disconnect even if no more frames arrive.
sed -i '/_subscriptions.erase(/a\    this->get_node_base_interface()->get_notify_guard_condition().trigger();' src/ros2_foxglove_bridge.cpp
# A missing private component must never resolve to the stock library.
cat >> CMakeLists.txt <<'CMAKE'
set_target_properties(foxglove_bridge_component PROPERTIES OUTPUT_NAME zkxs_foxglove_readonly)
set_target_properties(foxglove_bridge PROPERTIES BUILD_WITH_INSTALL_RPATH TRUE INSTALL_RPATH "$ORIGIN")
CMAKE
cmake -S . -B build -DBUILD_TESTING=OFF -DCMAKE_BUILD_TYPE=Release -DCMAKE_TLS_VERIFY=ON
cmake --build build --target foxglove_bridge -j2
install -d /opt/zkxs/foxglove
install -m 0755 build/foxglove_bridge build/libzkxs_foxglove_readonly.so /opt/zkxs/foxglove/
ldd /opt/zkxs/foxglove/foxglove_bridge | grep -F '=> /opt/zkxs/foxglove/libzkxs_foxglove_readonly.so'
cd /
rm -rf /tmp/zkxs-foxglove-build /var/lib/apt/lists/*
BUILD_FOXGLOVE

ENV HOME=/workspace
WORKDIR /workspace
USER 1000:1000
CMD ["bash"]
