ARG ROS_BASE_IMAGE=ros:jazzy-ros-base-noble
ARG RUST_BASE_IMAGE=rust:1.94.0-bookworm
FROM ${RUST_BASE_IMAGE} AS rust_toolchain
FROM ${ROS_BASE_IMAGE}
LABEL org.aether.nav2.source="true"

COPY --from=rust_toolchain /usr/local/rustup/toolchains/ /opt/aether/rust-toolchains/
RUN ln -s "$(find /opt/aether/rust-toolchains -mindepth 1 -maxdepth 1 -type d)" /opt/aether/rust \
    && install -d -o 1000 -g 1000 /opt/aether/cargo
ENV CARGO_HOME=/opt/aether/cargo
ENV PATH=/opt/aether/rust/bin:$PATH

RUN apt-get update \
    && apt-get install -y --no-install-recommends \
        build-essential iproute2 ca-certificates curl git libgraphicsmagick++1-dev libompl-dev python3-serial \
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
LABEL org.aether.mola.dependencies="system-apt"

# Read-only bridge and its pinned SDK are built offline by Core colcon.
LABEL org.aether.foxglove.source="colcon-v1"

ENV HOME=/workspace
WORKDIR /workspace
USER 1000:1000
CMD ["bash"]
