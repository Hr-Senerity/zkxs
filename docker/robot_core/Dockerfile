ARG ROS_BASE_IMAGE=ros:jazzy-ros-base-noble
ARG RUST_BASE_IMAGE=rust:1.94.0-bookworm
FROM ${RUST_BASE_IMAGE} AS rust_toolchain
FROM ${ROS_BASE_IMAGE}

RUN printf 'Acquire::ForceIPv4 "true";\nAcquire::Retries "3";\nAcquire::http::Timeout "30";\nAcquire::https::Timeout "30";\n' > /etc/apt/apt.conf.d/80zkxs-network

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

RUN find -L /etc/apt/sources.list.d -type f -exec sed -i 's|http://ports.ubuntu.com/ubuntu-ports|http://mirrors.tuna.tsinghua.edu.cn/ubuntu-ports|g; s|http://packages.ros.org/ros2/ubuntu|http://mirrors.tuna.tsinghua.edu.cn/ros2/ubuntu|g; s/^Types:.*/Types: deb/; /^deb-src /d' {} + \
    && apt-get update \
    && apt-get install -y --no-install-recommends v4l-utils \
    && rm -rf /var/lib/apt/lists/*

RUN apt-get update \
    && apt-get install -y --no-install-recommends \
        libeigen3-dev libgflags-dev libgl-dev libgoogle-glog-dev libopencv-dev \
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

ENV HOME=/workspace
WORKDIR /workspace
USER 1000:1000
CMD ["bash"]
