ARG ROS_BASE_IMAGE=ros:jazzy-ros-base-noble
FROM ${ROS_BASE_IMAGE}

RUN apt-get update \
    && apt-get install -y --no-install-recommends \
        python3-serial \
        ros-jazzy-nav2-amcl \
        ros-jazzy-nav2-behaviors \
        ros-jazzy-nav2-bt-navigator \
        ros-jazzy-nav2-controller \
        ros-jazzy-nav2-dwb-controller \
        ros-jazzy-nav2-lifecycle-manager \
        ros-jazzy-nav2-map-server \
        ros-jazzy-nav2-navfn-planner \
        ros-jazzy-nav2-planner \
        ros-jazzy-pointcloud-to-laserscan \
        ros-jazzy-rmw-fastrtps-cpp \
        ros-jazzy-robot-localization \
        ros-jazzy-slam-toolbox \
        ros-jazzy-vision-msgs \
    && rm -rf /var/lib/apt/lists/* \
    && install -d -o 1000 -g 1000 /workspace

RUN apt-get update \
    && apt-get install -y --no-install-recommends v4l-utils \
    && rm -rf /var/lib/apt/lists/*

RUN apt-get update \
    && apt-get install -y --no-install-recommends \
        libeigen3-dev libgflags-dev libgl-dev libgoogle-glog-dev libopencv-dev \
        libssl-dev libyaml-cpp-dev nlohmann-json3-dev pkg-config \
        python3-psutil python3-tabulate \
        ros-jazzy-ament-cmake-gtest ros-jazzy-ament-lint-auto ros-jazzy-ament-lint-common \
        ros-jazzy-backward-ros ros-jazzy-camera-calibration-parsers ros-jazzy-camera-info-manager \
        ros-jazzy-cv-bridge ros-jazzy-image-publisher ros-jazzy-image-transport \
        ros-jazzy-statistics-msgs ros-jazzy-tf2-sensor-msgs ros-jazzy-xacro \
    && rm -rf /var/lib/apt/lists/*

RUN apt-get update \
    && apt-get install -y --no-install-recommends libpcap-dev python3-opencv \
    && rm -rf /var/lib/apt/lists/*

ENV HOME=/workspace
WORKDIR /workspace
USER 1000:1000
CMD ["bash"]
