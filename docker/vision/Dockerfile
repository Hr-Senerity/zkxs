ARG UBUNTU_BASE_IMAGE=ubuntu:24.04
ARG ROS_BASE_IMAGE=ros:jazzy-ros-base-noble
FROM --platform=$BUILDPLATFORM ${UBUNTU_BASE_IMAGE} AS jetson-runtime

RUN apt-get update \
    && apt-get install -y --no-install-recommends ca-certificates curl \
    && rm -rf /var/lib/apt/lists/*

COPY jetson-runtime.sha256 /tmp/jetson-runtime.sha256
RUN --mount=type=cache,id=zkxs-jetson-packages,target=/var/cache/zkxs-jetson,sharing=locked \
    set -eu; \
    mkdir -p /jetson-root; \
    while read -r sha path; do \
        package="/var/cache/zkxs-jetson/${path##*/}"; \
        if [ ! -f "$package" ] || ! printf '%s  %s\n' "$sha" "$package" | sha256sum -c --status -; then \
            for delay in 1 2 3 4 5 6 7 8; do \
                if curl --fail --show-error --silent --location --connect-timeout 15 \
                    --speed-limit 16384 --speed-time 45 \
                    --continue-at - "https://repo.download.nvidia.com/jetson/common/${path}" -o "$package"; then \
                    break; \
                fi; \
                sleep "$delay"; \
            done; \
        fi; \
        if ! printf '%s  %s\n' "$sha" "$package" | sha256sum -c -; then \
            rm -f "$package"; \
            exit 1; \
        fi; \
        dpkg-deb -x "$package" /jetson-root; \
    done < /tmp/jetson-runtime.sha256

FROM ${ROS_BASE_IMAGE}

RUN find -L /etc/apt/sources.list.d -type f -exec sed -i 's|http://ports.ubuntu.com/ubuntu-ports|http://mirrors.tuna.tsinghua.edu.cn/ubuntu-ports|g; s|http://packages.ros.org/ros2/ubuntu|http://mirrors.tuna.tsinghua.edu.cn/ros2/ubuntu|g; s/^Types:.*/Types: deb/; /^deb-src /d' {} +

RUN printf 'Acquire::ForceIPv4 "true";\nAcquire::Retries "3";\nAcquire::http::Timeout "30";\nAcquire::https::Timeout "30";\n' > /etc/apt/apt.conf.d/80zkxs-network

ARG TARGETARCH

RUN test "$TARGETARCH" = arm64 \
    && apt-get update \
    && apt-get install -y --no-install-recommends \
        g++ \
        libapriltag-dev \
        libopencv-dev \
        libzxing-dev \
        ros-jazzy-cv-bridge \
        ros-jazzy-image-transport \
        ros-jazzy-rmw-fastrtps-cpp \
        ros-jazzy-tf2-ros \
        ros-jazzy-vision-msgs \
    && rm -rf /var/lib/apt/lists/* \
    && install -d -o 1000 -g 1000 /workspace

COPY --from=jetson-runtime /jetson-root/usr/ /usr/
RUN printf '%s\n' /usr/local/cuda-12.6/targets/aarch64-linux/lib \
        /usr/lib/aarch64-linux-gnu/nvidia > /etc/ld.so.conf.d/zkxs-jetson.conf \
    && ln -sfn libnvinfer.so.10 /usr/lib/aarch64-linux-gnu/libnvinfer.so \
    && ln -sfn libnvinfer_plugin.so.10 /usr/lib/aarch64-linux-gnu/libnvinfer_plugin.so \
    && ldconfig \
    && ldconfig -p | grep -F libnvinfer.so.10 \
    && ldconfig -p | grep -F libcudla.so.1 \
    && ldconfig -p | grep -F libcudart.so.12

ENV HOME=/workspace \
    CUDA_HOME=/usr/local/cuda-12.6
WORKDIR /workspace
USER 1000:1000
CMD ["bash"]
