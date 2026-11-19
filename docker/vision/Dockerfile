# syntax=docker/dockerfile:1
FROM --platform=$BUILDPLATFORM ubuntu:24.04 AS jetson-runtime

RUN apt-get update \
    && apt-get install -y --no-install-recommends ca-certificates curl \
    && rm -rf /var/lib/apt/lists/*

COPY jetson-runtime.sha256 /tmp/jetson-runtime.sha256
RUN set -eu; \
    mkdir -p /jetson-root; \
    while read -r sha path; do \
        curl --fail --show-error --silent --location --retry 3 \
            "https://repo.download.nvidia.com/jetson/common/${path}" -o /tmp/jetson.deb; \
        printf '%s  %s\n' "$sha" /tmp/jetson.deb | sha256sum -c -; \
        dpkg-deb -x /tmp/jetson.deb /jetson-root; \
    done < /tmp/jetson-runtime.sha256; \
    rm /tmp/jetson.deb

FROM ros:jazzy-ros-base-noble
ARG TARGETARCH

RUN test "$TARGETARCH" = arm64 \
    && apt-get update \
    && apt-get install -y --no-install-recommends \
        ros-jazzy-cv-bridge \
        ros-jazzy-image-transport \
        ros-jazzy-rmw-fastrtps-cpp \
        ros-jazzy-vision-msgs \
    && rm -rf /var/lib/apt/lists/* \
    && install -d -o 1000 -g 1000 /workspace

COPY --from=jetson-runtime /jetson-root/usr/ /usr/
RUN printf '%s\n' /usr/local/cuda-12.6/targets/aarch64-linux/lib \
        /usr/lib/aarch64-linux-gnu/nvidia > /etc/ld.so.conf.d/zkxs-jetson.conf \
    && ldconfig \
    && ldconfig -p | grep -F libnvinfer.so.10 \
    && ldconfig -p | grep -F libcudart.so.12

ENV HOME=/workspace
WORKDIR /workspace
USER 1000:1000
CMD ["bash"]
