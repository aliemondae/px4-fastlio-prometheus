FROM osrf/ros:noetic-desktop-full-focal

SHELL ["/bin/bash", "-o", "pipefail", "-c"]
ENV DEBIAN_FRONTEND=noninteractive

# Only the build surface selected by the pinned Prometheus CMake files.
RUN apt-get update \
    && apt-get install -y --no-install-recommends \
        build-essential \
        cmake \
        rsync \
        python3-catkin-tools \
        libboost-system-dev \
        libpcl-dev \
        ros-noetic-mavlink \
        ros-noetic-mavros \
        ros-noetic-mavros-msgs \
        ros-noetic-tf2-eigen \
        ros-noetic-tf2-geometry-msgs \
        ros-noetic-tf2-ros \
    && rm -rf /var/lib/apt/lists/*

COPY docker/entrypoint.sh /usr/local/bin/prometheus-entrypoint
COPY scripts/bootstrap_and_build.sh /usr/local/bin/prometheus-bootstrap-and-build
RUN chmod 0755 /usr/local/bin/prometheus-entrypoint /usr/local/bin/prometheus-bootstrap-and-build

WORKDIR /root/prometheus_ws
ENTRYPOINT ["/usr/local/bin/prometheus-entrypoint"]
CMD ["sleep", "infinity"]
