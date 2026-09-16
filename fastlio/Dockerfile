FROM osrf/ros:noetic-desktop-full-focal

# These are the package versions observed in the validated fastlio_dev
# environment. The ROS 1 snapshot repository in the base image retains them.
ARG MAVROS_VERSION=1.20.1-1focal.20250520.005419
ARG MAVROS_EXTRAS_VERSION=1.20.1-1focal.20250520.011525
ARG MAVROS_MSGS_VERSION=1.20.1-1focal.20250520.005026

RUN apt-get update \
    && apt-get install -y --no-install-recommends \
        build-essential \
        ca-certificates \
        cmake \
        git \
        libeigen3-dev \
        libpcl-dev \
        python3-catkin-tools \
        ros-noetic-mavros=${MAVROS_VERSION} \
        ros-noetic-mavros-extras=${MAVROS_EXTRAS_VERSION} \
        ros-noetic-mavros-msgs=${MAVROS_MSGS_VERSION} \
    && rm -rf /var/lib/apt/lists/*

COPY scripts/bootstrap_and_build.sh /usr/local/bin/fastlio-bootstrap-and-build
RUN chmod 0755 /usr/local/bin/fastlio-bootstrap-and-build

WORKDIR /root/catkin_ws
CMD ["bash"]
