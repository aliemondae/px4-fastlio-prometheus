# FAST-LIO container

Builds the Ubuntu 20.04 / ROS Noetic environment for the Gazebo path. The host
must provide the pinned PX4 SITL and Gazebo Harmonic prerequisites used in the
[Gazebo guide](gazebo-fastlio-closed-loop.md).

FAST-LIO is pinned to `7cc4175de6f8ba2edf34bab02a42195b141027e9`; its
`ikd-Tree` submodule, `livox_ros_driver` v2.0.1, and Livox-SDK v2.3.0 are
installed by the bootstrap script. MAVROS packages are pinned in the Dockerfile.

## Build and bootstrap

```bash
export PROJECT_ROOT=/path/to/fastlio-px4-integration
docker build --tag fastlio-px4-noetic:local \
  --file "$PROJECT_ROOT/fastlio/Dockerfile" "$PROJECT_ROOT/fastlio"

export FASTLIO_CONTAINER=fastlio_dev
export FASTLIO_WORKSPACE="$PROJECT_ROOT/fastlio/workspace"
"$PROJECT_ROOT/fastlio/scripts/create_container.sh"
docker exec "$FASTLIO_CONTAINER" /usr/local/bin/fastlio-bootstrap-and-build
```

The supplied container uses host networking so it can join the host ROS/PX4
graph. All runtime components must use the same reachable ROS master; the
validated single-host setup uses the normal local master at
`http://127.0.0.1:11311`.

Verify the build:

```bash
docker exec "$FASTLIO_CONTAINER" bash -lc '
  source /opt/ros/noetic/setup.bash
  source /root/catkin_ws/devel/setup.bash
  rospack find fast_lio
  rospack find fastlio_px4_bridge
  rosversion mavros
'
```

Before starting MAVROS, install its GeographicLib datasets if `egm96-5.pgm` is
not present:

```bash
docker exec "$FASTLIO_CONTAINER" \
  /opt/ros/noetic/lib/mavros/install_geographiclib_datasets.sh
```

Continue with the [Gazebo guide](gazebo-fastlio-closed-loop.md).
