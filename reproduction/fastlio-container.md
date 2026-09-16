# FAST-LIO container build and bootstrap

This creates the ROS Noetic environment used by the Gazebo-only path. It does
not start PX4, Gazebo, MAVROS, FAST-LIO, or any ROS master. The host must
already provide the supported PX4 SITL, Gazebo Harmonic, and (when arming) QGC
side described in the [Gazebo validation guide](gazebo-fastlio-closed-loop.md).

## What is pinned

- Ubuntu 20.04 / ROS Noetic via `osrf/ros:noetic-desktop-full-focal`.
- MAVROS 1.20.1 packages, matching the inspected validated environment.
- FAST-LIO `7cc4175de6f8ba2edf34bab02a42195b141027e9`, with its recorded
  `ikd-Tree` submodule revision.
- `livox_ros_driver` v2.0.1 and Livox-SDK v2.3.0, required to build the
  upstream FAST-LIO package even though the supported Gazebo launch consumes
  Gazebo `PointCloud2` data.

The original local FAST-LIO checkout had no Git metadata. Its root revision
was recovered by Git-blob comparison; see [upstream provenance](../docs/UPSTREAMS.md).
This provides a reproducible environment/build procedure, not a claim that a
future clean-room runtime test has already been completed.

## Build the image

```bash
export PROJECT_ROOT=/path/to/fastlio-px4-integration
docker build --tag fastlio-px4-noetic:local \
  --file "$PROJECT_ROOT/fastlio/Dockerfile" "$PROJECT_ROOT/fastlio"
```

The Docker build downloads only operating-system/ROS packages. It does not
include project workspaces or start a ROS graph.

## Create an idle container and workspace

Choose a container name that does not already exist. The default is
`fastlio_dev`; the creation script refuses to replace an existing container.

```bash
export PROJECT_ROOT=/path/to/fastlio-px4-integration
export FASTLIO_CONTAINER=fastlio_dev
export FASTLIO_WORKSPACE="$PROJECT_ROOT/fastlio/workspace"
"$PROJECT_ROOT/fastlio/scripts/create_container.sh"
```

The container uses Docker host networking so it can join the validated host
ROS/PX4 graph later. It remains idle (`sleep infinity`) until explicit launch
commands are issued. The repository is mounted read-only at
`/opt/fastlio-deployment`; only the selected workspace bind mount is writable.

## Bootstrap source and build

```bash
docker exec "$FASTLIO_CONTAINER" /usr/local/bin/fastlio-bootstrap-and-build
```

The bootstrap refuses to overwrite existing source directories, shallow-clones
the pinned upstream revisions (FAST-LIO uses a build-only sparse checkout),
copies only project-owned integration files into the workspace, and runs
`catkin_make`. A successful build is **build-tested**; it is not a runtime
validation.

Verify the resulting package paths without launching ROS nodes:

```bash
docker exec "$FASTLIO_CONTAINER" bash -lc '
  source /opt/ros/noetic/setup.bash
  source /root/catkin_ws/devel/setup.bash
  rospack find fast_lio
  rospack find fastlio_px4_bridge
  rosversion mavros
'
```

Before starting MAVROS, install its standard GeographicLib datasets when the
image does not already contain `egm96-5.pgm`:

```bash
docker exec "$FASTLIO_CONTAINER" \
  /opt/ros/noetic/lib/mavros/install_geographiclib_datasets.sh
```

If the GeographicLib geoid-data downloader fails or stalls, install the
required EGM96-5 dataset manually and verify that MAVROS can locate
`/usr/share/GeographicLib/geoids/egm96-5.pgm`.

Use the container in the next guide only after the host-side PX4/Gazebo stack
is ready. In every runtime shell, set
`ROS_MASTER_URI=http://127.0.0.1:11311`, source both ROS setup files, and use
the one existing MAVROS instance. MARSIM is not needed.
