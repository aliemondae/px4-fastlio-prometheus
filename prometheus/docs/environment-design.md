# Week 3 minimal Prometheus build environment

Pinned upstream source: `/home/caozhihao/src/Prometheus-week3-source` at
`5dcd8cfa764d558f3e15dcb88aa7d49e32c54cce`.

`prometheus-week3-noetic` is built from Ubuntu 20.04 through
`osrf/ros:noetic-desktop-full-focal`. `prometheus_dev` is the only container
created by this deployment repository. It uses host networking for its future,
separate ROS-graph client role but starts no ROS process as part of the build.

Mount layout:

- `/home/caozhihao/src/Prometheus-week3-source` → `/opt/prometheus-source:ro`
- `/home/caozhihao/prometheus-week3-integration/workspace` →
  `/root/prometheus_ws`
- `/home/caozhihao/prometheus-week3-integration` →
  `/opt/prometheus-deployment:ro`

The build script copies only `Modules/common`, `Modules/communication`, and
`Modules/uav_control` into the persistent workspace. This preserves the
relative includes and direct `param_manager.cpp` compilation required by the
control package, while leaving the pinned source checkout untouched. It builds
only `prometheus_msgs` and `prometheus_uav_control`.

No upstream source is vendored into this deployment Git repository. The
mounted workspace build/devel products are ignored by Git.
