# Prometheus mission control

Start this only after the [Gazebo localization path](gazebo-fastlio-closed-loop.md)
is healthy. Prometheus reuses the existing MAVROS, FAST-LIO, and PX4 graph;
do not start duplicates. `PX4_ORIGIN` sends mission-level position targets while
PX4 retains native position control.

## 1. Build

```bash
export PROJECT_ROOT=/path/to/fastlio-px4-integration
export PROMETHEUS_ROOT="$PROJECT_ROOT/prometheus"
export PROMETHEUS_SOURCE_ROOT=/path/to/prometheus-at-5dcd8cfa764d558f3e15dcb88aa7d49e32c54cce

test -d "$PROMETHEUS_SOURCE_ROOT/Modules/uav_control"
docker build --tag prometheus-mission-control-noetic:5dcd8cfa \
  --file "$PROMETHEUS_ROOT/Dockerfile" "$PROMETHEUS_ROOT"
"$PROMETHEUS_ROOT/scripts/create_container.sh"
docker exec prometheus_dev /usr/local/bin/prometheus-bootstrap-and-build
```

The container uses host networking and must reach the same ROS master as the
localization graph. The supplied single-host configuration uses the normal
local master.

## 2. Verify and run

Check the shared boundary from `fastlio_dev`:

```bash
docker exec fastlio_dev bash -lc '
  source /opt/ros/noetic/setup.bash
  rostopic info /mavros/vision_pose/pose_cov
  rostopic info /mavros/vision_pose/pose
'
```

`/fastlio_to_mavros` must be the sole publisher of
`/mavros/vision_pose/pose_cov`; `/mavros/vision_pose/pose` must have no
publisher; and the existing `/mavros` node must be connected.

Launch the controller in one `prometheus_dev` terminal:

```bash
source /opt/ros/noetic/setup.bash
source /root/prometheus_ws/devel/setup.bash
roslaunch /opt/prometheus-deployment/launch/version1_controller_prepared.launch
```

After it reports a healthy fused state, keep QGroundControl running with its
valid neutral MAVLink manual-control stream, then run the guarded route demo
in another terminal:

```bash
source /opt/ros/noetic/setup.bash
source /root/prometheus_ws/devel/setup.bash
python3 /opt/prometheus-deployment/scripts/route_demo_mission.py
```

The demo validates its local structured task before arming or entering command
control. It accepts only the validated route and speed profile, then follows a
generic bounded six-waypoint route, performs its interruption hold, lands, and
disarms. It snapshots and restores PX4 controller parameters. A rejected task
does not arm; if a run reports `RESTORE_REQUIRED`, run the exact recovery
command it prints.
