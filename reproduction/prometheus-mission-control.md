# Prometheus mission-control validation

This guide extends the verified localization simulation with the project-owned
Prometheus mission layer. It is simulation-only. Complete the
[localization-only validation](gazebo-fastlio-closed-loop.md) first; that path
provides the one PX4 SITL, one Gazebo Harmonic X500, one FAST-LIO pipeline, one
external-vision bridge, and one root MAVROS node reused here.

## 1. Build the isolated controller image

```bash
export PROJECT_ROOT=/path/to/your/consolidated-repository
export PROMETHEUS_ROOT="$PROJECT_ROOT/prometheus"
export PROMETHEUS_SOURCE_ROOT=/path/to/your/pinned-prometheus-source

test -d "$PROMETHEUS_SOURCE_ROOT/Modules/uav_control"
docker build --tag prometheus-mission-control-noetic:5dcd8cfa \
  --file "$PROMETHEUS_ROOT/Dockerfile" "$PROMETHEUS_ROOT"
"$PROMETHEUS_ROOT/scripts/create_container.sh"
docker exec prometheus_dev /usr/local/bin/prometheus-bootstrap-and-build
```

`create_container.sh` derives its deployment mount from its own location. It
does not copy the upstream source into this repository; it mounts the supplied
pinned checkout read-only and creates a writable, ignored
`prometheus/workspace` for build products and runtime records.

## 2. Confirm the shared runtime boundary

```bash
docker exec fastlio_dev bash -lc '
  source /opt/ros/noetic/setup.bash
  export ROS_MASTER_URI=http://127.0.0.1:11311
  rosnode list
  rostopic info /mavros/vision_pose/pose_cov
  rostopic info /mavros/vision_pose/pose
'
```

Proceed only when `/fastlio_to_mavros` is the sole publisher of
`/mavros/vision_pose/pose_cov`, `/mavros/vision_pose/pose` has no publisher,
and the existing `/mavros` node is connected. Do not start another MAVROS,
Gazebo, FAST-LIO, bridge, or localization source.

## 3. Launch controller and bounded mission

In one terminal, launch only the Prometheus controller:

```bash
docker exec -it prometheus_dev bash -lc '
  source /opt/ros/noetic/setup.bash
  source /root/prometheus_ws/devel/setup.bash
  export ROS_MASTER_URI=http://127.0.0.1:11311
  roslaunch /opt/prometheus-deployment/launch/version1_controller_prepared.launch
'
```

In another terminal, after the controller reports a healthy fused state:

```bash
docker exec -it prometheus_dev bash -lc '
  source /opt/ros/noetic/setup.bash
  source /root/prometheus_ws/devel/setup.bash
  export ROS_MASTER_URI=http://127.0.0.1:11311
  python3 /opt/prometheus-deployment/scripts/version1_mission.py
'
```

The mission performs normal arm, `COMMAND_CONTROL`, PX4 `OFFBOARD`, takeoff,
route, absolute-hover interruption, landing, and disarm. It snapshots the
actual four affected PX4 controller values before arming, allows stock
Prometheus control values, then restores and reads back the snapshot after
normal landing/disarm. EKF parameters are regression reads only.

## 4. Interrupted-run recovery

If the mission prints `RESTORE_REQUIRED`, run its exact emitted command. The
generic form is:

```bash
docker exec -it prometheus_dev bash -lc '
  source /opt/ros/noetic/setup.bash
  source /root/prometheus_ws/devel/setup.bash
  export ROS_MASTER_URI=http://127.0.0.1:11311
  python3 /opt/prometheus-deployment/scripts/restore_px4_parameters.py \
    --snapshot /root/prometheus_ws/runtime_records/<snapshot>.json
'
```

The recovery script first requires the existing MAVROS `ParamGet` and
`ParamSet` services plus successful reads. It does not issue speculative
parameter writes when MAVROS/PX4 is unavailable.
