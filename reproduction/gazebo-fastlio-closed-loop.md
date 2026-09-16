# Gazebo FAST-LIO closed-loop reproduction

This guide starts the supported PX4 SITL, Gazebo Harmonic, FAST-LIO, MAVROS,
and PX4 EKF2 path. Use a host with the pinned PX4 revision, built
`px4_sitl_default`, `gz-sim8`, `gz-transport13`, and `gz-msgs10`, plus a
built `fastlio_dev` container from the [container guide](fastlio-container.md).

All ROS processes must share a reachable ROS master. The commands below use
the validated single-host default, `http://127.0.0.1:11311`. The sensor bridge
is intentionally loopback-only; its exporter and receiver must use the same
configured port (the supplied default is `19090`).

## 1. Deploy and start the sensor path

```bash
# HOST
export PROJECT_ROOT=/path/to/fastlio-px4-integration
export PX4_ROOT=/path/to/PX4-Autopilot
cd "$PROJECT_ROOT"
./scripts/deploy_gazebo_fastlio_world.sh --apply --px4-dir "$PX4_ROOT"
./scripts/build_gz_sensor_exporter.sh

# fastlio_dev, terminal A
docker exec -it fastlio_dev bash
source /opt/ros/noetic/setup.bash
source /root/catkin_ws/devel/setup.bash
roscore
```

In another `fastlio_dev` shell, start the receiver before the exporter:

```bash
source /opt/ros/noetic/setup.bash
source /root/catkin_ws/devel/setup.bash
rosparam set use_sim_time true
python3 /root/catkin_ws/src/fastlio_px4_bridge/scripts/gazebo_ros1_receiver.py \
  --port 19090
```

Start PX4 and Gazebo on the host:

```bash
cd "$PX4_ROOT/build/px4_sitl_default/rootfs"
source ./gz_env.sh
export GZ_SIM_RESOURCE_PATH="$PROJECT_ROOT/gazebo_models:$PROJECT_ROOT/gazebo_worlds:$GZ_SIM_RESOURCE_PATH"
export GZ_IP=127.0.0.1
PX4_SYS_AUTOSTART=4001 PX4_SIM_MODEL=gz_x500_fastlio \
  PX4_GZ_WORLD=fastlio_test ../bin/px4
```

Then run the exporter on the host:

```bash
"$PROJECT_ROOT/build/gazebo_bridge/gz_sensor_exporter" \
  --world fastlio_test --model x500_fastlio_0 \
  --receiver-host 127.0.0.1 --receiver-port 19090
```

Verify ROS sensor data before continuing:

```bash
rostopic hz /gazebo_fastlio/imu
rostopic hz /gazebo_fastlio/points
rostopic echo -n 1 /clock
```

## 2. Start localization and PX4 fusion

In separate `fastlio_dev` shells with both ROS setup files sourced, run:

```bash
roslaunch fast_lio mapping_gazebo_fastlio.launch rviz:=false
```

```bash
rosrun fastlio_px4_bridge fastlio_to_mavros.py
```

```bash
roslaunch mavros px4.launch fcu_url:="udp://:14540@127.0.0.1:14580"
```

The MAVROS endpoint is the supplied PX4 SITL default; change both the PX4
MAVLink configuration and this connection string together if your setup uses a
different endpoint. Do not start a second MAVROS node or external-vision
publisher.

For EKF2 external localization, record the current values, then set the
following only when they are not already configured; restore any value changed
for an isolated test:

```bash
rosrun mavros mavparam get EKF2_EV_CTRL
rosrun mavros mavparam get EKF2_GPS_CTRL
rosrun mavros mavparam set EKF2_EV_CTRL 3
rosrun mavros mavparam set EKF2_GPS_CTRL 0
```

Confirm the estimator reports external position and height fusion with no
innovation rejection (inspect `vehicle_visual_odometry`,
`estimator_status_flags`, and `estimator_aid_src_ev_pos`).

## 3. Validate motion

The validated PX4 setup requires a QGroundControl heartbeat while armed. Keep
QGroundControl running through the test; MAVROS is not a GCS heartbeat.

```bash
# HOST
/path/to/QGroundControl-x86_64.AppImage
```

After stable localization, run the bounded simulation-only check in a
`fastlio_dev` shell:

```bash
source /opt/ros/noetic/setup.bash
source /root/catkin_ws/devel/setup.bash
python3 /root/catkin_ws/src/fastlio_px4_bridge/scripts/gazebo_px4_offboard_motion_validation.py \
  --warmup-seconds 3 --rise-m 0.7 --x-step-m 0.6 \
  --rise-hold-seconds 4 --x-hold-seconds 4 --return-hold-seconds 5 \
  --state-timeout-seconds 12
```

The JSON output reports FAST-LIO, bridge, PX4, and diagnostic ground-truth
displacements. Stop foreground processes with Ctrl+C when finished, then
continue to [Prometheus mission control](prometheus-mission-control.md) if
needed.
