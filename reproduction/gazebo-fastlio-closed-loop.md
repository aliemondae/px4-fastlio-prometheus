# Gazebo FAST-LIO closed-loop reproduction

> Status: stationary sensor → FAST-LIO → PX4 EKF fusion is runtime-verified on
> branch `gazebo-fastlio-closed-loop`; PX4-controlled motion remains blocked by
> a simulated arming rejection. The existing MARSIM estimator-only path remains
> the verified fallback in
> [estimator-only.md](estimator-only.md).

This path uses one PX4-controlled Gazebo `x500_fastlio` model. MARSIM must not
be launched for this experiment. ROS 1 Noetic remains inside `fastlio_dev`; the
host runs Gazebo Harmonic and the Gazebo Transport 13 exporter.

## Architecture

```text
PX4 SITL motor output → Gazebo x500_fastlio dynamics
                         ├─ raw IMU (FLU) ─┐
                         └─ raw 3-D scan ─┼→ host exporter → loopback TCP
                                           └→ ROS 1 receiver → FAST-LIO
                                                                       │
                  existing /Odometry → pose bridge → MAVROS → PX4 EKF2
```

The loopback transport is deliberately narrow: `127.0.0.1:19090`, with an
explicit length-delimited schema implemented by the repository. Ground truth
is published only on `/gazebo_fastlio/ground_truth_pose` for validation; never
connect it to MAVROS or PX4.

## Prerequisites

- PX4 revision `0bdf8c2fb015a536c8a36d3484aba46d733070bd` and its already-built
  `px4_sitl_default` target.
- Host packages `gz-sim8`, `gz-transport13`, and `gz-msgs10`.
- Existing host-network `fastlio_dev` container with ROS Noetic, FAST-LIO, and
  MAVROS. This repository does not provision that container from zero.
- No running MARSIM/FAST-LIO/MAVROS/PX4 experiment using the same ROS master,
  MAVLink UDP ports, or Gazebo partition.

Before a new run, inspect rather than broadly killing processes:

```bash
# HOST — Ubuntu 22.04
ps -eo pid=,etime=,args= | grep -E '/PX4-Autopilot/build/px4_sitl_default/bin/[p]x4|(^| )[g]z sim( |$)|[Q]GroundControl' || true
docker exec fastlio_dev bash -lc "ps -eo pid=,etime=,args= | grep -E '[r]oscore|[r]oslaunch|[f]astlio_mapping|[m]avros' || true"
```

Stop only processes started for this experiment, normally with Ctrl+C in their
own terminal. Do not use broad `pkill` patterns.

## 1. Deploy project-owned ROS and world assets

```bash
# HOST — Ubuntu 22.04
cd ~/fastlio-px4-integration
./scripts/deploy_gazebo_fastlio_assets.sh --check
# Use --container when this bind mount is container-owned on the host.
./scripts/deploy_gazebo_fastlio_assets.sh --apply --container fastlio_dev
./scripts/deploy_gazebo_fastlio_world.sh --check || true
./scripts/deploy_gazebo_fastlio_world.sh --apply
```

`--apply` backs up an existing target before writing. It installs only:

```text
FAST_LIO/config/fastlio_gazebo.yaml
FAST_LIO/launch/mapping_gazebo_fastlio.launch
FAST_LIO/launch/gazebo_fastlio_sensor_tf.launch
fastlio_px4_bridge/scripts/gazebo_ros1_receiver.py
fastlio_px4_bridge/scripts/gazebo_fastlio_motion_probe.py
fastlio_px4_bridge/scripts/gazebo_px4_offboard_step.py
```

It does not modify MARSIM files, `mapping_marsim.launch`, or `marsim.yaml`.
The Gazebo asset helper copies only `gazebo_worlds/fastlio_test.sdf` and the
project-owned `gazebo_models/x500_fastlio` directory into PX4's Gazebo resource
directories, with backups if prior project assets exist. It never modifies
PX4's upstream `default.sdf` or stock `x500` model.

## 2. Start ROS time and the receiver

```bash
# HOST → INSIDE fastlio_dev, terminal A
docker exec -it fastlio_dev bash
export ROS_MASTER_URI=http://127.0.0.1:11311
source /opt/ros/noetic/setup.bash
source /root/catkin_ws/devel/setup.bash
roscore
```

```bash
# HOST → INSIDE fastlio_dev, terminal B
docker exec -it fastlio_dev bash
export ROS_MASTER_URI=http://127.0.0.1:11311
source /opt/ros/noetic/setup.bash
source /root/catkin_ws/devel/setup.bash
rosparam set use_sim_time true
python3 /root/catkin_ws/src/fastlio_px4_bridge/scripts/gazebo_ros1_receiver.py
```

The receiver binds only `127.0.0.1:19090`. Start it before the host exporter.

## 3. Build and start PX4 with the custom model

`x500_fastlio` is project-owned and reuses PX4's stock `x500` motors and base
model through SDF inclusion. It is not copied into or committed to PX4.
The project-owned `fastlio_test` world supplies static, asymmetric 3-D
geometry; PX4's `default.sdf` has only a ground plane and sun and is unsuitable
for a meaningful first FAST-LIO test.

```bash
# HOST — Ubuntu 22.04, terminal C
cd ~/fastlio-px4-integration
./scripts/build_gz_sensor_exporter.sh

cd ~/PX4-Autopilot/build/px4_sitl_default/rootfs
source ./gz_env.sh
export GZ_SIM_RESOURCE_PATH="$HOME/fastlio-px4-integration/gazebo_models:$HOME/fastlio-px4-integration/gazebo_worlds:${GZ_SIM_RESOURCE_PATH}"
export GZ_IP=127.0.0.1
# 4001 selects the existing stock X500 airframe; PX4_SIM_MODEL selects the
# project-owned Gazebo model deployed by the helper without editing PX4's
# stock model source.
PX4_SYS_AUTOSTART=4001 PX4_SIM_MODEL=gz_x500_fastlio \
  PX4_GZ_WORLD=fastlio_test \
  ../bin/px4
```

This direct PX4 command is intentional: `make px4_sitl gz_x500` hard-codes the
stock model name. The command above uses the already-built binary and PX4's
existing X500 airframe. PX4 spawns the instance as `x500_fastlio_0`; the
stationary sensor, FAST-LIO, and EKF fusion stages were runtime-verified.

## 4. Start the Gazebo Transport exporter

```bash
# HOST — Ubuntu 22.04, terminal D
cd ~/fastlio-px4-integration
./build/gazebo_bridge/gz_sensor_exporter \
  --world fastlio_test --model x500_fastlio_0 \
  --receiver-host 127.0.0.1 --receiver-port 19090
```

Expected raw Gazebo subscriptions:

```text
/clock
/world/fastlio_test/model/x500_fastlio_0/link/base_link/sensor/imu_sensor/imu
/world/fastlio_test/model/x500_fastlio_0/link/fastlio_lidar_link/sensor/fastlio_lidar/scan/points
/world/fastlio_test/pose/info             # validation only
```

## 5. Validate the ROS sensor boundary before FAST-LIO

```bash
# HOST → INSIDE fastlio_dev, terminal E
docker exec -it fastlio_dev bash
export ROS_MASTER_URI=http://127.0.0.1:11311
source /opt/ros/noetic/setup.bash
source /root/catkin_ws/devel/setup.bash
rostopic hz /gazebo_fastlio/imu
rostopic hz /gazebo_fastlio/points
rostopic echo -n 1 /clock
rostopic echo -n 1 /gazebo_fastlio/points
```

Do not continue if timestamps are zero, backwards, or from a wall-time epoch,
if the cloud lacks `x/y/z/intensity`, or if the scan is not vertically
structured. The exporter consumes Gazebo's native `PointCloudPacked` topic
(`/scan/points`), filters invalid returns, and sends XYZI directly; it makes no
LaserScan flattening-order assumption.

## 6. Start FAST-LIO and the verified downstream path

```bash
# HOST → INSIDE fastlio_dev, terminal F
docker exec -it fastlio_dev bash
export ROS_MASTER_URI=http://127.0.0.1:11311
source /opt/ros/noetic/setup.bash
source /root/catkin_ws/devel/setup.bash
roslaunch fast_lio mapping_gazebo_fastlio.launch rviz:=false
```

```bash
# HOST → INSIDE fastlio_dev, terminal G
docker exec -it fastlio_dev bash
export ROS_MASTER_URI=http://127.0.0.1:11311
source /opt/ros/noetic/setup.bash
source /root/catkin_ws/devel/setup.bash
rosrun fastlio_px4_bridge fastlio_to_mavros.py
```

```bash
# HOST → INSIDE fastlio_dev, terminal H
docker exec -it fastlio_dev bash
export ROS_MASTER_URI=http://127.0.0.1:11311
source /opt/ros/noetic/setup.bash
roslaunch mavros px4.launch fcu_url:="udp://:14540@127.0.0.1:14580"
```

The existing bridge remains pose-only and performs no numerical ENU/NED or
FLU/FRD conversion. MAVROS performs the conversion once.

## 7. Isolated EKF2 fusion test

Only after stationary FAST-LIO is stable, record current values. Set the
isolated-test values only if they are not already present, and restore a prior
value only when this test changed it:

```bash
# HOST → INSIDE fastlio_dev, another shell
export ROS_MASTER_URI=http://127.0.0.1:11311
source /opt/ros/noetic/setup.bash
rosrun mavros mavparam get EKF2_EV_CTRL
rosrun mavros mavparam get EKF2_GPS_CTRL
rosrun mavros mavparam set EKF2_EV_CTRL 3
rosrun mavros mavparam set EKF2_GPS_CTRL 0
```

Restore the recorded prior GPS setting when finished. The historic normal SITL
value recorded by Week 2 was `7`, but do not assume that remains the current
value.

The runtime validation recorded pre-existing `EKF2_EV_CTRL=3` and
`EKF2_GPS_CTRL=0`, so it made no parameter change. See the runtime report for
the direct ULog fusion evidence and the unresolved arming limitation.

Validate `vehicle_visual_odometry`, `estimator_status_flags`, and
`estimator_aid_src_ev_pos`: external position/height control must be active,
the aid source must report `fused=True`, and innovation rejection must be
false. Topic publication alone is insufficient.

## 8. Motion and one-state validation

Use a simulation-only PX4/Gazebo control method after a stable stationary test.
Do not run MARSIM or publish `/goal`. Capture settled samples before and after
each controlled motion:

```bash
# HOST → INSIDE fastlio_dev
export ROS_MASTER_URI=http://127.0.0.1:11311
source /opt/ros/noetic/setup.bash
source /root/catkin_ws/devel/setup.bash
python3 /root/catkin_ws/src/fastlio_px4_bridge/scripts/gazebo_fastlio_motion_probe.py
```

The probe records unique incoming messages only. Compare displacement of
`gazebo_ground_truth_enu` with `fastlio_enu` and `px4_local_enu`; never feed
the truth topic to PX4.

For a bounded PX4-controlled Gazebo movement, first run the project-owned
offboard step (simulation only), then run the passive probe at its settled
state. The target is MAVROS local ENU; this tool starts a 20 Hz setpoint stream
before requesting OFFBOARD and optionally arming. It neither contacts MARSIM
nor consumes ground truth:

```bash
# HOST → INSIDE fastlio_dev; example only, choose bounded test targets
python3 /root/catkin_ws/src/fastlio_px4_bridge/scripts/gazebo_px4_offboard_step.py \
  --x 1.0 --y 0.0 --z 1.0 --hold-seconds 5
```

## RViz diagnostic setup

RViz is optional and is not fusion evidence. Start it only from a ROS 1 shell
after the receiver and FAST-LIO are running. Set fixed frame to `camera_init`
for FAST-LIO output, then add:

```text
PointCloud2: /gazebo_fastlio/points       (raw converted Gazebo scan)
PointCloud2: /cloud_registered            (FAST-LIO registered scan)
Odometry:    /Odometry                    (FAST-LIO local pose)
TF:          camera_init → body
```

`fastlio_lidar_link` is the physical sensor label in the raw cloud. Launch the
project-owned physical mount TF in a separate ROS shell when visualizing both
raw and FAST-LIO data:

```bash
# HOST → INSIDE fastlio_dev
source /opt/ros/noetic/setup.bash
source /root/catkin_ws/devel/setup.bash
roslaunch fast_lio gazebo_fastlio_sensor_tf.launch
```

This provides only the SDF-derived `body → fastlio_lidar_link` transform; no
fake Gazebo-world-to-`camera_init` transform is required or provided.

## Rollback

Stop only this experiment's foreground processes. Return to the known-good
MARSIM path by following [estimator-only.md](estimator-only.md). The old
`mapping_marsim.launch`, `marsim.yaml`, MARSIM patches, and Week 2 probe were
not modified by this path.
