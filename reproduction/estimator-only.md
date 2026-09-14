# Estimator-only reproduction

This guide reproduces the verified **estimator-only** integration. It assumes
the configured `marsim_dev` and `fastlio_dev` development containers and their
workspaces already exist; this repository does not yet provide a from-zero
Docker image build. ROS Noetic is inside the containers, not on the Ubuntu
host. MARSIM and PX4 `gz_x500` remain independent dynamics systems.

Use explicit IPv4 `127.0.0.1` throughout. Do not substitute IPv6 addresses.

## HOST — Ubuntu 22.04: clean-start inspection

Containers can remain running between sessions. Starting a container is
separate from starting its ROS nodes. In a fresh host terminal, inspect before
launching another copy:

```bash
docker ps -a --filter name=marsim_dev --filter name=fastlio_dev
ps -eo pid=,etime=,args= | grep -E '/PX4-Autopilot/build/px4_sitl_default/bin/[p]x4|(^| )[g]z sim( |$)|[Q]GroundControl' || true
```

The PX4 match intentionally uses its exact build path. Do **not** use broad
commands such as `pkill -f px4`: they can also match MAVROS and the custom
bridge because their paths contain `px4`.

When restarting is actually needed, stop the known foreground PX4 launch with
Ctrl+C in the terminal that owns it. For a stale process, inspect its full
command first and only then target that exact PID, for example:

```bash
kill -TERM <specifically-inspected-pid>
```

Do not use blanket kill commands. A stale `gz sim` server can cause confusing
PX4/Gazebo startup behavior. After it is explicitly identified and stopped,
the normal PX4 command below again launches both simulator and GUI.

Start a stopped container only when necessary:

```bash
docker start marsim_dev   # only if docker ps -a shows it is stopped
docker start fastlio_dev  # only if docker ps -a shows it is stopped
```

## HOST — Ubuntu 22.04: versioned bridge check

`bridge/fastlio_to_mavros.py` in this repository is the canonical bridge. The
host workspace `~/ros1_fastlio_ws` is bind-mounted into `fastlio_dev` as
`/root/catkin_ws`; ROS runs the deployed bridge at
`/root/catkin_ws/src/fastlio_px4_bridge/scripts/fastlio_to_mavros.py`.

Before launching, compare the deployed file without changing it:

```bash
export PROJECT_ROOT=/path/to/your/consolidated-repository
cd "$PROJECT_ROOT"
./scripts/deploy_bridge.sh --check
```

After an intentional repository edit, deploy explicitly—not automatically:

```bash
./scripts/deploy_bridge.sh --apply
```

`--apply` saves a timestamped `.pre-deploy.*` backup before copying through
`fastlio_dev`. The FAST-LIO and MARSIM edits remain represented by the patches
in `patches/`; do not reapply them to an already-patched workspace. No plain
`mount` command is part of this verified launch procedure.

## HOST — Ubuntu 22.04: PX4 SITL and Gazebo

Open a dedicated host terminal:

```bash
cd ~/PX4-Autopilot
make px4_sitl gz_x500
```

This is the normal launch: it starts PX4 SITL, the Gazebo server, and the
Gazebo GUI. `gz sim -g` is only a diagnostic/fallback for attaching a GUI to
an already-running Gazebo server; it is not a normal required command.

## HOST → INSIDE `marsim_dev`: MARSIM LiDAR and IMU

In a second host terminal, enter the existing container:

```bash
docker exec -it marsim_dev bash
```

Then, **inside `marsim_dev`**, run:

```bash
export ROS_MASTER_URI=http://127.0.0.1:11311
export MARSIM_WS=/root/marsim_ws
source /opt/ros/noetic/setup.bash
source "$MARSIM_WS/devel/setup.bash"
roslaunch test_interface single_drone_mid360.launch
```

## HOST → INSIDE `fastlio_dev`: FAST-LIO2

In a third host terminal, enter the existing container:

```bash
docker exec -it fastlio_dev bash
```

Then, **inside `fastlio_dev`**, run:

```bash
export ROS_MASTER_URI=http://127.0.0.1:11311
source /opt/ros/noetic/setup.bash
source /root/catkin_ws/devel/setup.bash
roslaunch fast_lio mapping_marsim.launch rviz:=false
```

## HOST → INSIDE `fastlio_dev`: bridge

In another host terminal, enter a separate shell in the same running
container:

```bash
docker exec -it fastlio_dev bash
```

Then, **inside `fastlio_dev`**, run:

```bash
export ROS_MASTER_URI=http://127.0.0.1:11311
source /opt/ros/noetic/setup.bash
source /root/catkin_ws/devel/setup.bash
rosrun fastlio_px4_bridge fastlio_to_mavros.py
```

The canonical bridge remains:

```text
/Odometry (nav_msgs/Odometry)
  -> /mavros/vision_pose/pose_cov (geometry_msgs/PoseWithCovarianceStamped)
```

It preserves FAST-LIO timestamp, pose, and covariance, labels the local-world
semantic `map`, sends no twist, and performs no numerical ENU/NED or FLU/FRD
conversion. MAVROS performs those conversions once.

## HOST → INSIDE `fastlio_dev`: MAVROS

In one more host terminal, enter another shell in `fastlio_dev`:

```bash
docker exec -it fastlio_dev bash
```

Then, **inside `fastlio_dev`**, run:

```bash
export ROS_MASTER_URI=http://127.0.0.1:11311
source /opt/ros/noetic/setup.bash
roslaunch mavros px4.launch fcu_url:="udp://:14540@127.0.0.1:14580"
```

This endpoint is valid for the verified host-network arrangement: MAVROS and
PX4 share the host network namespace.

## HOST → INSIDE `fastlio_dev`: isolated, unarmed fusion settings

Use a further `fastlio_dev` shell only after FAST-LIO is stable and MAVROS is
connected:

```bash
docker exec -it fastlio_dev bash
```

Then, **inside `fastlio_dev`**, record and configure the isolated test:

```bash
export ROS_MASTER_URI=http://127.0.0.1:11311
source /opt/ros/noetic/setup.bash
rosrun mavros mavparam get EKF2_EV_CTRL
rosrun mavros mavparam get EKF2_GPS_CTRL
rosrun mavros mavparam set EKF2_EV_CTRL 3
rosrun mavros mavparam set EKF2_GPS_CTRL 0
```

`EKF2_EV_CTRL=3` enables external horizontal and vertical position only; it
does not enable external velocity or yaw. The verified isolated-test state is
`EKF2_GPS_CTRL=0`. If returning to the earlier normal SITL GPS setting recorded
by this project, deliberately run:

```bash
rosrun mavros mavparam set EKF2_GPS_CTRL 7
```

PX4 evidence must show more than message reception: inspect
`vehicle_visual_odometry`, `estimator_status_flags`, and
`estimator_aid_src_ev_pos` for external position/height control, a current
fusion time, `fused=True`, and no innovation rejection.

## HOST — Ubuntu 22.04: QGroundControl

In a host terminal, normally launch the existing AppImage:

```bash
cd ~/Downloads
./QGroundControl-x86_64.AppImage
```

If a Qt display freeze occurs, the following was a successful troubleshooting
fallback on this host; it is not required for normal systems:

```bash
QT_QPA_PLATFORM=xcb ./QGroundControl-x86_64.AppImage
```

## HOST — Ubuntu 22.04: optional bounded motion check

The versioned probe publishes only MARSIM `/goal` and prints medians from
**unique incoming ROS messages**. It neither commands PX4 nor records bags nor
changes parameters. Copy it to the already-running container and run a small
test from the host:

```bash
docker cp "$PROJECT_ROOT/scripts/fastlio_motion_probe.py" fastlio_dev:/tmp/fastlio_motion_probe.py
docker exec fastlio_dev bash -lc 'source /opt/ros/noetic/setup.bash; source /root/catkin_ws/devel/setup.bash; export ROS_MASTER_URI=http://127.0.0.1:11311; python3 /tmp/fastlio_motion_probe.py --goal 1 0 1 --settle-seconds 7 --sample-seconds 2'
```

`sample_counts` now reports per-topic independent messages, and
`observed_message_rates_hz` uses their ROS header timestamps. Compare
FAST-LIO displacement with MARSIM reference displacement, not their absolute
Z origins. Return MARSIM to its nominal start after the check:

```bash
docker exec fastlio_dev bash -lc 'source /opt/ros/noetic/setup.bash; source /root/catkin_ws/devel/setup.bash; export ROS_MASTER_URI=http://127.0.0.1:11311; python3 /tmp/fastlio_motion_probe.py --goal 0 0 1 --settle-seconds 7 --sample-seconds 2'
```
