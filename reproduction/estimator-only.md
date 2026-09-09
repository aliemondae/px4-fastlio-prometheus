# Estimator-only reproduction

These commands assume the verified Docker host-network arrangement and a
shared ROS master. They do not create a coupled flight simulation.

## Versioned source of truth and deployment

Edit `bridge/fastlio_to_mavros.py` only in this repository. The live host
workspace `~/ros1_fastlio_ws` is bind-mounted into `fastlio_dev`
as `/root/catkin_ws`, so ROS runs its deployed copy at
`/root/catkin_ws/src/fastlio_px4_bridge/scripts/fastlio_to_mavros.py`.

Before a launch, run on the host:

```bash
cd ~/fastlio-px4-integration
./scripts/deploy_bridge.sh --check
```

After an intentional repository edit, deploy it explicitly:

```bash
./scripts/deploy_bridge.sh --apply
```

`--apply` makes a timestamped `.pre-deploy.*` backup in the catkin package
before copying through the existing `fastlio_dev` container. Restart only the
bridge node afterwards. The two upstream modifications remain represented by
the patches in `patches/`; do not reapply them to an already-patched workspace.

## One clean shell per component

PX4 host:

```bash
cd ~/PX4-Autopilot
make px4_sitl gz_x500
```

MARSIM container:

```bash
export ROS_MASTER_URI=http://127.0.0.1:11311
export MARSIM_WS=/root/marsim_ws   # adjust if your container uses another mount
source /opt/ros/noetic/setup.bash
source "$MARSIM_WS/devel/setup.bash"
roslaunch test_interface single_drone_mid360.launch
```

FAST-LIO container:

```bash
export ROS_MASTER_URI=http://127.0.0.1:11311
export FASTLIO_WS=/root/catkin_ws  # adjust if your container uses another mount
source /opt/ros/noetic/setup.bash
source "$FASTLIO_WS/devel/setup.bash"
roslaunch fast_lio mapping_marsim.launch rviz:=false
```

Bridge container shell:

```bash
export ROS_MASTER_URI=http://127.0.0.1:11311
source /opt/ros/noetic/setup.bash
source /root/catkin_ws/devel/setup.bash
rosrun fastlio_px4_bridge fastlio_to_mavros.py
```

MAVROS container shell:

```bash
export ROS_MASTER_URI=http://127.0.0.1:11311
source /opt/ros/noetic/setup.bash
roslaunch mavros px4.launch fcu_url:="udp://:14540@127.0.0.1:14580"
```

## Optional bounded motion check

The versioned probe publishes only MARSIM's `/goal` and prints medians; it does
not command PX4, record bags, or change parameters. From the host, with the
stack already running:

```bash
docker cp ~/fastlio-px4-integration/scripts/week2_motion_probe.py fastlio_dev:/tmp/week2_motion_probe.py
docker exec fastlio_dev bash -lc 'source /opt/ros/noetic/setup.bash; source /root/catkin_ws/devel/setup.bash; export ROS_MASTER_URI=http://127.0.0.1:11311; python3 /tmp/week2_motion_probe.py --goal 1 0 1 --settle-seconds 7 --sample-seconds 2'
```

Compare FAST-LIO displacement to MARSIM reference displacement, not their
absolute Z origins. Return MARSIM to its nominal start after the check:

```bash
docker exec fastlio_dev bash -lc 'source /opt/ros/noetic/setup.bash; source /root/catkin_ws/devel/setup.bash; export ROS_MASTER_URI=http://127.0.0.1:11311; python3 /tmp/week2_motion_probe.py --goal 0 0 1 --settle-seconds 7 --sample-seconds 2'
```

## Isolated, unarmed fusion test

After a stable FAST-LIO pose is present, enable position and height EV fusion.
Disable GPS only to isolate the otherwise independent Gazebo vehicle's GPS
aiding during this test:

```bash
rosrun mavros mavparam set EKF2_EV_CTRL 3
rosrun mavros mavparam set EKF2_GPS_CTRL 0
```

Expected PX4 evidence: `vehicle_visual_odometry` updates; estimator-status
control bits `EV_POS` and `EV_HGT` are true; the EV aid source reports fusion
without innovation rejection.

Restore the prior verified PX4 SITL GPS setting after the isolated test:

```bash
rosrun mavros mavparam set EKF2_GPS_CTRL 7
```

`EKF2_EV_CTRL=3` means horizontal and vertical external-position fusion only;
no external velocity or yaw is enabled.
