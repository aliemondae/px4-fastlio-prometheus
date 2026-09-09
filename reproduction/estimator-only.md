# Estimator-only reproduction

These commands assume the verified Docker host-network arrangement and a
shared ROS master. They do not create a coupled flight simulation.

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
export INTEGRATION_REPO=~/fastlio-px4-integration  # mount or copy it into the container
source /opt/ros/noetic/setup.bash
python3 "$INTEGRATION_REPO/bridge/fastlio_to_mavros.py"
```

MAVROS container shell:

```bash
export ROS_MASTER_URI=http://127.0.0.1:11311
source /opt/ros/noetic/setup.bash
roslaunch mavros px4.launch fcu_url:="udp://:14540@127.0.0.1:14580"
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
