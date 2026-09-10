# FAST-LIO2 → PX4 external-localization verification (2026-09-09)

## Result

**EXPERIMENTALLY VERIFIED, estimator-only:** FAST-LIO local pose reached PX4
through MAVROS and EKF2 fused it. This is **not** a closed-loop vehicle
simulation: MARSIM and `gz_x500` are separate dynamics systems.

```
MARSIM dynamics (authoritative for LiDAR/IMU) -- ROS IPv4 --> FAST-LIO2
  /quad_0/imu + /quad0_pcl_render_node/sensor_cloud             |
                                                                v
                     local ENU/FLU PoseWithCovarianceStamped --> MAVROS
                                                                |
          VISION_POSITION_ESTIMATE, ENU/NED + FLU/FRD once ----> PX4 EKF2

PX4 gz_x500 has separate sensors/dynamics; it was unarmed throughout.
```

Containers use Docker `host` networking. The running ROS master is shared in
the host namespace on port 11311; use `ROS_MASTER_URI=http://127.0.0.1:11311`
in clean launch shells (not `localhost`) to make the intended IPv4 route
explicit. MAVROS' existing, verified endpoint is
`udp://:14540@127.0.0.1:14580`; this is valid because MAVROS and PX4 run in the
same host network namespace.

## Architecture decision

1. The old `/mavros/odometry/out` bridge was rejected for this test. It copied
   a zero FAST-LIO twist and arbitrary FAST-LIO frame IDs into MAVROS ODOMETRY,
   while the local `camera_init` tree has no proven transform to MAVROS `map`.
2. The selected interface is MAVROS 1.20.1 `vision_pose/pose_cov`, which emits
   MAVLink `VISION_POSITION_ESTIMATE`. It is the simplest installed, supported
   pose-only interface and avoids inventing velocity.
3. The bridge preserves the FAST-LIO pose/covariance and only makes the local
   world semantic explicit as ROS `map`. MAVROS does the one required numeric
   ENU→NED and FLU→FRD conversion. No static TF and no arbitrary numeric offset
   were introduced.

## Root cause and repair

**SOURCE-PROVEN + EXPERIMENTALLY VERIFIED:** the CPU `mid360` MARSIM launch
selected `use_minicf_pattern=1` at
`marsim_ws/src/MARSIM/test_interface/launch/single_drone.xml:255-278`.
The live cloud contained exactly **16 points/scan** at about **6.1 Hz**. FAST-LIO
then diverged catastrophically. The existing VLP32 renderer pattern was selected
instead; live output became **47,589 points/scan**.

`FAST_LIO/config/marsim.yaml` also had `pcd_save_en: true` and `interval: -1`.
That is the source of the reported unbounded PCD/OOM risk; it is now disabled.

Relevant source evidence:

* FAST-LIO MARSIM preprocessing consumes `PointXYZI`, sets zero per-point
  curvature, and is intentionally scan-timestamped:
  `FAST_LIO/src/preprocess.cpp:458-481` and
  `FAST_LIO/src/laserMapping.cpp:396-397`.
* FAST-LIO publishes local `camera_init → body` at
  `FAST_LIO/src/laserMapping.cpp:589-619`.
* The CPU renderer creates the cloud from the MARSIM dynamics odometry at
  `local_sensing/src/pointcloud_render_node.cpp:1736-1785`; its published
  `sensor_pose` applies a different configured sensor-to-body matrix, so
  `/quad_0/lidar_slam/odom` is the reference used here.
* PX4 v1.18.0-beta1-457-g0bdf8c2fb0 accepts `VISION_POSITION_ESTIMATE` as
  `vehicle_visual_odometry` in
  `src/modules/mavlink/mavlink_receiver.cpp:1488-1523`. EKF2 consumes it in
  `src/modules/ekf2/EKF2.cpp:2397-2541`.

## Interface contract

| Boundary | Contract |
|---|---|
| FAST-LIO | `/Odometry`, `camera_init → body`; local initialized world, experimentally aligned in axes with MARSIM's ENU-like world; origin is at FAST-LIO initialization. |
| Bridge | `/mavros/vision_pose/pose_cov`, stamped FAST-LIO pose; pose-only (no false velocity). `map` means local world, not an optical camera. |
| MAVROS | Installed 1.20.1 vision plugin converts ENU pose to NED and FLU attitude to FRD, then sends `VISION_POSITION_ESTIMATE`. |
| PX4 | Receives `vehicle_visual_odometry` in pose frame NED. `EKF2_EV_CTRL=3`: horizontal and vertical position only; yaw/velocity intentionally not fused. |

FAST-LIO provides a full 6×6 covariance. PX4's installed EKF2 uses reported
variance but lower-bounds it by `EKF2_EVP_NOISE=0.1 m` and
`EKF2_EVA_NOISE=0.1 rad` (`params_external_vision.yaml`); no artificial
overconfidence was added by the bridge.

## Measurements

All values are metres. FAST-LIO Z is relative to its initialized origin; MARSIM
starts at Z=1, hence compare displacement.

| Settled MARSIM reference | FAST-LIO `camera_init` pose |
|---|---|
| (2.000, 0.000, 1.000) | (2.003, -0.011, 0.019) |
| (2.000, 2.000, 1.000) | (1.998, 1.981, 0.014) |
| (2.000, 2.000, 2.000) | (2.000, 1.988, 1.026) |
| returned (0.000, 0.000, 1.000) | live (0.003, -0.017, 0.025) |

Stationary 29.2 s: FAST-LIO remained near `(-0.003,-0.006,-0.005)` with about
196 MB RSS. The old sparse input had already diverged to tens of millions of
metres before the repair.

PX4 estimator-only +X test, with `EKF2_GPS_CTRL=0` for isolation:

* FAST-LIO: `(1.003, -0.017, 0.029)`; MARSIM reference: `(1.000,0.000,1.000)`.
* PX4 received `vehicle_visual_odometry.position = (-0.017,1.003,-0.029)` in
  NED, exactly the expected MAVROS conversion.
* PX4 `vehicle_odometry = (0.030,1.010,0.067)` NED. MAVROS reports it back as
  ENU `(1.010,0.030,-0.050)`.
* `estimator_status` control bits showed `EV_POS=True`, `EV_HGT=True`,
  `GNSS_POS=False`; `estimator_aid_src_ev_pos.fused=True` and
  `innovation_rejected=False`.

This is fusion evidence, not just topic reception. GPS was enabled before this
isolated test and has been changed to `EKF2_GPS_CTRL=0`; set it back to `7` if
returning to the prior PX4 SITL configuration.

## Changed files and artifacts

* `FAST_LIO/config/marsim.yaml`: disabled unbounded PCD saving.
* `test_interface/launch/single_drone.xml`: CPU mid360 path now uses VLP32
  pattern, not MiniCF.
* `fastlio_px4_bridge/scripts/fastlio_to_mavros.py`: pose/covariance bridge.
* `bags/pre_fix_sparse_divergence.bag` (5.5 MB),
  `bags/dense_stationary_fastlio.bag` (261 MB), and
  `bags/dense_motion_fastlio.bag` (499 MB).

## Reproduction

In each container shell use the explicit IPv4 master:

```bash
export ROS_MASTER_URI=http://127.0.0.1:11311
source /opt/ros/noetic/setup.bash
```

MARSIM container:

```bash
export MARSIM_WS=/root/marsim_ws   # adjust to the mounted MARSIM workspace
source "$MARSIM_WS/devel/setup.bash"
roslaunch test_interface single_drone_mid360.launch
```

FAST-LIO container:

```bash
export FASTLIO_WS=/root/catkin_ws  # adjust to the mounted FAST-LIO workspace
export INTEGRATION_REPO=~/fastlio-px4-integration  # mount/copy this repository
source "$FASTLIO_WS/devel/setup.bash"
roslaunch fast_lio mapping_marsim.launch rviz:=false
python3 "$INTEGRATION_REPO/bridge/fastlio_to_mavros.py"
```

MAVROS (same host namespace as PX4):

```bash
roslaunch mavros px4.launch fcu_url:="udp://:14540@127.0.0.1:14580"
```

For the explicit, unarmed estimator-only fusion test:

```bash
rosrun mavros mavparam set EKF2_EV_CTRL 3
rosrun mavros mavparam set EKF2_GPS_CTRL 0
```

## Limitations

No full closed-loop claim is made. `/goal` controls MARSIM, while PX4 controls
the independent Gazebo X500. The verified PX4 result is therefore an
external-localization estimator integration, not a physically coupled flight.
To claim end-to-end control, replace MARSIM's cascade controller/dynamics or
the Gazebo sensor pipeline so PX4 actuator output, IMU/LiDAR, FAST-LIO, and
vehicle motion share one authoritative state.

QGroundControl was deliberately not treated as fusion evidence in this initial
run. The PX4 uORB flags, aid-source status, and numeric vehicle odometry above
are the fusion evidence. A later qualitative display check is recorded in
`docs/WEEK2_VERIFICATION.md`; it does not replace this quantitative evidence.
