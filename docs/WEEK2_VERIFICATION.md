# Week 2 clean-start verification and learning note

## Scope and result

**EXPERIMENTALLY-VERIFIED (2026-09-09):** the existing estimator-only path was
restarted from clean PX4, MARSIM, FAST-LIO, bridge, and MAVROS processes. PX4
was unarmed. It accepted and fused FAST-LIO-derived external position and
height. This is not a PX4-controlled LiDAR simulation: MARSIM's `/goal`
controller and PX4 `gz_x500` remain independent dynamics systems.

## Source of truth and deployment

`bridge/fastlio_to_mavros.py` in this repository is canonical. At verification
time it was byte-identical to the live host file
`~/ros1_fastlio_ws/src/fastlio_px4_bridge/scripts/fastlio_to_mavros.py`.
That host workspace is Docker-bind-mounted as `/root/catkin_ws` in
`fastlio_dev`; `rosrun fastlio_px4_bridge fastlio_to_mavros.py` therefore runs
the deployed canonical content.

Use `scripts/deploy_bridge.sh --check` before launching. After a deliberate
repository edit, `--apply` saves a timestamped pre-deploy copy through the
running container and deploys the bridge. The FAST-LIO and MARSIM changes are
small upstream patches, not copied source trees; their current live values
were inspected before this run and matched the patch intent.

## Clean-start runtime contract

| Item | Observed value | Evidence |
|---|---|---|
| Container networking | `fastlio_dev` and `marsim_dev`: Docker `host` mode | EXPERIMENTALLY-VERIFIED inspection |
| ROS path | `ROS_MASTER_URI=http://127.0.0.1:11311` in each actual launch command | EXPERIMENTALLY-VERIFIED process inspection |
| MAVLink path | MAVROS `udp://:14540@127.0.0.1:14580`; PX4 listens on IPv4 `0.0.0.0:14580` | EXPERIMENTALLY-VERIFIED |
| FAST-LIO inputs | `/quad0_pcl_render_node/sensor_cloud`, `/quad_0/imu` | EXPERIMENTALLY-VERIFIED node/parameter inspection |
| FAST-LIO config | `lidar_type=4`, `time_sync_en=false`, `time_offset_lidar_to_imu=0.0`, `pcd_save_en=false` | EXPERIMENTALLY-VERIFIED parameters |
| CPU renderer | VLP32 enabled, MiniCF disabled | EXPERIMENTALLY-VERIFIED parameters |
| Clean-run rates | IMU 193.949 Hz; cloud 5.432 Hz; FAST-LIO 5.486 Hz; bridge 5.672 Hz | EXPERIMENTALLY-VERIFIED, short `rostopic hz` windows |
| Cloud structure | `PointCloud2`, width 47,589, four fields, 32-byte point step | EXPERIMENTALLY-VERIFIED |

No rosbag or PCD was created. The pre-existing PCD setting remains disabled.

## Bounded localization measurements

Each row is a median after a 7-second settle period (10 seconds for the return
stationary sample). Values are metres. FAST-LIO begins at its own initialized
origin, so compare displacement rather than absolute MARSIM Z.

**Sampling correction:** the original probe used for these historical rows
polled the latest received values at 20 Hz. FAST-LIO and the bridge published
at roughly 5–6 Hz, so its old `sample_count` described polling iterations, not
independent ROS messages; repeated latest values could affect a median's
weighting. This does not invalidate the displacement directions, direct
coordinate check, or independent PX4 aid-source fusion evidence below. The
current probe records each new message once in subscriber callbacks and reports
per-topic `sample_counts` plus header-timestamp-derived message rates for all
future measurements.

| Absolute MARSIM reference | FAST-LIO / bridge ENU median | MAVROS PX4-local ENU median |
|---|---:|---:|
| `(0, 0, 1)` baseline | `(-0.0007, -0.0055, -0.0052)` | `(-0.0009, -0.0058, 0.2846)` |
| `(1, 0, 1)` | `(1.0073, -0.0110, 0.0091)` | `(0.9379, -0.0092, 0.4333)` |
| `(1, 1, 1)` | `(1.0077, 0.9915, 0.0143)` | `(1.0077, 0.9255, 0.3334)` |
| `(1, 1, 1.5)` | `(1.0059, 0.9914, 0.5269)` | `(1.0062, 0.9927, 0.4968)` |
| returned `(0, 0, 1)` | `(0.0069, -0.0116, 0.0187)` | `(0.0073, -0.0107, 0.0235)` |

The return FAST-LIO displacement from baseline is approximately
`(+0.0076, -0.0061, +0.0239)` m after the sequence: bounded rather than the
prior catastrophic divergence. The +X, +Y, and +Z increments have the expected
directions and approximately correct scale. PX4-local output followed the
independent external-localization input in X/Y/Z; it must not be interpreted as
motion of the MARSIM vehicle.

## PX4 interface and fusion evidence

**SOURCE-PROVEN:** the bridge subscribes to `/Odometry` and publishes
`geometry_msgs/PoseWithCovarianceStamped` on `/mavros/vision_pose/pose_cov`
([bridge source](../bridge/fastlio_to_mavros.py)). It preserves the input pose,
covariance, and timestamp; it assigns the local-world semantic `map`. It does
not transmit FAST-LIO's zero twist and does no numeric coordinate conversion.

**EXPERIMENTALLY-VERIFIED:** a live FAST-LIO sample had
`camera_init → body`; the corresponding bridge message had `frame_id: map` and
the same pose/covariance (observed at adjacent 5–6 Hz samples). At the returned
pose, bridge ENU was approximately `(0.0069, -0.0116, 0.0187)`. PX4
`vehicle_visual_odometry` was `(-0.01157, 0.00698, -0.01866)` in NED: the
expected `(E, N, -U)` conversion performed once by MAVROS.

PX4 direct uORB evidence from the fresh run:

- `estimator_status_flags.cs_ev_pos=True`, `cs_ev_hgt=True`, and
  `cs_gnss_pos=False`.
- `estimator_aid_src_ev_pos.fused=True`, `innovation_rejected=False`, with
  innovation `(-0.00022, +0.00013)` m and variance `(0.01255, 0.01255)`.
- `vehicle_visual_odometry.velocity` was `NaN`, intentionally: this is a
  pose-only interface, not fabricated external velocity.

This distinguishes estimator fusion from message reception. MAVROS and PX4
are not asked to make permissive acceptance decisions beyond the documented
external-position/height settings.

During external-motion segments PX4 also reported an unarmed preflight warning
that horizontal position was unstable. That is expected in this estimator-only
arrangement: EKF2 is being moved by MARSIM-derived external vision while the
independent `gz_x500` physical model remains stationary. No arming or flight
was attempted, and the warning is a reminder not to treat this as closed loop.

## Parameter state

Before the clean run and after it, PX4 reported:

```text
EKF2_EV_CTRL=3
EKF2_GPS_CTRL=0
EKF2_EVP_NOISE=0.1
EKF2_EVA_NOISE=0.1
```

No parameter was changed during this run; no restoration action was required.
`EKF2_GPS_CTRL=0` is the active, isolated estimator-only test configuration.
To return to the earlier normal SITL setting recorded in the original report,
use `rosrun mavros mavparam set EKF2_GPS_CTRL 7` deliberately after the test.

## What each component means

- MARSIM supplies the simulated LiDAR, IMU, and a dynamics-reference odometry
  topic. Its `/goal` moves MARSIM, not PX4.
- FAST-LIO estimates a local trajectory from those LiDAR/IMU streams.
  `camera_init` is its initialized local world and `body` is its body/IMU
  child frame. The tested axes are experimentally aligned with MARSIM's
  ENU-like axes; no universal `camera_init == map` transform has been claimed.
- The pose-only bridge changes only the ROS message representation and local
  world label. `PoseWithCovarianceStamped` is appropriate because FAST-LIO
  supplies pose/covariance while its Odometry twist is zero; copying that
  twist into an external-odometry interface would falsely imply velocity.
- MAVROS converts ROS ENU/FLU pose into PX4 NED/FRD and emits MAVLink
  `VISION_POSITION_ESTIMATE`. PX4 receives this as `vehicle_visual_odometry`.
- EKF2 fusion is established by control flags plus a current aid source with a
  recent `time_last_fuse`, `fused=True`, and no innovation rejection—not by a
  ROS publisher, MAVROS connection, or QGroundControl display alone.

The source locations supporting FAST-LIO frame publication, MARSIM reference
selection, MAVROS/PX4 interface choice, and EKF2 consumption are recorded in
[the main verification report](FASTLIO_PX4_REPORT.md).

## QGroundControl display check

**EXPERIMENTALLY-VERIFIED, qualitative (2026-09-09):** in QGroundControl
**Analyze Tools → MAVLink Inspector → `LOCAL_POSITION_NED`**, initial horizontal
NED X/Y were approximately zero. Commanding MARSIM approximately +1 m in its
X direction made NED Y increase to approximately +1 m while NED X stayed near
zero; returning MARSIM returned horizontal position approximately to zero. This
agrees with the established ENU +X → NED +Y mapping.

Z fluctuated more noticeably, informally around -0.4 to +0.4 m, and VZ stayed
roughly near zero with informal magnitude up to about 0.1 m/s. These were
visual observations, not synchronized logged accuracy measurements. No
screenshot was captured.

Selecting QGroundControl's **Not Ready** indication showed **Waiting for
parameters...**. That QGroundControl readiness/parameter-display issue is
separate from the verified PX4 external-vision fusion: the quantitative uORB
control flags and aid-source evidence remain the primary evidence.

The estimator-only localization-fusion milestone is complete. MARSIM and PX4
Gazebo X500 still have independent vehicle dynamics; a coupled PX4-controlled
LiDAR simulator is a later architecture milestone, not unfinished Week 2 work.
