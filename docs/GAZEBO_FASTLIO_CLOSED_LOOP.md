# Gazebo FAST-LIO single-authoritative-vehicle runtime validation

## Final status

**PARTIALLY VERIFIED.** Stages A–G passed for a stationary vehicle: one PX4
Gazebo X500 produced the raw IMU/LiDAR used by FAST-LIO, and the existing
FAST-LIO → MAVROS → PX4 EKF2 path fused that result. Stage H, PX4-controlled
motion, is blocked because PX4 temporarily rejected simulated arming. This is
not yet a fully closed-loop motion-verified simulation or real-flight result.

MARSIM was not launched or used. No `/goal` was sent. Gazebo truth was exposed
only as a diagnostic ROS topic and was never supplied to MAVROS or PX4.

| Stage | Result |
|---|---|
| A — custom PX4/Gazebo vehicle | **PASSED** |
| B — raw Gazebo IMU / 3-D LiDAR | **PASSED** |
| C — Gazebo Transport → ROS 1 | **PASSED after bridge fix** |
| D — sensor frame / geometry contract | **PASSED numerically; no RViz screenshot** |
| E — stationary FAST-LIO | **PASSED** |
| F — bridge + MAVROS | **PASSED** |
| G — PX4 EKF2 EV fusion | **PASSED** |
| H — PX4-controlled same-vehicle motion | **BLOCKED: arming rejected** |

## Architecture actually tested

```text
PX4 SITL → motor commands → Gazebo x500_fastlio_0 (one vehicle state)
                                  ├─ raw FLU IMU
                                  └─ native 3-D PointCloudPacked
                                             │ gz-transport13
                                             v
host gz_sensor_exporter → TCP 127.0.0.1:19090 → fastlio_dev ROS 1 receiver
                                             │ /clock, Imu, PointCloud2 XYZI
                                             v
FAST-LIO /Odometry → existing pose bridge → MAVROS → VISION_POSITION_ESTIMATE
                                                        │
                                                        v
                                                  same PX4 EKF2
```

The bridge remains pose-only and does no ENU/NED or FLU/FRD numerical
conversion. MAVROS performs ROS ENU/FLU → PX4 NED/FRD exactly once.

## Runtime corrections made

| File | Reason |
|---|---|
| `gazebo_worlds/fastlio_test.sdf` | PX4 `default.sdf` is only ground/sun; added compact asymmetric walls, pillar, and blocks for LIO constraints. |
| `scripts/deploy_gazebo_fastlio_world.sh` | Deploys canonical project world and custom model to dedicated PX4 resource paths with backups; stock PX4 assets remain untouched. |
| `gazebo_models/x500_fastlio/model.sdf` | World no longer embeds a duplicate vehicle; PX4 spawns `x500_fastlio_0`. |
| `gazebo_bridge/gz_sensor_exporter.cpp` | Replaced unverified LaserScan reconstruction with Gazebo's native `PointCloudPacked` `/scan/points`. |
| `gazebo_bridge/gazebo_ros1_receiver.py` | Replaced per-float Python conversion with bulk conversion, resolving real bridge stalls. |
| `launch/gazebo_fastlio_sensor_tf.launch` | Adds the real SDF-derived `body → fastlio_lidar_link` static transform only. |
| `scripts/deploy_gazebo_fastlio_assets.sh` | Supports container-mediated deployment to a container-owned bind mount. |
| `scripts/gazebo_px4_offboard_step.py` | Explicit, bounded, simulation-only PX4 movement tool; no MARSIM/truth input. |

The MARSIM Week 2 fallback files and docs were not deleted or repurposed.

## Sensor, clock, and frame evidence

### SOURCE-PROVEN

The custom LiDAR is physically mounted at `(0.12, 0, 0.16)` m from
`base_link`, with identity rotation. It uses 1,800 horizontal samples over
360°, 32 vertical channels from −25° to +15°, 57,600 nominal slots, 10 Hz,
0.5–50 m range, and 0.005 m Gaussian noise. FAST-LIO uses the same physical
extrinsic and keeps PCD saving disabled.

The physical frame contract is:

```text
Gazebo world: ENU
base_link / IMU: vehicle body, raw FLU
fastlio_lidar_link: physical LiDAR mount
camera_init → body: FAST-LIO initialized local relation
```

No world-to-`camera_init` TF was invented. The queried physical TF was
translation `[0.120, 0.000, 0.160]` with identity rotation.

### EXPERIMENTALLY VERIFIED

PX4 reported `world: fastlio_test, model: x500_fastlio_0`. Raw topics from that
model were:

```text
/world/fastlio_test/model/x500_fastlio_0/link/base_link/sensor/imu_sensor/imu
  gz.msgs.IMU
/world/fastlio_test/model/x500_fastlio_0/link/fastlio_lidar_link/sensor/fastlio_lidar/scan/points
  gz.msgs.PointCloudPacked
```

The native cloud had simulation stamp `53.552 s`, frame `fastlio_lidar_link`,
height 32, width 1800, point step 32, FLOAT32 `x/y/z/intensity` at offsets
0/4/8/16, plus `ring` UINT16. The exporter validates that layout, filters
non-finite points, and sends XYZI directly; it makes no LaserScan-order
assumption. The raw IMU was `base_link`, near identity at rest, and about
`+9.806 m/s²` on Z: raw Gazebo FLU, not PX4's later internal FRD copy.

Gazebo timestamps are copied to `/clock`, IMU/cloud/truth headers.
`use_sim_time=true`, FAST-LIO `time_sync_en=false`, and offset `0.0` were used.
Measured rates after the repair:

| Stream | Rate | Timing evidence |
|---|---:|---|
| `/clock` | ~223.9 Hz | 0.004–0.036 s |
| `/gazebo_fastlio/imu` | ~250.2 Hz | max 0.048 s |
| `/gazebo_fastlio/points` | ~10.0 Hz | 0.056–0.140 s |
| `/Odometry` | ~10.0 Hz | LiDAR cadence |
| bridge pose | ~10.0 Hz | FAST-LIO cadence |
| PX4 MAVROS odometry | ~30.0 Hz | estimator output |

Before bulk conversion, the dense cloud was handled one float at a time in
Python: cloud delivery was 5–6 Hz and IMU/clock gaps reached ~0.8–1.0 s. This
was a measured transport-boundary issue, not FAST-LIO. After repair, a ROS
cloud had 49,779 finite XYZI points (`height=1`, `point_step=16`).

## FAST-LIO result

FAST-LIO initialized and published stable output. A 12-second unique-message
stationary probe measured 101 odometry messages at 10.0 Hz with X/Y/Z span
0.0013 / 0.0002 / 0.0002 m. Diagnostic Gazebo truth had zero span. FAST-LIO
RSS was 187,844 KiB (~183 MiB); PCD accumulation remained disabled. No
post-initialization timing warning or catastrophic divergence was observed.

This proves bounded stationary behavior, not dynamic-motion accuracy.

## PX4 estimator evidence

The pre-existing parameter dump recorded:

```text
EKF2_EV_CTRL=3
EKF2_GPS_CTRL=0
COM_ARM_WO_GPS=1
COM_PREARM_MODE=0
```

No PX4 parameter was changed. A single early `mavparam get` raced MAVROS
parameter discovery; a later 1,127-parameter dump confirmed these values.

The closed ULog is deliberately outside Git:

```text
~/PX4-Autopilot/build/px4_sitl_default/rootfs/log/2026-09-11/08_10_06.ulg
```

It contains 4,742 `vehicle_visual_odometry` and 4,743
`estimator_aid_src_ev_pos` samples. The final aid sample had:

```text
fused=1
innovation_rejected=0
time_last_fuse=1133512000 us
test_ratio=[1.29e-7, 1.83e-8]
```

Final PX4 estimator flags were `cs_ev_pos=1`, `cs_ev_hgt=1`,
`cs_gnss_pos=0`, `cs_gps_hgt=0`, and `cs_ev_vel=0` (expected for a pose-only
bridge). This is direct estimator evidence, not just topic reception.

The final visual-odometry NED position `(-0.000517, -0.068276, -0.003950)`
matches the contemporaneous FAST-LIO ENU value approximately
`(-0.0683, -0.0005, +0.0040)` under the one-time MAVROS mapping:

```text
(x_NED, y_NED, z_NED) = (y_ENU, x_ENU, -z_ENU)
```

## Motion attempt and remaining blocker

A four-second passive baseline recorded unique-message rates: 57.5 Hz Gazebo
truth, 10 Hz FAST-LIO, 10 Hz bridge, and 30 Hz PX4. FAST-LIO and bridge medians
matched `(-0.0645, -0.0006, 0.0040)` ENU; PX4 horizontal output was
`(-0.0640, -0.0004)` ENU. Absolute origins were intentionally not compared.

The simulation-only tool then streamed 20 Hz local-ENU setpoints for 3 s and
requested `(1,0,1)` for 8 s. PX4 accepted OFFBOARD (`mode_sent=True`) but
arming returned `success=False, result=1` (temporarily rejected). MAVROS then
reported `mode=OFFBOARD`, `armed=False`; truth and FAST-LIO remained stationary.
No status text explained the rejection.

No preflight, arming, controller, or failsafe setting was weakened to force
motion. The next justified experiment is PX4-native event/preflight diagnosis,
then one bounded PX4-controlled rise, translation, and return using unique
truth/LIO samples. Until then, this is stationary-and-fusion verified only.

## Reproduction and rollback

Follow [gazebo-fastlio-closed-loop.md](../reproduction/gazebo-fastlio-closed-loop.md).
Deploy both model/world assets, launch with `PX4_GZ_WORLD=fastlio_test` and
`PX4_SIM_MODEL=gz_x500_fastlio`, and start the exporter with
`--world fastlio_test --model x500_fastlio_0`.

All project PX4/Gazebo/exporter/ROS processes were stopped after testing;
containers were left running. The known-good MARSIM fallback is preserved in
[estimator-only.md](../reproduction/estimator-only.md).
