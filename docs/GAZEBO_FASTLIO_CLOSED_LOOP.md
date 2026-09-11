# Gazebo FAST-LIO single-authoritative-vehicle runtime validation

## Final status

**RUNTIME-VERIFIED, SIMULATION ONLY.** One PX4-controlled Gazebo X500 produced
the raw IMU/LiDAR used by FAST-LIO; the existing FAST-LIO → MAVROS → PX4 EKF2
path fused that estimate while the same vehicle executed a bounded rise,
positive-X translation, horizontal return, and normal simulated landing. This
is a closed-loop localization-architecture verification, not real-flight
validation or a claim of broad flight-performance accuracy.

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
| H — PX4-controlled same-vehicle motion | **PASSED: bounded rise/X/return** |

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
| `scripts/gazebo_px4_offboard_step.py` | Explicit, bounded, simulation-only manual PX4 step; no MARSIM/truth input. |
| `scripts/gazebo_px4_offboard_motion_validation.py` | Combined continuous-stream rise/X/return validation with unique samples and normal `AUTO.LAND` request. |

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

## Arming diagnosis and normal resolution

### SOURCE-PROVEN

The pinned PX4 source makes a ground-control-station link an all-mode arming
requirement whenever `NAV_DLL_ACT > 0`:
`src/modules/commander/HealthAndArmingChecks/checks/rcAndDataLinkCheck.cpp:75-99`.
The same source emits the exact event text, *No connection to the ground
control station*. Commander tracks an actual GCS heartbeat separately at
`src/modules/commander/Commander.cpp:2941-2953`; MAVROS was connected as the
Onboard MAVLink peer and does not satisfy that GCS condition.

### EXPERIMENTALLY VERIFIED

Before QGroundControl started, the original failed-attempt ULog
`08_10_06.ulg` recorded both:

```text
Preflight Fail: No connection to the GCS
Arming denied: Resolve system health failures first
```

The live parameter was `NAV_DLL_ACT=2`; no PX4 parameter was changed. Starting
the local QGroundControl AppImage caused it to bind UDP `0.0.0.0:14550`, the
normal PX4 GCS remote port. PX4 then logged `Ready for takeoff!`,
`vehicle_status.gcs_connection_lost=False`, and the next normal MAVROS arm
request returned `success=True, result=0`. This was the exact resolution: run
the normal GCS client required by the existing data-link health policy. It did
not disable preflight, arm forcefully, or weaken a failsafe.

`commander check` in this build still printed a generic `Preflight check:
FAILED` even after `Ready for takeoff!`; its output did not name a current
event. The native event log and successful non-forced arming are the decisive
evidence for the former temporary rejection.

## Dynamic motion and fusion evidence

The final clean run used the new combined validation runner. It held a 20 Hz
setpoint stream, verified `OFFBOARD` state before the normal arm request,
verified the armed state, commanded a +0.7 m local-ENU rise and +0.6 m X step,
returned the horizontal target, then requested normal `AUTO.LAND`. It records
each ROS message once. A startup/connectivity timeout uses wall time because
Gazebo can advance simulation time faster than subscriber setup; all sensor
headers, phase durations, and FAST-LIO timestamps remain Gazebo simulation
time.

| Phase median / unique samples | Gazebo truth ENU [m] | FAST-LIO / bridge ENU [m] | PX4 local ENU [m] |
|---|---:|---:|---:|
| baseline (truth 176; LIO/bridge 29; PX4 90) | `[-0.0000, -0.0000, -0.0130]` | `[-0.0577, -0.0016, 0.0030]` | `[-0.0583, -0.0013, -0.9827]` |
| X step (truth 232; LIO/bridge 40; PX4 120) | `[0.6451, 0.0116, 0.2360]` | `[0.4757, 0.0112, 0.2388]` | `[0.4892, 0.0054, -0.6145]` |
| horizontal return (truth 290; LIO/bridge 50; PX4 151) | `[0.0724, -0.0158, 0.1997]` | `[-0.0094, -0.0156, 0.2492]` | `[-0.0245, -0.0127, -0.3427]` |

The diagnostic truth-to-FAST-LIO displacement from baseline to X step was
`(+0.645, +0.012, +0.249)` m versus `(+0.533, +0.013, +0.236)` m. Direction
was correct on all three axes; the horizontal magnitude difference was about
0.112 m (17%) and vertical difference about 0.013 m. At the intended
horizontal return, Gazebo was 0.074 m and FAST-LIO 0.050 m from their initial
horizontal positions. The vehicle intentionally remained elevated before the
normal landing request; vertical return-to-origin was completed by landing,
not used as a localization-accuracy claim.

Observed rates in every dynamic phase were approximately 58 Hz truth, 10 Hz
FAST-LIO, 10 Hz bridge, and 30 Hz PX4 local odometry. This is not high-precision
controller tuning: the PX4 local Z change differed from FAST-LIO during the
short transient, so the table deliberately reports it rather than hiding it.

The final ULog, intentionally outside Git, is:

```text
~/PX4-Autopilot/build/px4_sitl_default/rootfs/log/2026-09-11/10_10_21.ulg
```

It recorded 933 `estimator_aid_src_ev_pos` samples. Its aid source reached and
remained `fused=1`, had `innovation_rejected=0` for every sample, and its final
fusion timestamp was only 156 ms behind the message timestamp. Final estimator
flags were `cs_ev_pos=1`, `cs_ev_hgt=1`, `cs_gnss_pos=0`, and `cs_gps_hgt=0`.
`vehicle_status` contained armed and standby states and `failsafe=0` only; the
PX4 event log recorded `Armed by external command`, `Takeoff detected`,
`Landing detected`, and `Disarmed by landing`.

The final ULog visual-odometry sample was NED approximately
`(-0.003, -0.035, -0.023)`. The contemporaneous FAST-LIO ENU pose was
approximately `(-0.035, -0.003, +0.023)`, again matching the one-time MAVROS
mapping `(x_NED, y_NED, z_NED)=(y_ENU, x_ENU, -z_ENU)`.

### One-authoritative-state conclusion

**EXPERIMENTALLY VERIFIED:** PX4 actuator output armed and moved
`x500_fastlio_0`; the Gazebo truth topic showed that physical model's movement;
that same model's raw IMU and LiDAR supplied FAST-LIO; FAST-LIO motion was sent
through the unchanged pose bridge and MAVROS; and the same PX4 instance kept
external position/height fusion active. MARSIM was not launched, no `/goal`
was used, and Gazebo truth was subscribed only by diagnostic tooling, never
published to MAVROS/PX4 localization interfaces.

The bounded test covers one horizontal axis, vertical motion, return, and
landing. It does not establish tuned tracking performance, second-axis flight,
aggressive maneuvers, obstacle avoidance, real-aircraft behavior, or a general
guarantee that FAST-LIO is accurate in all Gazebo environments.

## Reproduction and rollback

Follow [gazebo-fastlio-closed-loop.md](../reproduction/gazebo-fastlio-closed-loop.md).
Deploy both model/world assets, launch with `PX4_GZ_WORLD=fastlio_test` and
`PX4_SIM_MODEL=gz_x500_fastlio`, and start the exporter with
`--world fastlio_test --model x500_fastlio_0`.

All project PX4/Gazebo/exporter/ROS processes were stopped after testing;
containers were left running. The known-good MARSIM fallback is preserved in
[estimator-only.md](../reproduction/estimator-only.md).
