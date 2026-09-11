# Gazebo FAST-LIO single-authoritative-vehicle implementation

## Status

**IMPLEMENTED AND STATICALLY CHECKED; NOT RUNTIME-VERIFIED.**

This branch adds a project-owned PX4 Gazebo X500 variant, a Gazebo Harmonic
Transport 13 to ROS 1 sensor bridge, a separate FAST-LIO configuration, and a
closed-loop reproduction path. The verified Week 2 MARSIM estimator-only
implementation remains untouched as the fallback.

Runtime validation was intentionally not started. Read-only process inspection
found an active `mapping_marsim.launch` in `fastlio_dev` and an active MARSIM
launch in `marsim_dev`; creating a competing ROS/Gazebo/PX4 test would violate
the live-session safety requirement. Therefore no claim is made yet about
custom-model spawn, sensor rates, FAST-LIO stability, EKF fusion, or one-state
closed-loop behavior.

## Implemented architecture

```text
PX4 SITL motor outputs
       │
       v
Gazebo x500_fastlio ── stock X500 motors/physics ── Gazebo world (ENU)
       ├─ base_link IMU, raw FLU
       └─ fixed 32-channel 3-D GPU LiDAR
                  │ gz-transport13
                  v
host gz_sensor_exporter (C++, no ROS dependency)
                  │ TCP, 127.0.0.1:19090, explicit binary framing
                  v
fastlio_dev gazebo_ros1_receiver.py
       ├─ /clock
       ├─ /gazebo_fastlio/imu             sensor_msgs/Imu, raw FLU
       ├─ /gazebo_fastlio/points          sensor_msgs/PointCloud2, XYZI
       └─ /gazebo_fastlio/ground_truth_pose  validation only
                  │
                  v
FAST-LIO /Odometry → existing pose bridge → MAVROS → PX4 EKF2
```

Ground truth is never connected to MAVROS or PX4. The existing pose bridge
remains unchanged: it preserves FAST-LIO timestamp, pose, and covariance,
labels the local world `map`, has no twist, and performs no ENU/NED or FLU/FRD
conversion. MAVROS remains the sole conversion boundary.

## Source-proven local interfaces

PX4 revision is `0bdf8c2fb015a536c8a36d3484aba46d733070bd`
(`v1.18.0-beta1-457-g0bdf8c2fb0`). The host has Gazebo Harmonic `gz-sim8`
8.15.0 and `gz-transport13` 13.6.0.

- `x500_base` defines the `base_link` IMU at 250 Hz:
  `Tools/simulation/gz/models/x500_base/model.sdf:258-309`.
- PX4 subscribes to `/world/<world>/model/<model>/link/base_link/sensor/imu_sensor/imu`:
  `src/modules/simulation/gz_bridge/GZBridge.cpp:227-236`.
- PX4 converts that raw Gazebo FLU IMU to its internal FRD representation:
  `GZBridge.cpp:436-459`; FAST-LIO instead receives the raw stream.
- X500 motor plugins consume `command/motor_speed`:
  `Tools/simulation/gz/models/x500/model.sdf:7-74`.
- FAST-LIO simulator mode consumes `PointXYZI` and has no per-point timing:
  `FAST_LIO/src/preprocess.cpp:458-481`.

The ROS Noetic containers have Gazebo Classic ROS packages and Ignition
Transport 8, not a compatible Harmonic Transport 13 ROS 1 bridge. The host
exporter plus container receiver avoids an unsafe ABI mix.

## Changes

| File | Purpose |
|---|---|
| `gazebo_models/x500_fastlio/model.sdf` | Project-owned X500 extension with fixed 3-D LiDAR |
| `gazebo_models/x500_fastlio/model.config` | Gazebo resource metadata |
| `gazebo_bridge/gz_sensor_exporter.cpp` | Host Transport 13 subscriber and loopback exporter |
| `gazebo_bridge/gazebo_ros1_receiver.py` | ROS 1 receiver/converter/publisher |
| `config/fastlio_gazebo.yaml` | Separate Gazebo FAST-LIO config |
| `launch/mapping_gazebo_fastlio.launch` | Separate FAST-LIO launch file |
| `scripts/build_gz_sensor_exporter.sh` | Reproducible host exporter build |
| `scripts/deploy_gazebo_fastlio_assets.sh` | Explicit check/apply deployment into bind-mounted ROS workspace |
| `scripts/gazebo_fastlio_motion_probe.py` | Unique-message Gazebo reference/LIO/PX4 probe |
| `reproduction/gazebo-fastlio-closed-loop.md` | Clean-start procedure |
| `docs/WEEK2_VERIFICATION.md` | Corrected ENU→NED notation typo only |

No upstream PX4, FAST-LIO, or MARSIM source was modified. Deployment was not
run, so no live ROS workspace file was changed by this work.

## Sensor configuration

`x500_fastlio` includes the stock PX4 `x500` model and adds a fixed LiDAR link
at `(0.12, 0.0, 0.16)` m relative to `base_link`.

| Property | Value |
|---|---:|
| Horizontal scan | 1,800 samples, 360° |
| Vertical scan | 32 samples, −25° to +15° |
| Nominal points/scan | 57,600 range slots |
| Update rate | 10 Hz |
| Range | 0.5–50 m |
| Gaussian range noise | 0.005 m |
| Frame | `fastlio_lidar_link` |

This is a practical first configuration, not an optimal-sensor claim. It was
chosen to avoid the prior sparse 16-return failure and to be comparable in
density order to the repaired MARSIM VLP32 stream. The receiver filters
nonfinite and out-of-range samples before publishing ROS data.

## Transport, time, and frames

The exporter uses a documented `FLIO` record: magic, version, type, reserved
field, and big-endian payload size. It has bounded payload/cloud sizes and
publishes only on loopback. The receiver preserves simulation timestamp and
frame identifiers, produces FLOAT32 `x/y/z/intensity` fields, and marks absent
Gazebo IMU covariance arrays as unknown rather than fabricating confidence.

The intended physical frame contract is:

```text
Gazebo world: ENU
base_link:    vehicle body, FLU
IMU:          base_link / identity physical transform
LiDAR:        fastlio_lidar_link, T_IMU_L=(0.12,0,0.16), R=I
FAST-LIO:     camera_init → body, independent local initialized state
```

The receiver publishes Gazebo `/clock`; the reproduction guide sets
`use_sim_time=true` before FAST-LIO starts. Both sensor headers use the same
Gazebo time epoch with zero configured offset. `camera_init` is not statically
attached to Gazebo world. MAVROS still maps ROS ENU `(E,N,U)` to PX4 NED
`(N,E,-U)` once.

Gazebo `LaserScan` carries vertical and horizontal dimensions. The receiver
defaults to vertical-major flattening and supports a diagnostic alternative;
runtime geometry inspection must confirm this ordering before motion claims.

RViz inspection is documented separately from fusion evidence: use
`camera_init` as fixed frame and display `/gazebo_fastlio/points`,
`/cloud_registered`, `/Odometry`, and FAST-LIO's `camera_init → body` TF. No
fake Gazebo-world-to-FAST-LIO TF is created.

## FAST-LIO configuration and deployment

`config/fastlio_gazebo.yaml` retains simulator `lidar_type: 4`, points to the
new topics, applies the physical SDF extrinsic, and keeps PCD saving disabled.
The MARSIM YAML is unchanged. `scripts/deploy_gazebo_fastlio_assets.sh --check`
compares canonical files to the bind-mounted workspace. `--apply` saves
timestamped backups before copying and never starts nodes.

The full clean-start procedure is in
[reproduction/gazebo-fastlio-closed-loop.md](../reproduction/gazebo-fastlio-closed-loop.md).
It uses `PX4_SYS_AUTOSTART=4001` with `PX4_SIM_MODEL=gz_x500_fastlio`, so the
already-built PX4 X500 airframe is reused without a PX4 source edit.

## Checks completed

| Check | Result |
|---|---|
| Host exporter compile against `gz-transport13` / `gz-msgs10` | Passed |
| Python syntax compile for receiver and motion probe | Passed |
| ROS 1 receiver message imports inside `fastlio_dev` | Passed |
| Custom SDF/model.config XML well-formedness | Passed |
| Deployment `--check` | Reported missing target assets; no deployment performed |
| Gazebo spawn/sensor data | Not run: active user ROS/MARSIM session |
| FAST-LIO/EKF runtime validation | Not run: active user ROS/MARSIM session |

`gz sdf -k` cannot resolve PX4's merged `model://x500` include outside
Gazebo's resource callback, so it is not claimed as a schema/spawn validation.

## Required runtime stages

After the shared session ends, use the reproduction guide to collect:

1. raw IMU and `/clock` rates/timestamps;
2. LiDAR point count, rate, frame, scan ordering, and Gazebo performance;
3. stationary FAST-LIO output and RSS;
4. PX4-controlled Gazebo motion against diagnostic truth displacement;
5. bridge/MAVROS coordinate agreement;
6. EKF2 external position/height flags and `estimator_aid_src_ev_pos.fused`.

Use Gazebo truth only through the diagnostic topic/probe. It must never become
an input to PX4 external localization.

## Rollback and next step

No rollback is needed because no live deployment occurred. If later deployed,
the script creates `.pre-gazebo-fastlio.*` backups. The verified MARSIM path is
still reproduced by [estimator-only.md](../reproduction/estimator-only.md).

The next action is a bounded Stage A–C run after the current user session is
stopped: spawn the model, measure raw sensor structure/time, and validate the
ROS boundary before changing EKF parameters or attempting vehicle motion.
