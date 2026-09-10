# Verified FAST-LIO2 → MAVROS → PX4 SITL estimator integration

This repository preserves an experimentally verified, **estimator-only**
external-localization path for ROS 1 Noetic, FAST-LIO2, MAVROS 1.20.1, and PX4
SITL. It intentionally contains only the integration bridge, two small
upstream patches, and documentation—not copies of FAST-LIO, MARSIM, MAVROS, or
PX4.

> Status: PX4 EKF2 external-position and external-height fusion was verified
> while unarmed. This is not a closed-loop PX4 flight simulation.

The same result was clean-start reproduced on 2026-09-09. The bounded X/Y/Z
measurements, direct PX4 aid-source evidence, source-of-truth workflow, and
QGroundControl limitation are in [the Week 2 verification note](docs/WEEK2_VERIFICATION.md).

```text
MARSIM dynamics (authoritative LiDAR/IMU vehicle)
  /quad_0/imu + /quad0_pcl_render_node/sensor_cloud
                         |
                         v
                     FAST-LIO2
                         | /Odometry (local initialized ENU/FLU pose)
                         v
          bridge/fastlio_to_mavros.py
                         | /mavros/vision_pose/pose_cov
                         v
                       MAVROS
                         | VISION_POSITION_ESTIMATE
                         v
                      PX4 EKF2
```

MAVROS, not the bridge, performs the ENU→NED and FLU→FRD conversion. The
bridge sends pose plus FAST-LIO covariance and deliberately does not invent a
velocity estimate or a static TF link.

## What was verified

With GPS aiding disabled only for the isolated PX4 test (`EKF2_GPS_CTRL=0`), a
MARSIM +X movement produced:

| Stage | Position |
|---|---|
| MARSIM reference | `(1.000, 0.000, 1.000)` |
| FAST-LIO local pose (ENU) | `(1.003, -0.017, 0.029)` |
| PX4 `vehicle_visual_odometry` (NED) | `(-0.017, 1.003, -0.029)` |
| PX4 `vehicle_odometry` (NED) | `(0.030, 1.010, 0.067)` |
| MAVROS PX4 output (ENU) | `(1.010, 0.030, -0.050)` |

PX4 evidence was `EV_POS=True`, `EV_HGT=True`,
`estimator_aid_src_ev_pos.fused=True`, and
`innovation_rejected=False`. See [the verification report](docs/FASTLIO_PX4_REPORT.md).

## FAST-LIO repair

The CPU Mid360 MARSIM path selected its MiniCF pattern and the live renderer
published only **16 returns/scan** at roughly **6.1 Hz**. FAST-LIO subsequently
diverged. `patches/marsim-renderer-pattern.patch` changes only the CPU Mid360
block to the renderer's existing VLP32 pattern. The measured output became
**47,589 points/scan**, and FAST-LIO tracked bounded X/Y/Z motion stably.

`patches/fastlio-marsim-config.patch` disables the FAST-LIO configuration's
unbounded single-PCD accumulation (`pcd_save_en: true`, `interval: -1`), which
had caused a prior OOM. Rosbags are the bounded experiment record instead.

## Repository layout

```text
bridge/       Custom integration code; repository source of truth
patches/      Minimal changes applied to upstream workspaces
scripts/      Checked bridge deployment and bounded measurement probe
docs/         Architecture, verification evidence, upstream and licensing notes
reproduction/ Clean-shell commands and PX4 parameter restoration
```

## Requirements recorded for the verified run

- Ubuntu 22.04 host; Docker host-network ROS containers on Ubuntu 20.04
- ROS 1 Noetic
- FAST-LIO2 and MARSIM upstream workspaces (see [upstream record](docs/UPSTREAMS.md))
- MAVROS 1.20.1
- PX4 `v1.18.0-beta1-457-g0bdf8c2fb0`
- PX4 SITL: `make px4_sitl gz_x500`

The project is IPv4-only. In each clean ROS shell use:

```bash
export ROS_MASTER_URI=http://127.0.0.1:11311
```

The verified MAVROS endpoint is `udp://:14540@127.0.0.1:14580`. It is valid
only when MAVROS and PX4 share the host network namespace.

## Reproduce

Apply the small patches to matching upstream trees and follow
[reproduction/estimator-only.md](reproduction/estimator-only.md). The checked
deployment command makes `bridge/fastlio_to_mavros.py` the source of truth for
the bind-mounted catkin workspace. Large bags
are evidence only and are not needed to reproduce the running system; their
filenames, sizes, and checksums are in [docs/ARTIFACTS.md](docs/ARTIFACTS.md).

## Limitations and next milestone

MARSIM's cascade controller and PX4's `gz_x500` are independent dynamics
systems. Feeding MARSIM FAST-LIO pose to PX4 proves estimator integration, not
that PX4 controls the LiDAR vehicle. The next milestone is one authoritative
vehicle state shared by PX4 actuator output, simulated IMU/LiDAR, FAST-LIO,
and vehicle dynamics.

QGroundControl is not primary fusion evidence. A final qualitative MAVLink
Inspector display check agreed with the expected ENU→NED horizontal mapping;
its unsynchronized visual Z/VZ values are not accuracy results and no
screenshot was captured. PX4 uORB status and aid-source telemetry remain the
fusion evidence; details are in the Week 2 note.

## Upstream acknowledgements and licensing

FAST-LIO and MARSIM local copies carry GPL-2.0 license files; PX4 is BSD-3.
This repository does not redistribute those source trees. The bridge's original
catkin package declared `license=TODO`; its public license must be selected by
the repository owner before publication. Details are in
[docs/UPSTREAMS.md](docs/UPSTREAMS.md) and [docs/LICENSING.md](docs/LICENSING.md).
