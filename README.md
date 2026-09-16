# PX4 FAST-LIO Simulation with Prometheus Mission Control

This local project integrates a single-authoritative-state Gazebo Harmonic X500
simulation with FAST-LIO external localization, PX4 EKF2, MAVROS, and
Prometheus mission control. It is simulation-only; it does not claim any
real-aircraft verification.

## Architecture

```text
MISSION PATH
prometheus/scripts/version1_mission.py
  → Prometheus UAVCommand / UAVSetup
  → PX4_ORIGIN controller mode
  → existing MAVROS instance
  → PX4 SITL
  → Gazebo Harmonic X500

LOCALIZATION PATH
Gazebo LiDAR + IMU
  → FAST-LIO
  → bridge/fastlio_to_mavros.py
  → existing MAVROS /mavros/vision_pose/pose_cov
  → PX4 EKF2

STATE FEEDBACK PATH
PX4 / MAVROS local state
  → Prometheus UAV_estimator (location_source=8)
  → /uav1/prometheus/state and control_state
  → prometheus/scripts/version1_mission.py
```

`PX4_ORIGIN` means Prometheus supplies higher-level mission commands while PX4
retains native position control. Prometheus is therefore the mission/task
manager, not a replacement flight controller. Its in-process `UAV_estimator`
is configured to consume the existing fused MAVROS/PX4 state; it does not
reinject FAST-LIO or publish a second vision stream. FAST-LIO remains the sole
external-localization source, Gazebo ground truth is not used as a
control/localization input, and only one MAVROS instance is used.

Prometheus runs in its isolated ROS 1 Noetic container. PX4 SITL and Gazebo
Harmonic remain on the host, while the existing FAST-LIO and MAVROS graph is
reused. The bounded simulation mission (arm, command control, takeoff, route,
interruption, landing, disarm) and PX4 parameter preservation have been
verified.

## Repository layout

```text
bridge/           FAST-LIO-to-MAVROS external-localization bridge
gazebo_bridge/    Gazebo Harmonic sensor receiver and exporter source
gazebo_models/    Project-owned X500 sensor model
gazebo_worlds/    Project-owned simulation world
config/ launch/   FAST-LIO and Gazebo integration configuration
scripts/          Localization deployment and validation tools
prometheus/       Isolated Prometheus mission-control integration
docs/             Architecture, evidence, licensing, and provenance
reproduction/     Functional validation guides
```

The pinned upstream FAST-LIO and Prometheus checkouts are intentionally
external and are not vendored here. The repository provides the Docker,
bootstrap, and workspace assets for `fastlio_dev`; set
`PROMETHEUS_SOURCE_ROOT` before running `prometheus/scripts/create_container.sh`.

## Reproduction guides

- [FAST-LIO container build and bootstrap](reproduction/fastlio-container.md)
  creates a host-networked Ubuntu 20.04 / ROS Noetic `fastlio_dev` workspace
  from this repository and pinned upstream sources.
- [Localization-only validation](reproduction/gazebo-fastlio-closed-loop.md)
  establishes the Gazebo, FAST-LIO, MAVROS, and PX4 EKF2 path without
  Prometheus mission control.
- [Prometheus mission-control validation](reproduction/prometheus-mission-control.md)
  starts the isolated controller against that existing graph and runs the
  bounded mission.
- [Validation summary](docs/VALIDATION.md) states the supported simulation
  scope, evidence boundaries, and current validation status.

MARSIM is not required by, and is not part of, the primary reproduction path.
Historical engineering notebooks are intentionally kept outside the public
repository.

## Safety and scope

Use only the simulated vehicle and the recorded bounded procedures. Do not add
a second MAVROS node, a second external-vision publisher, a replacement state
source, or altered PX4 safety/failsafe settings. The mission parameter guard
snapshots the actual pre-mission PX4 controller values, permits normal
Prometheus control values while active, then restores and verifies the
captured values after normal landing and disarm.
