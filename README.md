# PX4 FAST-LIO Simulation with Prometheus Mission Control

This project integrates PX4 SITL and Gazebo Harmonic with FAST-LIO external
localization. FAST-LIO pose reaches PX4 EKF2 through a single MAVROS instance.

Prometheus provides bounded mission-level command and control. It uses
`PX4_ORIGIN` mode, sending mission-level position targets while PX4 retains
native position control.

## Architecture

```text
Gazebo LiDAR + IMU -> FAST-LIO -> pose bridge -> MAVROS -> PX4 EKF2

Prometheus -> MAVROS -> PX4 native position control
```

## Repository layout

```text
bridge/          FAST-LIO external-localization publisher
gazebo_bridge/   Gazebo sensor exporter and ROS 1 receiver
gazebo_models/   X500 sensor model
gazebo_worlds/   Gazebo test world
fastlio/         ROS Noetic container and bootstrap assets
prometheus/      Prometheus container, config, and mission
reproduction/    Reproduction guides
docs/            Upstream versions and validation scope
```

## Reproduction

1. [Build the FAST-LIO container](reproduction/fastlio-container.md).
2. [Start and validate the Gazebo/FAST-LIO/PX4 path](reproduction/gazebo-fastlio-closed-loop.md).
3. [Add Prometheus mission control](reproduction/prometheus-mission-control.md).

## Validation

A bounded Gazebo run validated FAST-LIO external-position/height fusion in
PX4 EKF2 and the Prometheus mission sequence. This is simulation-only; a clean
machine end-to-end reproduction has not yet been run.

## Upstream versions

See [upstream versions](docs/UPSTREAMS.md).
