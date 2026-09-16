# Validation summary

## Supported simulation path

The supported path is one PX4 SITL-controlled Gazebo Harmonic X500 with this
localization chain:

```text
Gazebo X500 LiDAR + IMU
  -> FAST-LIO
  -> bridge/fastlio_to_mavros.py
  -> existing sole MAVROS instance
  -> PX4 EKF2
```

Prometheus is an optional mission layer that reuses this graph. It does not
start another MAVROS instance or publish another localization stream. Gazebo
ground truth is diagnostic-only and must never be connected to MAVROS or PX4.
MARSIM is not required by this path.

## Recorded evidence and boundaries

The project previously runtime-verified a bounded simulation run: stationary
FAST-LIO, external-position/height fusion in EKF2, and one PX4-controlled
Gazebo rise, positive-X motion, return, landing, and disarm. The evidence was
based on the single simulated vehicle's sensors, FAST-LIO output, MAVROS/PX4
state, and PX4 estimator aid-source status. It is not real-aircraft validation
or a general flight-performance claim.

The current repository cleanup validates source provenance, syntax, static
checks, and a fresh Docker image build. The fresh catkin bootstrap did not
complete because the official FAST-LIO source transfer was abnormally slow in
this environment. It does not repeat a live PX4/Gazebo/ROS mission or modify
PX4 safety, arming, or failsafe settings.

## Reproduction status labels

- **Inspected**: checked against tracked files and the existing environment.
- **Build-tested**: container image/workspace build completed without running
  the PX4/Gazebo ROS graph.
- **Smoke-tested**: executable syntax or command help was exercised without
  interacting with the graph.
- **Runtime-validated**: a live end-to-end run was performed and recorded.

Use the [FAST-LIO container guide](../reproduction/fastlio-container.md) and
the [Gazebo-only validation guide](../reproduction/gazebo-fastlio-closed-loop.md)
for the supported procedure.
