# Validation

The recorded simulation validation covered one PX4 SITL-controlled Gazebo
Harmonic X500: stationary FAST-LIO, FAST-LIO external position and height
fusion in PX4 EKF2, and a bounded rise, X motion, return, landing, and disarm.
The Prometheus layer was also run against this graph for arm, mission control,
takeoff, route, interruption, landing, and disarm.

Gazebo ground truth is diagnostic only. The supported runtime has one MAVROS
node and one FAST-LIO external-vision publisher. PX4 safety, arming, and
failsafe settings were not weakened for this integration.

This is simulation evidence, not real-aircraft validation or a fresh
clean-machine end-to-end result. A clean-machine FAST-LIO bootstrap remains
unverified because the upstream transfer stalled in the available environment.

Use the [Gazebo guide](../reproduction/gazebo-fastlio-closed-loop.md) for
runtime checks and the [Prometheus guide](../reproduction/prometheus-mission-control.md)
for the mission procedure.
