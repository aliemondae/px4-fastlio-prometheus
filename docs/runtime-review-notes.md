# Prepared runtime boundary — not executed

`config/version1_controller.yaml` selects `PX4_ORIGIN=0`, disables external
attitude control and the stock YAML PX4 parameter loader, and selects location
source `8`. Source review established that source `8` does not create the
Prometheus external-vision republishing timer. The launch intentionally has no
mapping for `/uav1/mavros/vision_pose/pose`; the existing authoritative
external-localization publisher remains `/mavros/vision_pose/pose_cov`.

The launch is an artifact for the next runtime-review task, not a runnable
command in this build task. Before it is ever used, verify the existing live
MAVROS endpoints/frame alignment and separately decide how to handle the
source's non-EKF parameter writes (MPC transition values and landing
`MC_YAWRATE_MAX`). `enable_px4_params_load=false` prevents the stock YAML/EKF
loader but does not suppress those other code paths.
