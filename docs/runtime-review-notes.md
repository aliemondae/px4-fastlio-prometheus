# Runtime boundary and PX4 parameter preservation — validated

`config/version1_controller.yaml` selects `PX4_ORIGIN=0`, disables external
attitude control and the stock YAML PX4 parameter loader, and selects location
source `8`. Source review established that source `8` does not create the
Prometheus external-vision republishing timer. The launch intentionally has no
mapping for `/uav1/mavros/vision_pose/pose`; the existing authoritative
external-localization publisher remains `/mavros/vision_pose/pose_cov`.

The bounded simulation mission has validated the live MAVROS endpoints and
frame alignment. Stock Prometheus continues to use its normal non-EKF
controller/performance writes while it is in control. The project-owned
mission publisher captures the actual MAVROS `ParamValue` representation for
`MPC_XY_VEL_MAX`, `MPC_ACC_HOR`, `MPC_VEL_MANUAL`, and `MC_YAWRATE_MAX` before
arming, atomically persists it under `workspace/runtime_records`, and restores
and reads back those same values after observed normal landing/disarm.

No baseline is hard-coded. The four EKF parameters (`EKF2_EV_CTRL`,
`EKF2_GPS_CTRL`, `EKF2_EVP_NOISE`, and `EKF2_EVA_NOISE`) are read before and
after the mission as regression evidence only; the guard never writes them.
If the mission exits abnormally, its durable snapshot remains and it prints a
deterministic recovery command using
`scripts/restore_px4_parameters.py --snapshot <recorded-snapshot>`.
