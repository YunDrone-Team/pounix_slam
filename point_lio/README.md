# Sunray Point-LIO on ROS 2 Humble

The mapping sources originate from `yundrone_sunray2023/sunray_point_lio` commit
`7f013d0ad0b762bb8c42d66e834a76c62d3aa341`. Gravity alignment and the predictive
EKF originate from `yundrone_sunray2023/sunray` commit
`c7ccdefe32b2f14db8933b2fbe08ed6a584276e1`, under
`drivers/livox_ros_driver2/src/sunray` and `localization/localization_tools/ekf_odometry`.
Original license texts and the upstream Point-LIO README accompany the sources.

`drone3plot.launch.py` runs only the alignment, mapping and EKF nodes. The
independently managed Livox driver provides `/livox/lidar` (CustomMsg, point time
offsets in ns) and `/livox/imu` (acceleration in g and gyro in rad/s). The same
alignment rotates both streams; don't enable the legacy output-frame relay for
this backend. Point-LIO publishes `/Odometry_loc` at scan rate and
`/cloud_registered_1` in `camera_init`; the EKF consumes aligned IMU and
publishes `/Odometry_loc_high_freq` with `camera_init` pose and world linear
velocity, matching Drone3Plot's existing convention. Predictions are withheld
when the IMU or most recent scan correction is stale. The nodes use native ROS 2
messages, parameters and DDS; no ROS 1 bridge is needed.

This is a source port. Check the exact IMU scale, extrinsics, frames and timing
against a real MID360 recording on each device profile before using its output.

The standard startup and Open3D relocalization launch both use
`odometry_backend.py`. Set `SUNRAY_ODOM_BACKEND=fastlio` for an explicit
fallback; without an override the selector uses Point-LIO. Run
`ros2 run point_lio odometry_backend.py --selected` to print the configured
backend. When launching from an installed workspace without the source tree,
set `SUNRAY_ODOM_ENV_FILE` and `SUNRAY_ODOM_RUNTIME_DIR` to share the same
configuration and producer lock with a device supervisor.
