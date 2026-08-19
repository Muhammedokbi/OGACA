# Heading jitter + LiDAR geometry fix

## Heading
The instantaneous GPS1/GPS2 baseline heading is no longer sent directly to
odometry. That was the source of the visible continuous rotation/jitter.

Physical antenna geometry remains:
- GPS1 = vehicle RIGHT
- GPS2 = vehicle LEFT
- GPS1 -> GPS2 = vehicle-left axis
- vehicle-forward = that axis rotated -90 deg in ROS ENU

New method:
1. Read synchronized GPS1/GPS2 baseline samples.
2. Reject baseline outside 0.50..1.30 m.
3. Compute dual-GPS absolute vehicle yaw only as a reference.
4. Collect 15 dual-vs-compass offset samples.
5. If angular spread <= 12 deg, LOCK the compass correction once.
6. After lock, odometry yaw is driven only by the smooth compass plus the
   locked constant correction. Dual GPS can no longer rotate the vehicle live.

Diagnostic:
- /nav2_gps/heading_calibration_offset_deg
- /nav2_gps/heading_source
- /nav2_gps/dual_heading_deg
- /nav2_gps/baseline_heading_deg
- /nav2_gps/dual_baseline_m

## LiDAR / base_link geometry
The 0.81 m number belongs ONLY to the LiDAR extrinsic:
- nav2_base_link -> lidar_link = +0.81 m X, +0.65 m Z
- LiDAR yaw = 0

GPS lever arm is unknown and therefore restored to 0:
- fix_to_base_x_m = 0.0
- gps_to_base_x_m = 0.0

Do not use -0.81 as a GPS lever arm.
