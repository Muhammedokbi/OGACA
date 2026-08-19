# RTK position + MAVROS compass heading only

The unstable dual-GPS baseline heading is disabled for odometry.

Active sources:
- Position: `/mavros/global_position/raw/fix`
- Heading: `/mavros/global_position/compass_hdg`
- Velocity: `/mavros/global_position/raw/gps_vel`

No IMU topic is used by this bridge.

Heading conversion:
- MAVROS compass: 0=N, 90=E, clockwise positive
- ROS ENU yaw: 0=E, 90=N, counter-clockwise positive
- formula: `yaw_ros = 90 deg - compass_hdg + yaw_offset`

A circular low-pass with `heading_filter_gain: 0.12` is used to reduce small
heading jitter. It remains continuous during turns; nothing is locked to one
angle or one position.

Dual GPS:
- GPS1/GPS2 topics may still be subscribed for diagnostics.
- They do NOT affect `/nav2_dry_run/odometry`.
- The dual-GPS calculation runs only if `heading_source` is manually changed
  to `dual_gps_debug`.

Geometry:
- GPS->base lever arm: 0.0 m (unknown, intentionally not guessed)
- `nav2_base_link -> lidar_link`: X=+0.81 m, Y=0, Z=+0.65 m, yaw=0
