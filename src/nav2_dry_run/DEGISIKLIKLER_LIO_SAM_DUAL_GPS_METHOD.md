# Reverted to the previously working LIO-SAM dual-GPS heading method

This package does NOT lock the vehicle to one heading or one RTK coordinate.

Position:
- `/mavros/global_position/raw/fix`
- local ENU
- GPS->base lever arm remains 0.0 until separately measured

Heading:
- `/mavros/gpsstatus/gps1/raw`
- `/mavros/gpsstatus/gps2/raw`
- both samples must be fresh
- each sample is consumed once
- pair timestamp difference must be <= 0.35 s
- fix_type must be RTK-fixed-capable / valid
- accepted baseline range: 0.50 .. 1.50 m
- circular moving average: 5 valid pairs (the old LIO-SAM used 20 for initialization; Nav2 needs continuous turn response)
- `/mavros/global_position/compass_hdg` is validation only

Current physical antenna mounting:
- GPS1 = RIGHT
- GPS2 = LEFT
- GPS1 -> GPS2 = vehicle-left axis
- vehicle yaw = baseline ENU yaw - 90 deg

LiDAR geometry:
- nav2_base_link -> lidar_link X = +0.81 m
- Z = +0.65 m
- yaw = 0 deg

The provided RTK coordinate is NOT hard-coded anywhere.
