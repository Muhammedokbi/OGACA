# Dual GPS lateral-axis correction

Physical antenna installation confirmed by the user:

- both antennas are on the front axle/lateral axis
- GPS1 is on the vehicle RIGHT
- GPS2 is on the vehicle LEFT

Therefore GPS1 -> GPS2 is NOT vehicle-forward.
It is the vehicle-left axis.

Transformation:

    baseline_yaw_ros = atan2(North, East)          # RIGHT -> LEFT
    vehicle_yaw_ros  = baseline_yaw_ros - 90 deg

Equivalent compass-bearing relation:

    vehicle_heading = baseline_heading + 90 deg

For the measured baseline heading ~149.55 deg:

    vehicle heading ~239.55 deg

No guessed 35/56/90/180 correction is applied elsewhere.
The 90-degree transform is the exact physical antenna-axis transform.

Diagnostics:
- /nav2_gps/dual_heading_deg       -> VEHICLE heading
- /nav2_gps/baseline_heading_deg   -> GPS1(right) -> GPS2(left) heading
- /nav2_gps/dual_baseline_m
- /nav2_gps/dual_vs_compass_deg
- /nav2_gps/heading_source
