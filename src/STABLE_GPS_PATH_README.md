# Stable Nav2 GPS Path Publisher

This addition does not replace Nav2 planning or LIO-SAM. It only observes the
complete Nav2 `/plan` and publishes a route after the plan has stopped changing.

## Topics

- `/nav2_dry_run/stable_plan`
  - type: `nav_msgs/msg/Path`
  - complete stable Nav2 path in map coordinates
- `/nav2_dry_run/stable_gps_path`
  - type: `nav2_dry_run_msgs/msg/StableGpsPath`
  - complete stable path converted to WGS84 GPS points

Both outputs use RELIABLE + TRANSIENT_LOCAL + KEEP_LAST(1). They are not
published continuously. A materially new plan restarts the stability timer;
after 2 seconds without material change, the new route is published once.
Late subscribers still receive the last stable route because it is latched by
TRANSIENT_LOCAL QoS.

## GPS conversion

At publish time the node uses the current pair:

- `/nav2_dry_run/odometry`
- `/mavros/global_position/raw/fix`

as an anchor. Since the LIO-SAM map/odom axes are already aligned to GPS ENU,
plan-frame X/Y deltas are treated as East/North deltas and converted to WGS84.
This avoids depending on a separately stored startup GPS origin.

## Build

```bash
cd ~/MERVE
source /opt/ros/jazzy/setup.bash

rm -rf build/nav2_dry_run install/nav2_dry_run
rm -rf build/nav2_dry_run_msgs install/nav2_dry_run_msgs

colcon build \
  --packages-select nav2_dry_run_msgs nav2_dry_run \
  --symlink-install

source install/setup.bash
```

Then launch exactly as before.

## Check

```bash
ros2 topic list | grep stable
ros2 topic info /nav2_dry_run/stable_gps_path -v
ros2 topic echo /nav2_dry_run/stable_gps_path
```

Expected console line after a plan has remained stable for 2 seconds:

```text
STABLE ROUTE PUBLISHED | route_id=1 | points=... | length=... m
```

## Tuning

The launch file currently uses:

- `stable_wait_s = 2.0`
- `shape_tolerance_m = 0.25`
- `endpoint_tolerance_m = 0.25`
- `length_tolerance_m = 0.50`

If Nav2 still oscillates around almost-identical paths, increase
`shape_tolerance_m` to 0.35-0.50 m. If you want it to wait longer before
locking a route, increase `stable_wait_s` to 3.0 s.
