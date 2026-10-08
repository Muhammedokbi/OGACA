# Stable but Dynamic Route - v3

This version separates three different concepts that were previously mixed:

1. `/plan` is Nav2 planner_server's last complete global plan. It is not
   expected to visually shrink behind the vehicle.
2. `/nav2_dry_run/plan_remaining` is a visualization-only path that is
   continuously pruned behind the current vehicle pose.
3. The Behavior Tree checks the current global path at 2 Hz and calls
   `ComputePathToPose` only if the goal changed or `IsPathValid` reports
   that the current path became invalid.

Therefore "stable" no longer means "frozen forever".

## RViz

For the route line that should disappear behind the vehicle, set the RViz
Path display topic to:

`/nav2_dry_run/plan_remaining`

Keep `/plan` only if you also want to inspect the planner's original full plan.

## /ogaca

`/ogaca` prefers the final smoothed Nav2 command:
  `/nav2_dry_run/cmd_vel`

If that stream is temporarily unavailable, it falls back to:
  `/nav2_dry_run/cmd_vel_raw`

The reporter publishes at 10 Hz.

## Build

Put both packages in `~/OGACA/src` and rebuild:

```bash
cd ~/OGACA
source /opt/ros/jazzy/setup.bash

rm -rf build/nav2_dry_run install/nav2_dry_run
rm -rf build/nav2_dry_run_msgs install/nav2_dry_run_msgs

colcon build \
  --packages-select nav2_dry_run_msgs nav2_dry_run \
  --symlink-install

source ~/OGACA/install/setup.bash
```

Launch exactly as before.

## Quick checks

```bash
ros2 topic hz /nav2_dry_run/cmd_vel_raw
ros2 topic hz /nav2_dry_run/cmd_vel
ros2 topic hz /ogaca
ros2 topic echo /nav2_dry_run/plan_remaining
ros2 service call /is_path_valid nav2_msgs/srv/IsPathValid "{path: {}}"
```

The last command is only a service-existence sanity check; an empty path
should be invalid.
