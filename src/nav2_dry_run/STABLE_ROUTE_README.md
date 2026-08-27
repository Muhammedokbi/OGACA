# Stable Nav2 Route

The original Nav2 default NavigateToPose BT periodically replans the global
route. For this vehicle that makes `/plan` visibly jump/change even when the
existing route is still good.

This package now uses:

`behavior_trees/navigate_to_pose_stable.xml`

The route is recomputed only when:

1. the existing path is no longer valid against the current global costmap,
2. a genuinely new NavigateToPose goal is received,
3. the path is older than 30 seconds,
4. planning/controller failure enters a recovery and the task is retried.

The tree checks path validity at 2 Hz, but **does not run Smac Hybrid A***
at 2 Hz. While `IsPathValid` succeeds, the existing `/plan` remains in use.

No changes were made to:
- LIO-SAM
- the private Nav2 TF tree
- Smac Hybrid settings
- RPP settings
- obstacle / inflation layers
- automatic goal selection
- `/ogaca`
- real vehicle actuation isolation

Build:

```bash
cd ~/OGACA
source /opt/ros/jazzy/setup.bash
rm -rf build/nav2_dry_run install/nav2_dry_run
colcon build --packages-select nav2_dry_run_msgs nav2_dry_run --symlink-install
source install/setup.bash
```

Launch normally. No extra argument is required.

To confirm the custom BT is installed:

```bash
ls $(ros2 pkg prefix nav2_dry_run)/share/nav2_dry_run/behavior_trees/
```

Expected:

`navigate_to_pose_stable.xml`
