# nav2_dry_run

This package keeps the complete Nav2 planning/controller loop, but isolates
all velocity outputs from `/cmd_vel`.

Published preview topics:

- `/nav2_dry_run/cmd_vel_raw`: raw Nav2 controller/recovery command
- `/nav2_dry_run/cmd_vel`: velocity-smoothed preview command
- `/nav2_dry_run/instruction`: human-readable current instruction
- `/nav2_dry_run/plan_summary`: summary of each global path

The launch file does not publish to `/cmd_vel`.

## Install

Copy this package into your workspace:

```bash
cp -r nav2_dry_run ~/merve_slam_2/src/
cd ~/merve_slam_2
colcon build --packages-select nav2_dry_run --symlink-install
source install/setup.bash
```

## Run

Start sensors, LIO-SAM, OctoMap and pointcloud_to_laserscan first, then:

```bash
ros2 launch nav2_dry_run nav2_dry_run.launch.py
```

Check that Nav2 does not publish to the real vehicle command topic:

```bash
ros2 topic info /cmd_vel --verbose
```

The Nav2 dry-run stack should not appear as a publisher.

Read the live instruction:

```bash
ros2 topic echo /nav2_dry_run/instruction
```

Read final isolated velocity preview:

```bash
ros2 topic echo /nav2_dry_run/cmd_vel
```

Read path summary:

```bash
ros2 topic echo /nav2_dry_run/plan_summary
```

The default wheelbase is 1.22 m. Change `wheelbase_m` in the launch file if
the vehicle's actual wheelbase differs.
