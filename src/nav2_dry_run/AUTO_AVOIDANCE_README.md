# Automatic Nav2 Obstacle Avoidance

This extension keeps the existing LIO-SAM + Nav2 dry-run architecture intact.

## Intended behavior

1. Normal vehicle control runs independently from Nav2.
2. LIO-SAM, `/scan`, Nav2 costmaps, planner and controller remain alive.
3. `auto_avoidance_supervisor` checks whether the CURRENT Ackermann steering
   will make the real vehicle rectangle collide within the next 2 m of travel.
   A close point on the side does not trigger unless the swept footprint hits it.
4. On a confirmed collision:
   - `/nav2_avoidance/active = true`
   - `/nav2_avoidance/stop_request = true`
   - candidate forward goals are tested with `ComputePathToPose`
   - one simple valid candidate is chosen
   - `NavigateToPose` is sent
   - stop_request becomes false after Nav2 accepts the goal
   - Nav2's isolated velocity is exposed only on `/nav2_avoidance/cmd_vel`
5. The exact synthetic goal does not have to be reached. Once the vehicle has
   passed the obstacle, recovered close to the original heading, and has a clear
   2 m forward corridor for a stable hold time, the supervisor cancels Nav2 and
   returns to NORMAL.
6. If a thick/previously unseen obstacle later invalidates the first goal,
   the supervisor retries a farther forward goal. It does not continuously spam
   new goals while navigating.

## Ackermann topic contract

A companion interface package is included:

`nav2_dry_run_msgs/msg/AckermannNow`

```
std_msgs/Header header
float64 right_wheel_angle
float64 left_wheel_angle
```

Unit: radians.

Sign convention:
- positive = left
- negative = right
- zero = straight

Until `/ackerman_now` exists, the supervisor can temporarily assume straight
steering (`assume_straight_when_steering_missing: true`).

Test publisher:

```bash
ros2 topic pub /ackerman_now nav2_dry_run_msgs/msg/AckermannNow \
  "{right_wheel_angle: 0.0, left_wheel_angle: 0.0}" -r 10
```

## Build

Place BOTH packages in `~/OGACA/src/`:

- `nav2_dry_run`
- `nav2_dry_run_msgs`

Then:

```bash
cd ~/OGACA
source /opt/ros/jazzy/setup.bash
colcon build --packages-select nav2_dry_run_msgs nav2_dry_run --symlink-install
source install/setup.bash
```

Start the existing launch normally:

```bash
ros2 launch nav2_dry_run nav2_dry_run.launch.py \
  params_file:=/home/lagaca/OGACA/src/nav2_dry_run/config/nav2_params.yaml \
  auto_avoidance:=true
```

Disable only the automatic supervisor if needed:

```bash
ros2 launch nav2_dry_run nav2_dry_run.launch.py \
  params_file:=/home/lagaca/OGACA/src/nav2_dry_run/config/nav2_params.yaml \
  auto_avoidance:=false
```

## Integration topics

Inputs:
- `/scan`
- `/nav2_dry_run/odometry`
- `/ackerman_now`
- `/nav2_dry_run/cmd_vel`

Outputs:
- `/nav2_avoidance/active` (`std_msgs/Bool`)
- `/nav2_avoidance/stop_request` (`std_msgs/Bool`)
- `/nav2_avoidance/cmd_vel` (`geometry_msgs/Twist`)
- `/nav2_avoidance/state` (`std_msgs/String`)
- `/nav2_avoidance/debug` (`std_msgs/String`)
- `/nav2_avoidance/collision_distance` (`std_msgs/Float32`)
- `/nav2_avoidance/collision_point` (`geometry_msgs/PointStamped`)
- `/nav2_avoidance/goal` (`geometry_msgs/PoseStamped`)

Recommended vehicle-side handoff logic:

```
if stop_request:
    command zero / brake
elif active:
    use /nav2_avoidance/cmd_vel
else:
    use normal driving controller
```

The package intentionally does not publish to the real `/cmd_vel`, so the
existing vehicle actuation interface remains isolated.

## Manual goal tools

These are diagnostic helpers only. The automatic supervisor does NOT shell out
to these commands; it uses the same relative-coordinate math internally.

Absolute map goal:

```bash
ros2 run nav2_dry_run_cpp navgoal_abs 5.0 2.0 -0.83
```

Relative current-pose goal:

```bash
ros2 run nav2_dry_run_cpp navgoal_rel 1.0 1.0 0
```

For `navgoal_rel`, `DX+` is forward, `DY+` is left, and `DTHETA=0` preserves
the current heading.
