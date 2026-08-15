NAV2 ISOLATED TF V2
===================

This revision does not modify LIO-SAM or its global /tf tree.

Private Nav2 TF topics:
  /nav2_dry_run/tf
  /nav2_dry_run/tf_static

Private Nav2 tree:
  map -> odom -> nav2_base_link -> lidar_link

Sources:
  map -> odom:
    private static_transform_publisher

  odom -> nav2_base_link:
    lio_odom_bridge, converted from LIO-SAM T_odom_lidar

  nav2_base_link -> lidar_link:
    private static_transform_publisher
    translation = [0.124, 0.0, 0.65]
    rotation = identity

The bridge also republishes:
  /lio_sam/mapping/odometry (BEST_EFFORT)
  -> /nav2_dry_run/odometry (RELIABLE)

Install:
  cp nav2_dry_run/lio_odom_bridge.py     ~/MERVE/src/nav2_dry_run/nav2_dry_run/lio_odom_bridge.py

  cp launch/nav2_dry_run.launch.py     ~/MERVE/src/nav2_dry_run/launch/nav2_dry_run.launch.py

  cp config/nav2_params.yaml     ~/MERVE/src/nav2_dry_run/config/nav2_params.yaml

Rebuild:
  cd ~/MERVE
  rm -rf build/nav2_dry_run install/nav2_dry_run
  source /opt/ros/jazzy/setup.bash
  colcon build --packages-select nav2_dry_run --symlink-install
  source install/setup.bash

Audit the private tree while Nav2 is running:
  python3 tools/tf_tree_audit.py

Expected:
  DUPLICATE PARENTS: NONE
  map <-> odom: OK
  odom <-> nav2_base_link: OK
  nav2_base_link <-> lidar_link: OK
  map <-> nav2_base_link: OK
  map <-> lidar_link: OK

View Nav2 in a separate RViz:
  ros2 run rviz2 rviz2 --ros-args     -r /tf:=/nav2_dry_run/tf     -r /tf_static:=/nav2_dry_run/tf_static
