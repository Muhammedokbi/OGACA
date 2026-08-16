#!/usr/bin/env python3

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterFile
from nav2_common.launch import RewrittenYaml


def generate_launch_description():

    package_share = get_package_share_directory("nav2_dry_run")

    params_file = LaunchConfiguration("params_file")
    use_sim_time = LaunchConfiguration("use_sim_time")
    autostart = LaunchConfiguration("autostart")
    auto_avoidance = LaunchConfiguration("auto_avoidance")
    auto_avoidance_params_file = LaunchConfiguration(
        "auto_avoidance_params_file"
    )
    guvenlik_kapisi = LaunchConfiguration("guvenlik_kapisi")
    guvenlik_kapisi_params_file = LaunchConfiguration(
        "guvenlik_kapisi_params_file"
    )
    nav_to_pose_bt_xml = LaunchConfiguration("nav_to_pose_bt_xml")

    configured_params = ParameterFile(
        RewrittenYaml(
            source_file=params_file,
            root_key="",
            param_rewrites={
                "use_sim_time": use_sim_time,
                "autostart": autostart,
            },
            convert_types=True,
        ),
        allow_substs=True,
    )

    private_tf_topic = "/nav2_dry_run/tf"
    private_tf_static_topic = "/nav2_dry_run/tf_static"

    common_remappings = [
        ("/tf", private_tf_topic),
        ("/tf_static", private_tf_static_topic),
    ]

    raw_preview_topic = "/nav2_dry_run/cmd_vel_raw"
    final_preview_topic = "/nav2_dry_run/cmd_vel"

    lifecycle_nodes = [
        "controller_server",
        "smoother_server",
        "planner_server",
        "behavior_server",
        # The smoother must be ACTIVE before navigation starts so /merve can
        # continuously observe the final preview command.
        "velocity_smoother",
        "bt_navigator",
    ]

    return LaunchDescription([

        DeclareLaunchArgument(
            "params_file",
            default_value=os.path.join(
                package_share,
                "config",
                "nav2_params.yaml",
            ),
            description="Full path to Nav2 dry-run parameter file",
        ),

        DeclareLaunchArgument(
            "use_sim_time",
            default_value="false",
        ),

        DeclareLaunchArgument(
            "autostart",
            default_value="true",
        ),

        DeclareLaunchArgument(
            "auto_avoidance",
            default_value="true",
            description="Start automatic scan-triggered Nav2 avoidance supervisor",
        ),

        DeclareLaunchArgument(
            "auto_avoidance_params_file",
            default_value=os.path.join(
                package_share,
                "config",
                "auto_avoidance.yaml",
            ),
        ),

        DeclareLaunchArgument(
            "guvenlik_kapisi",
            default_value="true",
            description=(
                "Start the independent LiDAR hard-stop safety gate "
                "(/guvenlik/dur). Not part of auto_avoidance; has no Nav2/"
                "TF/odometry dependency, so keep this true even if "
                "auto_avoidance is disabled."
            ),
        ),

        DeclareLaunchArgument(
            "guvenlik_kapisi_params_file",
            default_value=os.path.join(
                package_share,
                "config",
                "guvenlik.yaml",
            ),
        ),

        DeclareLaunchArgument(
            "nav_to_pose_bt_xml",
            default_value=os.path.join(
                package_share,
                "behavior_trees",
                "navigate_to_pose_stable.xml",
            ),
            description=(
                "NavigateToPose BT. Stable default replans only when "
                "the current path becomes invalid, the goal changes, "
                "or the path is older than 30 seconds."
            ),
        ),

        # Private map -> odom for Nav2 only.
        Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            name="nav2_map_to_odom_static",
            output="screen",
            arguments=[
                "--x", "0.0",
                "--y", "0.0",
                "--z", "0.0",
                "--roll", "0.0",
                "--pitch", "0.0",
                "--yaw", "0.0",
                "--frame-id", "map",
                "--child-frame-id", "odom",
            ],
            remappings=common_remappings,
        ),

        # Physical vehicle-base -> lidar transform, but published only into
        # Nav2's private TF tree.
        Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            name="nav2_base_to_lidar_static",
            output="screen",
            arguments=[
                "--x", "0.124",
                "--y", "0.0",
                "--z", "0.65",
                "--qx", "0.0",
                "--qy", "0.0",
                "--qz", "0.0",
                "--qw", "1.0",
                "--frame-id", "nav2_base_link",
                "--child-frame-id", "lidar_link",
            ],
            remappings=common_remappings,
        ),

        # Converts LIO-SAM lidar pose to Nav2 vehicle-base pose and publishes
        # both reliable odometry and private odom -> nav2_base_link TF.
        Node(
            package="nav2_dry_run",
            executable="lio_odom_bridge",
            name="lio_odom_bridge",
            output="screen",
            parameters=[{
                "input_odom_topic": "/lio_sam/mapping/odometry",
                "output_odom_topic": "/nav2_dry_run/odometry",
                "odom_frame": "odom",
                "output_child_frame": "nav2_base_link",
                "base_to_lidar_x": 0.124,
                "base_to_lidar_y": 0.0,
                "base_to_lidar_z": 0.65,
                "base_to_lidar_qx": 0.0,
                "base_to_lidar_qy": 0.0,
                "base_to_lidar_qz": 0.0,
                "base_to_lidar_qw": 1.0,
            }],
            remappings=common_remappings,
        ),

        Node(
            package="nav2_controller",
            executable="controller_server",
            name="controller_server",
            output="screen",
            parameters=[configured_params],
            remappings=common_remappings + [
                ("cmd_vel", raw_preview_topic),
            ],
        ),

        Node(
            package="nav2_smoother",
            executable="smoother_server",
            name="smoother_server",
            output="screen",
            parameters=[configured_params],
            remappings=common_remappings,
        ),

        Node(
            package="nav2_planner",
            executable="planner_server",
            name="planner_server",
            output="screen",
            parameters=[configured_params],
            remappings=common_remappings,
        ),

        Node(
            package="nav2_behaviors",
            executable="behavior_server",
            name="behavior_server",
            output="screen",
            parameters=[configured_params],
            remappings=common_remappings + [
                ("cmd_vel", raw_preview_topic),
            ],
        ),

        Node(
            package="nav2_bt_navigator",
            executable="bt_navigator",
            name="bt_navigator",
            output="screen",
            parameters=[
                configured_params,
                {
                    # Use a stable global path instead of the Nav2 default
                    # 1 Hz periodic replanning tree.
                    "default_nav_to_pose_bt_xml": nav_to_pose_bt_xml,
                },
            ],
            remappings=common_remappings,
        ),

        Node(
            package="nav2_velocity_smoother",
            executable="velocity_smoother",
            name="velocity_smoother",
            output="screen",
            parameters=[configured_params],
            remappings=common_remappings + [
                ("cmd_vel", raw_preview_topic),
                ("cmd_vel_smoothed", final_preview_topic),
            ],
        ),

        # Continuously prune the already-passed visual tail of /plan.
        # RViz should display /nav2_dry_run/plan_remaining for a moving path view.
        Node(
            package="nav2_dry_run",
            executable="remaining_plan_publisher",
            name="nav2_remaining_plan",
            output="screen",
            parameters=[{
                "use_sim_time": use_sim_time,
                "plan_topic": "/plan",
                "odom_topic": "/nav2_dry_run/odometry",
                "output_topic": "/nav2_dry_run/plan_remaining",
                "publish_rate_hz": 5.0,
                "keep_behind_m": 0.15,
                "goal_clear_distance_m": 0.30,
            }],
        ),

        # Publish the COMPLETE global path only after it has remained
        # materially unchanged for a short stability interval. The stable route
        # is also converted to WGS84 GPS points and published once per route.
        # TRANSIENT_LOCAL QoS keeps the last route available to late subscribers.
        Node(
            package="nav2_dry_run",
            executable="stable_gps_path_publisher",
            name="nav2_stable_gps_path",
            output="screen",
            parameters=[{
                "use_sim_time": use_sim_time,
                "plan_topic": "/plan",
                "odom_topic": "/nav2_dry_run/odometry",
                "gps_topic": "/mavros/global_position/raw/fix",
                "stable_plan_topic": "/nav2_dry_run/stable_plan",
                "stable_gps_path_topic": "/nav2_dry_run/stable_gps_path",
                "stable_wait_s": 2.0,
                "shape_tolerance_m": 0.25,
                "endpoint_tolerance_m": 0.25,
                "length_tolerance_m": 0.50,
                "comparison_samples": 50,
                "gps_max_age_s": 1.0,
                "odom_max_age_s": 1.0,
                "use_path_z_for_altitude": False,
            }],
            remappings=common_remappings,
        ),

        Node(
            package="nav2_dry_run",
            executable="command_reporter",
            name="nav2_command_reporter",
            output="screen",
            parameters=[{
                "use_sim_time": use_sim_time,
                "input_topic": final_preview_topic,
                "fallback_input_topic": raw_preview_topic,
                "instruction_topic": "/nav2_dry_run/instruction",
                "plan_topic": "/plan",
                "plan_summary_topic": "/nav2_dry_run/plan_summary",
                "wheelbase_m": 1.74,
                "report_rate_hz": 10.0,
                "stale_timeout_s": 1.0,
            }],
        ),

        # Automatic obstacle avoidance supervisor.
        # It only exposes gated Nav2 commands on /nav2_avoidance/cmd_vel.
        # It never publishes to the real /cmd_vel.
        Node(
            package="nav2_dry_run",
            executable="auto_avoidance_supervisor",
            name="nav2_auto_avoidance",
            output="screen",
            parameters=[
                auto_avoidance_params_file,
                {"use_sim_time": use_sim_time},
            ],
            remappings=common_remappings,
            condition=IfCondition(auto_avoidance),
        ),

        # Bagimsiz EK GUVENLIK katmani (hard e-stop). Nav2/TF/odometriden
        # bagimsizdir; sadece rslidar_sdk'nin ham nokta bulutunu okur,
        # /guvenlik/dur yayinlar. auto_avoidance ile YARISMAZ - o rota
        # bulmaya calisir, bu sadece "2 m icinde engel varsa dur" der ve
        # surus koprusunde her --kapi-modu icin kosulsuz uygulanir.
        Node(
            package="nav2_dry_run",
            executable="guvenlik_kapisi",
            name="guvenlik_kapisi",
            output="screen",
            parameters=[
                guvenlik_kapisi_params_file,
            ],
            condition=IfCondition(guvenlik_kapisi),
        ),

        Node(
            package="nav2_lifecycle_manager",
            executable="lifecycle_manager",
            name="lifecycle_manager_navigation",
            output="screen",
            parameters=[{
                "use_sim_time": use_sim_time,
                "autostart": autostart,
                "node_names": lifecycle_nodes,
            }],
        ),
    ])
