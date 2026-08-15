#!/usr/bin/env python3

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterFile
from nav2_common.launch import RewrittenYaml


def generate_launch_description():

    package_share = get_package_share_directory('nav2_dry_run')

    params_file = LaunchConfiguration('params_file')
    use_sim_time = LaunchConfiguration('use_sim_time')
    autostart = LaunchConfiguration('autostart')

    configured_params = ParameterFile(
        RewrittenYaml(
            source_file=params_file,
            root_key='',
            param_rewrites={
                'use_sim_time': use_sim_time,
                'autostart': autostart,
            },
            convert_types=True,
        ),
        allow_substs=True,
    )

    common_remappings = [
        ('/tf', 'tf'),
        ('/tf_static', 'tf_static'),
    ]

    # IMPORTANT:
    # No node in this launch publishes to /cmd_vel.
    # All motion requests are isolated under /nav2_dry_run/.
    raw_preview_topic = '/nav2_dry_run/cmd_vel_raw'
    final_preview_topic = '/nav2_dry_run/cmd_vel'

    lifecycle_nodes = [
        'controller_server',
        'smoother_server',
        'planner_server',
        'behavior_server',
        'bt_navigator',
        'velocity_smoother',
    ]

    return LaunchDescription([

        DeclareLaunchArgument(
            'params_file',
            default_value=os.path.join(
                package_share,
                'config',
                'nav2_params.yaml',
            ),
            description='Full path to Nav2 dry-run parameter file',
        ),

        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='Use simulation clock',
        ),

        DeclareLaunchArgument(
            'autostart',
            default_value='true',
            description='Automatically activate Nav2 lifecycle nodes',
        ),

        Node(
            package='nav2_controller',
            executable='controller_server',
            name='controller_server',
            output='screen',
            parameters=[configured_params],
            remappings=common_remappings + [
                ('cmd_vel', raw_preview_topic),
            ],
        ),
        Node(
            package='nav2_dry_run',
            executable='lio_odom_bridge',
            name='lio_odom_bridge',
            output='screen',
            parameters=[{
                'input_odom_topic': '/lio_sam/mapping/odometry',
                'output_odom_topic': '/nav2_dry_run/odometry',
                'odom_frame': 'odom',
                'base_frame': 'base_link',
                'lidar_frame': 'lidar_link',
            }],
        ),

        Node(
            package='nav2_smoother',
            executable='smoother_server',
            name='smoother_server',
            output='screen',
            parameters=[configured_params],
            remappings=common_remappings,
        ),

        Node(
            package='nav2_planner',
            executable='planner_server',
            name='planner_server',
            output='screen',
            parameters=[configured_params],
            remappings=common_remappings,
        ),

        Node(
            package='nav2_behaviors',
            executable='behavior_server',
            name='behavior_server',
            output='screen',
            parameters=[configured_params],
            remappings=common_remappings + [
                ('cmd_vel', raw_preview_topic),
            ],
        ),

        Node(
            package='nav2_bt_navigator',
            executable='bt_navigator',
            name='bt_navigator',
            output='screen',
            parameters=[configured_params],
            remappings=common_remappings,
        ),

        Node(
            package='nav2_velocity_smoother',
            executable='velocity_smoother',
            name='velocity_smoother',
            output='screen',
            parameters=[configured_params],
            remappings=common_remappings + [
                ('cmd_vel', raw_preview_topic),
                ('cmd_vel_smoothed', final_preview_topic),
            ],
        ),

        Node(
            package='nav2_dry_run',
            executable='command_reporter',
            name='nav2_command_reporter',
            output='screen',
            parameters=[{
                'use_sim_time': use_sim_time,
                'input_topic': final_preview_topic,
                'instruction_topic': '/nav2_dry_run/instruction',
                'plan_topic': '/plan',
                'plan_summary_topic': '/nav2_dry_run/plan_summary',
                'wheelbase_m': 1.74,
                'report_rate_hz': 2.0,
                'stale_timeout_s': 1.0,
            }],
        ),

        Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager_navigation',
            output='screen',
            parameters=[{
                'use_sim_time': use_sim_time,
                'autostart': autostart,
                'node_names': lifecycle_nodes,
            }],
        ),
    ])
