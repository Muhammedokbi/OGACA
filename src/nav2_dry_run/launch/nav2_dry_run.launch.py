#!/usr/bin/env python3

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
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
    gps_odom_topic = LaunchConfiguration("gps_odom_topic")
    direct_gps_odom = LaunchConfiguration("direct_gps_odom")
    raw_lidar_topic = LaunchConfiguration("raw_lidar_topic")
    raw_lidar_frame = LaunchConfiguration("raw_lidar_frame")
    make_scan_from_raw_lidar = LaunchConfiguration("make_scan_from_raw_lidar")
    yaw_offset_deg = LaunchConfiguration("yaw_offset_deg")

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

    private_tf_topic = "/nav2_gps/tf"
    private_tf_static_topic = "/nav2_gps/tf_static"

    common_remappings = [
        ("/tf", private_tf_topic),
        ("/tf_static", private_tf_static_topic),
    ]

    unfiltered_preview_topic = "/nav2_dry_run/cmd_vel_unfiltered"
    raw_preview_topic = "/nav2_dry_run/cmd_vel_raw"
    final_preview_topic = "/nav2_dry_run/cmd_vel"

    lifecycle_nodes = [
        "controller_server",
        "smoother_server",
        "planner_server",
        "behavior_server",
        # The smoother must be ACTIVE before navigation starts so the command reporter can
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
            description=(
                "Start automatic /scan-triggered Nav2 avoidance supervisor "
                "(LiDAR-based curved escape route) for obstacles the ZED "
                "does NOT see up close. Whenever the ZED gate in main.py "
                "fires (nav2_kapat), the whole nav2_dry_run process - "
                "including this supervisor - is killed, so no curving "
                "maneuver can run while ZED sees an obstacle; the vehicle "
                "just stops."
            ),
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
            default_value="false",
            description=(
                "Start the independent LiDAR hard-stop safety gate "
                "(/guvenlik/dur). Disabled by default; obstacle handling "
                "is left to Nav2's own avoidance/costmap."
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
            "direct_gps_odom",
            default_value="true",
            description=(
                "true: raw GPS fix + heading + GPS velocity; "
                "false: fallback to /mavros/local_position/odom"
            ),
        ),

        DeclareLaunchArgument(
            "gps_odom_topic",
            default_value="/mavros/local_position/odom",
            description="MAVROS RTK/GPS-backed local odometry input",
        ),

        DeclareLaunchArgument(
            "raw_lidar_topic",
            default_value="/rslidar_points",
            description="Raw LiDAR PointCloud2 input (no LIO-SAM)",
        ),

        DeclareLaunchArgument(
            "raw_lidar_frame",
            default_value="rslidar",
            description="Frame id used by raw RoboSense PointCloud2",
        ),

        DeclareLaunchArgument(
            "make_scan_from_raw_lidar",
            default_value="true",
            description="Convert raw LiDAR PointCloud2 directly to /scan",
        ),

        DeclareLaunchArgument(
            "yaw_offset_deg",
            default_value="0.0",
            description="Optional MAVROS heading mounting correction in degrees",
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

        # Private map -> odom for Nav2 only. map and odom share ENU axes.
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

        # nav2_base_link is intentionally the ground point directly UNDER the LiDAR.
        # Vehicle footprint is shifted 0.81 m backward around this base.
        Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            name="nav2_base_to_lidar_static",
            output="screen",
            arguments=[
                "--x", "0.0",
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

        # RoboSense drivers commonly publish raw clouds in frame `rslidar`.
        # Treat it as the LiDAR sensor frame and make it available in Nav2's
        # private TF tree. If your driver already publishes `lidar_link`, this
        # extra frame is simply unused.
        Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            name="nav2_lidar_to_raw_lidar_static",
            output="screen",
            arguments=[
                "--x", "0.0",
                "--y", "0.0",
                "--z", "0.0",
                "--roll", "0.0",
                "--pitch", "0.0",
                "--yaw", "0.0",
                "--frame-id", "lidar_link",
                "--child-frame-id", raw_lidar_frame,
            ],
            remappings=common_remappings,
        ),

        # Default: direct GPS/RTK position + configured FCU heading source +
        # GPS velocity. This path does not consume local_position or IMU topics.
        Node(
            package="nav2_dry_run_cpp",
            executable="gps_fix_odom_bridge",
            name="gps_fix_odom_bridge",
            output="screen",
            parameters=[{
                "fix_topic": "/mavros/global_position/raw/fix",
                "heading_topic": "/mavros/global_position/compass_hdg",
                # gps_cog (GPS COG) donusu, arac dururken (bench testinde
                # veya cok yavas kacis manevralarinda) HIC guncellenmiyordu -
                # yon "son bilinen" donuk deger olarak kaliyordu, bu da kacis
                # rotasinin GERCEK yonle uyusmayip TERS/YANLIS tarafa
                # cizilmesine sebep oluyordu (sahada dogrulandi). ArduPilot'un
                # kendi EKF'i (mavros_ekf) denendi ama manyetik pusula zaten
                # devre disi oldugundan (donuk monteli + gurultulu) ArduPilot'un
                # dahili yaw kaynagi da guvenilmez cikti: nav2_base_link yonu
                # gercek kuzeyle uyusmuyordu, bu da kacis rotasinin (LiDAR
                # noktalari harita cercevesine yanlis yonle yerlesiyor) GPS'e
                # cevrilince SEKLI BOZUK/DONMUS cikmasina sebep oluyordu
                # (sahada dogrulandi). dual_gps_debug (bizim KENDI cift-GPS
                # moving-baseline hesabimiz) denendi ama RTK-FIXED olmayan
                # fix'lerde baseline (~0.5-1.5m) GPS gurultusunun (metrelerce)
                # altinda kalıyor, cogu ciftte "Dual GPS baseline rejected"
                # ile reddediliyordu. filtered_yaw HICBIR ZAMAN olusmuyordu
                # (pusula da devre disi) -> publish_tick() odometriyi HIC
                # yayinlamiyordu -> auto_avoidance_supervisor sensor_data_fresh
                # kontrolunde sonsuza kadar takiliyordu -> engel algilama/kacis
                # HIC TETIKLENMEDI, arac sahada engele CARPTI. gps_cog RTK'ya
                # bagimli degil (sadece GPS Doppler hiz vektoru), arac bir kere
                # >=cog_min_speed_mps hizina ulasinca filtered_yaw kalici olarak
                # kilitlenir ve odometri hep akar - dusuk hizda yon donuk kalsa
                # bile (bilinen, ayri bir tradeoff) engel algilama BLOKE OLMAZ.
                "heading_source": "gps_cog",
                "local_position_topic": "/mavros/local_position/pose",
                "cog_min_speed_mps": 0.4,
                # navigation/main.py'deki COG_MIN_SPEED_KACINMA/HEADING_ALPHA_KACINMA
                # ile ayni: /nav2_avoidance/state NAVIGATING oldugunda (yavas
                # kacinma manevrasi) bu esiklere gecilir.
                "avoidance_state_topic": "/nav2_avoidance/state",
                "cog_min_speed_mps_avoidance": 0.10,
                "heading_filter_gain_avoidance": 0.5,
                "gps1_raw_topic": "/mavros/gpsstatus/gps1/raw",
                "gps2_raw_topic": "/mavros/gpsstatus/gps2/raw",
                "gps1_is_right": True,
                "dual_gps_min_baseline_m": 0.50,
                "dual_gps_max_age_s": 1.0,
                "dual_gps_yaw_offset_deg": -90.0,
                "dual_gps_compass_fallback": True,
                "dual_gps_max_baseline_m": 1.50,
                "dual_gps_pair_max_dt_s": 0.35,
                "dual_compass_lock_samples": 15,
                "dual_compass_lock_max_spread_deg": 12.0,
                "dual_gps_average_samples": 5,
                "velocity_topic": "/mavros/global_position/raw/gps_vel",
                "output_odom_topic": "/nav2_dry_run/odometry",
                "odom_frame": "odom",
                "output_child_frame": "nav2_base_link",
                "yaw_offset_deg": yaw_offset_deg,
                "flatten_z": True,
                # Raw GPS/old base reference -> new centered Nav2 base_link.
                "fix_to_base_x_m": 0.0,
                "fix_to_base_y_m": 0.0,
                "publish_rate_hz": 30.0,
                "origin_settle_s": 2.0,
                "origin_min_samples": 6,
                "position_correction_gain": 0.35,
                # navigation/main.py HEADING_ALPHA: field-tuned so GPS/heading noise
                # doesn't jerk the steering around.
                "heading_filter_gain": 0.2,
                "fix_timeout_s": 2.0,
                "heading_timeout_s": 2.0,
                "velocity_timeout_s": 1.0,
                "use_velocity_prediction": True,
            }],
            remappings=common_remappings,
            condition=IfCondition(direct_gps_odom),
        ),

        # Fallback: MAVROS local state estimator odometry. This node itself does
        # not subscribe to IMU, but the FCU local estimator may fuse IMU data.
        Node(
            package="nav2_dry_run_cpp",
            executable="mavros_odom_bridge",
            name="mavros_odom_bridge",
            output="screen",
            parameters=[{
                "input_odom_topic": gps_odom_topic,
                "output_odom_topic": "/nav2_dry_run/odometry",
                "odom_frame": "odom",
                "output_child_frame": "nav2_base_link",
                "zero_xy_on_start": True,
                "zero_z_on_start": True,
                "flatten_z": True,
                "flatten_roll_pitch": True,
                "yaw_offset_deg": yaw_offset_deg,
                "source_to_base_x": 0.0,
                "source_to_base_y": 0.0,
                "source_to_base_z": 0.0,
            }],
            remappings=common_remappings,
            condition=UnlessCondition(direct_gps_odom),
        ),

        # Raw LiDAR -> LaserScan. LIO-SAM deskew/cloud topics are not used.
        # /scan is generated in nav2_base_link. Since base_link is directly under
        # the LiDAR, X/Y require no translation; only the +0.65 m height differs.
        Node(
            package="pointcloud_to_laserscan",
            executable="pointcloud_to_laserscan_node",
            name="nav2_raw_cloud_to_scan",
            output="screen",
            parameters=[{
                "target_frame": "nav2_base_link",
                "transform_tolerance": 0.20,
                "min_height": 0.25,
                "max_height": 0.95,
                "angle_min": -3.141592653589793,
                "angle_max": 3.141592653589793,
                "angle_increment": 0.004363323129985824,
                "scan_time": 0.1,
                "range_min": 0.5,
                "range_max": 30.0,
                "use_inf": True,
                "inf_epsilon": 1.0,
            }],
            remappings=common_remappings + [
                ("cloud_in", raw_lidar_topic),
                ("scan", "/scan"),
            ],
            condition=IfCondition(make_scan_from_raw_lidar),
        ),

        Node(
            package="nav2_controller",
            executable="controller_server",
            name="controller_server",
            output="screen",
            parameters=[configured_params],
            remappings=common_remappings + [
                ("cmd_vel", unfiltered_preview_topic),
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
                ("cmd_vel", unfiltered_preview_topic),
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
            package="nav2_dry_run_cpp",
            executable="forward_only_filter",
            name="nav2_forward_only_filter",
            output="screen",
            parameters=[{
                "input_topic": unfiltered_preview_topic,
                "output_topic": raw_preview_topic,
                # planner_server'daki minimum_turning_radius (nav2_params.yaml)
                # ile HIZALI tutulmali - farkli olursa planner daha keskin bir
                # rota cizer ama bu filtre gercek acisal hizi daha genis bir
                # yaricapa geri kirpar, planlanan kavis hic uygulanamaz.
                "minimum_turning_radius_m": 1.8,
            }],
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
            package="nav2_dry_run_cpp",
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
            package="nav2_dry_run_cpp",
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
                # Engel yakininda Nav2 surekli kucuk kucuk yeniden planlar;
                # eski (siki) toleranslarla plan neredeyse hicbir zaman
                # stable_wait_s kadar "materially unchanged" kalamiyor, bu
                # yuzden SADECE kisa/parcali parcalar yayinlaniyordu (rotanin
                # engelden sonra asil serit/rotaya geri donen kismi hic
                # yayinlanmiyordu). Toleranslar gevsetilerek kucuk ardisik
                # replan farklari "ayni rota" sayilir, tum uzun rota
                # (donus dahil) tek parca stabillesip yayinlanabilsin diye.
                "stable_wait_s": 0.80,
                "shape_tolerance_m": 0.70,
                "endpoint_tolerance_m": 0.70,
                "length_tolerance_m": 1.50,
                "comparison_samples": 50,
                "gps_max_age_s": 1.0,
                "odom_max_age_s": 1.0,
                "use_path_z_for_altitude": False,
                "gps_route_rotation_deg": 0.0,
                "gps_route_mirror_lateral": False,
                "gps_to_base_x_m": 0.0,
                "gps_to_base_y_m": 0.0,
            }],
            remappings=common_remappings,
        ),

        Node(
            package="nav2_dry_run_cpp",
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
            package="nav2_dry_run_cpp",
            executable="safety_gate",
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
                # Varsayilan (4.0 sn) bu makinede (ayni anda YOLOPv2/serit-ZED
                # ~200% CPU, mavros, engel-ZED, rviz vb. calisirken) CPU sirasi
                # bulamayan bir dugumun nabzini kacirmasina ve
                # lifecycle_manager'in TUM yigini SEBEPSIZ YERE kapatmasina yol
                # aciyordu (sirayla smoother_server, controller_server...).
                # Daha toleranslı bir esik gercek bir dugum coktugunde hala
                # yakalar, sadece geçici CPU sikismasinda yanlis alarm vermez.
                "bond_timeout": 15.0,
            }],
        ),
    ])
