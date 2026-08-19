from glob import glob
import os

from setuptools import find_packages, setup

package_name = 'nav2_dry_run'

setup(
    name=package_name,
    version='0.5.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
         ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'behavior_trees'), glob('behavior_trees/*.xml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='yapaygaca',
    maintainer_email='user@example.com',
    description=(
        'Nav2 dry-run launcher and human-readable command reporter. '
        'No command is published to /cmd_vel.'
    ),
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'command_reporter = nav2_dry_run.command_reporter:main',
            'gps_fix_odom_bridge = nav2_dry_run.gps_fix_odom_bridge:main',
            'mavros_odom_bridge = nav2_dry_run.mavros_odom_bridge:main',
            'navgoal_abs = nav2_dry_run.navgoal:abs_main',
            'navgoal_rel = nav2_dry_run.navgoal:rel_main',
            'navgoal_gps = nav2_dry_run.gps_hedef:main',
            'auto_avoidance_supervisor = nav2_dry_run.auto_avoidance:main',
            'remaining_plan_publisher = nav2_dry_run.remaining_plan:main',
            'stable_gps_path_publisher = nav2_dry_run.stable_gps_path:main',
            'guvenlik_kapisi = nav2_dry_run.guvenlik_kapisi:main',
            'gps_route_viewer = nav2_dry_run.gps_route_viewer:main',
            'forward_only_filter = nav2_dry_run.forward_only_filter:main',
        ],
    },
)
