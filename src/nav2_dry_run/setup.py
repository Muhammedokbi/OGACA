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
            'auto_avoidance_supervisor = nav2_dry_run.auto_avoidance:main',
            'gps_route_viewer = nav2_dry_run.gps_route_viewer:main',
        ],
    },
)
