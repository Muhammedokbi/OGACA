from setuptools import find_packages
from setuptools import setup

setup(
    name='nav2_dry_run_msgs',
    version='0.1.0',
    packages=find_packages(
        include=('nav2_dry_run_msgs', 'nav2_dry_run_msgs.*')),
)
