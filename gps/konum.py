"""Compatibility launcher for the native C++/Rust GPS route recorder.

The ROS subscription and CSV recording loop live in
``nav2_dry_run_cpp/gps_route_recorder``; distance calculations use the Rust
``ogaca_ui_core`` library. This wrapper keeps the old invocation available
while downstream scripts and operator instructions are updated.
"""
import os
import shutil
import sys


def main():
    ros2 = shutil.which("ros2")
    if ros2 is None:
        raise SystemExit("ros2 was not found; source the ROS 2 environment first")
    if len(sys.argv) > 1:
        os.environ["OGACA_ROUTE_OUTPUT"] = sys.argv[1]
    os.execv(ros2, [ros2, "run", "nav2_dry_run_cpp", "gps_route_recorder"])


if __name__ == "__main__":
    main()
