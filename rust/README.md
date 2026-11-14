# OGACA Rust workspace

The main workspace contains two dependency-free crates:

- `traffic_sign_core`: model class mapping, validated confidence values,
  traffic-sign depth measurement, and the current sampled ZED obstacle rule.
- `ogaca_ui_core`: route graph construction, nearest-node lookup, A* search,
  and route densification. The native Rust UI uses this planner directly;
  legacy Python callers still bind it through the C ABI during migration.
  `navigation_geometry` contains a ROS-independent Rust translation of the
  Nav2 package's collision geometry, Ackermann curvature, and path metrics.
  `geodesy` owns WGS84 ECEF and ENU conversions. The Nav2 package's
  `gps_convert.py` now acts only as a ctypes compatibility binding to this
  Rust implementation. C/C++ callers can use `include/ogaca_ui_core.h`.
  `gps_filter` contains the GPS constant-velocity Kalman filter; `navigation/gps_filter.py`
  is a temporary API binding used by the existing GPS driving process. The
  Nav2 collision geometry binding also routes its computation through Rust.
  GPS route distance, bearing, and steering calculations are exposed to
  `navigation/main.py` through `navigation/drive_math.py`. The native C++ Nav2 forward-only
  velocity filter calls Rust for its speed/yaw-rate limiting calculation.
  The independent obstacle-stop reasons and DUR/SERBEST heartbeat are also
  owned by Rust; Python ZED observers use a temporary FFI adapter until their
  camera and inference loops are migrated.

`crates/ogaca_operator_ui` is a separate native Rust desktop app workspace. It
uses a pinned eframe release and has map selection, route drawing,
camera-image previews, and explicit ROS 2/Nav2 status.
Its system-status page labels the implementation language for each service
button and shows a live percentage split by active service count (not CPU
utilization). The map page can toggle between nearby route layers and every
`navigation/rotalar/--rota--*.csv` layer.

The native Rust UI is not the default launcher while its screen is brought in
line with the existing operator interface. `operator_ui/baslat.sh` and the Docker
entrypoint keep the existing Tkinter control-center design visible during this
work. The Rust UI remains buildable for ongoing migration and visual-parity
work. GPS driving and several perception processes still use their existing
Python implementations and remain migration work. ROS 2 launch descriptions
also remain Python because that is the ROS 2 launch interface, while the robot
nodes they start are being moved to C++/Rust.

`src/nav2_dry_run_cpp` is the native ROS 2 C++ package. It currently provides
the forward-only command filter (which calls the Rust core for velocity
limiting), the remaining-path visualization publisher, and the Nav2 command
reporter (which uses Rust to summarize plan direction). The corresponding
Python nodes have been removed from the ament Python package and the launch
description now selects the C++ executables.

The new navigation geometry module is not connected to the active Nav2 safety
nodes yet. Keep their current path unchanged until output parity is compared
against recorded and simulated data. The crates do not access ZED, publish ROS
messages, or issue vehicle commands. The perception functions remain
disconnected from live camera paths pending replay comparison. Bounding-box
coordinates, distance units, model format, inference runtime, and camera
adapter remain open. The migrated depth function uses pixel coordinates and
meters; the obstacle function carries over the current ROI, sampling,
patch-median, and near-sample threshold.

The workspace is pinned to Rust 1.85.0 because the operator UI's current
transitive dependencies use the Rust 2024 edition. From this directory, run
`cargo check --workspace` to compile the libraries and `cargo test --workspace`
to run hardware-independent regression tests for migrated behavior. The Docker
image builds `ogaca_ui_core` as `libogaca_ui_core.so` for the Python
compatibility layer.
