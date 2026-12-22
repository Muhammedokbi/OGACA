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
  `src/nav2_dry_run_cpp/src/gps_surus.cpp` through `navigation/drive_math.py`. The native C++ Nav2 forward-only
  velocity filter calls Rust for its speed/yaw-rate limiting calculation.
  The independent obstacle-stop reasons and DUR/SERBEST heartbeat are also
  owned by Rust; Python ZED observers use a temporary FFI adapter until their
  camera and inference loops are migrated.

`crates/ogaca_ekran` is the operator screen server (std-only HTTP). It serves
`operator_ui/web`, manages services through `ogaca_ui_core::ServiceManager`,
reads JSON telemetry from the C++ `operator_telemetry_bridge`, runs the phone
TCP listener, and opens the screen as an app window. Start it with
`operator_ui/baslat.sh`. The former egui and Qt operator UIs were retired.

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

The workspace is pinned to Rust 1.90.0 because the screen window (wry/tao,
feature `pencere`) needs it. From this directory, run
`cargo check --workspace` to compile the libraries and `cargo test --workspace`
to run hardware-independent regression tests for migrated behavior. The Docker
image builds `ogaca_ui_core` as `libogaca_ui_core.so` for the Python
compatibility layer.
