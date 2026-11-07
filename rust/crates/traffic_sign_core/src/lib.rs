//! Hardware-independent domain types for the traffic-sign migration.
//!
//! This crate deliberately does not select an inference runtime, camera API,
//! geometry convention, or ROS interface. Those boundaries remain open until
//! the model export and device APIs are verified.

mod class_map;
mod detection;
mod distance;
mod obstacle;
mod ffi;
mod lane;

pub use class_map::{ClassMap, ClassMapError};
pub use detection::{Detection, DetectionError};
pub use distance::{median_distance_from_depth_roi, DepthRoiError};
pub use obstacle::{obstacle_detected_in_depth_roi, ObstacleDetectionConfig};
pub use lane::{lane_offset, LaneOffsetConfig};
