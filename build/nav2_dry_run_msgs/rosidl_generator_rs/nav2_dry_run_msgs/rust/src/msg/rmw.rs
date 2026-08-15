#[cfg(feature = "serde")]
use serde::{Deserialize, Serialize};


#[link(name = "nav2_dry_run_msgs__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__nav2_dry_run_msgs__msg__AckermannNow() -> *const std::ffi::c_void;
}

#[link(name = "nav2_dry_run_msgs__rosidl_generator_c")]
extern "C" {
    fn nav2_dry_run_msgs__msg__AckermannNow__init(msg: *mut AckermannNow) -> bool;
    fn nav2_dry_run_msgs__msg__AckermannNow__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<AckermannNow>, size: usize) -> bool;
    fn nav2_dry_run_msgs__msg__AckermannNow__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<AckermannNow>);
    fn nav2_dry_run_msgs__msg__AckermannNow__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<AckermannNow>, out_seq: *mut rosidl_runtime_rs::Sequence<AckermannNow>) -> bool;
}

// Corresponds to nav2_dry_run_msgs__msg__AckermannNow
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]

/// Current physical front-wheel steering angles.
/// Unit: radians
/// Sign convention used by auto_avoidance_supervisor:
///   positive = left turn
///   negative = right turn

#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct AckermannNow {

    // This member is not documented.
    #[allow(missing_docs)]
    pub header: std_msgs::msg::rmw::Header,


    // This member is not documented.
    #[allow(missing_docs)]
    pub right_wheel_angle: f64,


    // This member is not documented.
    #[allow(missing_docs)]
    pub left_wheel_angle: f64,

}



impl Default for AckermannNow {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !nav2_dry_run_msgs__msg__AckermannNow__init(&mut msg as *mut _) {
        panic!("Call to nav2_dry_run_msgs__msg__AckermannNow__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for AckermannNow {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { nav2_dry_run_msgs__msg__AckermannNow__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { nav2_dry_run_msgs__msg__AckermannNow__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { nav2_dry_run_msgs__msg__AckermannNow__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for AckermannNow {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for AckermannNow where Self: Sized {
  const TYPE_NAME: &'static str = "nav2_dry_run_msgs/msg/AckermannNow";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__nav2_dry_run_msgs__msg__AckermannNow() }
  }
}


#[link(name = "nav2_dry_run_msgs__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__nav2_dry_run_msgs__msg__MerveCommand() -> *const std::ffi::c_void;
}

#[link(name = "nav2_dry_run_msgs__rosidl_generator_c")]
extern "C" {
    fn nav2_dry_run_msgs__msg__MerveCommand__init(msg: *mut MerveCommand) -> bool;
    fn nav2_dry_run_msgs__msg__MerveCommand__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<MerveCommand>, size: usize) -> bool;
    fn nav2_dry_run_msgs__msg__MerveCommand__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<MerveCommand>);
    fn nav2_dry_run_msgs__msg__MerveCommand__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<MerveCommand>, out_seq: *mut rosidl_runtime_rs::Sequence<MerveCommand>) -> bool;
}

// Corresponds to nav2_dry_run_msgs__msg__MerveCommand
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct MerveCommand {

    // This member is not documented.
    #[allow(missing_docs)]
    pub header: std_msgs::msg::rmw::Header,

    /// WAITING, ACTIVE, STOPPED, STALE, INVALID_ACKERMANN
    pub state: rosidl_runtime_rs::String,

    /// True only while a fresh Nav2 Twist command exists and it is meaningful.
    pub has_command: bool,

    /// True when the command is compatible with the Ackermann vehicle model.
    pub ackermann_valid: bool,

    /// İLERİ, GERİ, DUR
    pub direction: rosidl_runtime_rs::String,

    /// Absolute vehicle speed.
    pub speed_mps: f64,

    /// SOLA, SAĞA, DÜZ
    pub steering_direction: rosidl_runtime_rs::String,

    /// Signed equivalent bicycle-model steering angle.
    /// Positive = left, negative = right.
    pub steering_angle_deg: f64,

    /// SOLA, SAĞA, DÜZ
    pub yaw_direction: rosidl_runtime_rs::String,

    /// Signed yaw rate. Positive = left yaw, negative = right yaw.
    pub yaw_rate_deg_s: f64,

    /// Absolute turn radius. Straight motion uses +inf.
    pub turn_radius_m: f64,

    /// Original Nav2 command values, preserved for debugging.
    pub linear_x_mps: f64,


    // This member is not documented.
    #[allow(missing_docs)]
    pub angular_z_radps: f64,

    /// Same human-readable information printed by nav2_command_reporter.
    pub summary: rosidl_runtime_rs::String,

}



impl Default for MerveCommand {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !nav2_dry_run_msgs__msg__MerveCommand__init(&mut msg as *mut _) {
        panic!("Call to nav2_dry_run_msgs__msg__MerveCommand__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for MerveCommand {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { nav2_dry_run_msgs__msg__MerveCommand__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { nav2_dry_run_msgs__msg__MerveCommand__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { nav2_dry_run_msgs__msg__MerveCommand__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for MerveCommand {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for MerveCommand where Self: Sized {
  const TYPE_NAME: &'static str = "nav2_dry_run_msgs/msg/MerveCommand";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__nav2_dry_run_msgs__msg__MerveCommand() }
  }
}


#[link(name = "nav2_dry_run_msgs__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__nav2_dry_run_msgs__msg__StableGpsPath() -> *const std::ffi::c_void;
}

#[link(name = "nav2_dry_run_msgs__rosidl_generator_c")]
extern "C" {
    fn nav2_dry_run_msgs__msg__StableGpsPath__init(msg: *mut StableGpsPath) -> bool;
    fn nav2_dry_run_msgs__msg__StableGpsPath__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<StableGpsPath>, size: usize) -> bool;
    fn nav2_dry_run_msgs__msg__StableGpsPath__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<StableGpsPath>);
    fn nav2_dry_run_msgs__msg__StableGpsPath__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<StableGpsPath>, out_seq: *mut rosidl_runtime_rs::Sequence<StableGpsPath>) -> bool;
}

// Corresponds to nav2_dry_run_msgs__msg__StableGpsPath
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]

/// A complete Nav2 global path converted to WGS84 GPS points.
/// This message is published only after the source /plan has remained
/// materially unchanged for the configured stability interval.

#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct StableGpsPath {

    // This member is not documented.
    #[allow(missing_docs)]
    pub header: std_msgs::msg::rmw::Header,

    /// Increments only when a materially different stable route is published.
    pub route_id: u32,

    /// Original Nav2 Path frame, normally "map".
    pub source_frame: rosidl_runtime_rs::String,

    /// Total 2D length of the source Nav2 path in metres.
    pub total_length_m: f64,

    /// WGS84 points in the same order as the original Nav2 path.
    pub points: rosidl_runtime_rs::Sequence<sensor_msgs::msg::rmw::NavSatFix>,

}



impl Default for StableGpsPath {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !nav2_dry_run_msgs__msg__StableGpsPath__init(&mut msg as *mut _) {
        panic!("Call to nav2_dry_run_msgs__msg__StableGpsPath__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for StableGpsPath {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { nav2_dry_run_msgs__msg__StableGpsPath__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { nav2_dry_run_msgs__msg__StableGpsPath__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { nav2_dry_run_msgs__msg__StableGpsPath__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for StableGpsPath {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for StableGpsPath where Self: Sized {
  const TYPE_NAME: &'static str = "nav2_dry_run_msgs/msg/StableGpsPath";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__nav2_dry_run_msgs__msg__StableGpsPath() }
  }
}


