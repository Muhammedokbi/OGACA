#[cfg(feature = "serde")]
use serde::{Deserialize, Serialize};



// Corresponds to nav2_dry_run_msgs__msg__AckermannNow
/// Current physical front-wheel steering angles.
/// Unit: radians
/// Sign convention used by auto_avoidance_supervisor:
///   positive = left turn
///   negative = right turn

#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct AckermannNow {

    // This member is not documented.
    #[allow(missing_docs)]
    pub header: std_msgs::msg::Header,


    // This member is not documented.
    #[allow(missing_docs)]
    pub right_wheel_angle: f64,


    // This member is not documented.
    #[allow(missing_docs)]
    pub left_wheel_angle: f64,

}



impl Default for AckermannNow {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::msg::rmw::AckermannNow::default())
  }
}

impl rosidl_runtime_rs::Message for AckermannNow {
  type RmwMsg = super::msg::rmw::AckermannNow;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        header: std_msgs::msg::Header::into_rmw_message(std::borrow::Cow::Owned(msg.header)).into_owned(),
        right_wheel_angle: msg.right_wheel_angle,
        left_wheel_angle: msg.left_wheel_angle,
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        header: std_msgs::msg::Header::into_rmw_message(std::borrow::Cow::Borrowed(&msg.header)).into_owned(),
      right_wheel_angle: msg.right_wheel_angle,
      left_wheel_angle: msg.left_wheel_angle,
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      header: std_msgs::msg::Header::from_rmw_message(msg.header),
      right_wheel_angle: msg.right_wheel_angle,
      left_wheel_angle: msg.left_wheel_angle,
    }
  }
}


// Corresponds to nav2_dry_run_msgs__msg__MerveCommand

// This struct is not documented.
#[allow(missing_docs)]

#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct MerveCommand {

    // This member is not documented.
    #[allow(missing_docs)]
    pub header: std_msgs::msg::Header,

    /// WAITING, ACTIVE, STOPPED, STALE, INVALID_ACKERMANN
    pub state: std::string::String,

    /// True only while a fresh Nav2 Twist command exists and it is meaningful.
    pub has_command: bool,

    /// True when the command is compatible with the Ackermann vehicle model.
    pub ackermann_valid: bool,

    /// İLERİ, GERİ, DUR
    pub direction: std::string::String,

    /// Absolute vehicle speed.
    pub speed_mps: f64,

    /// SOLA, SAĞA, DÜZ
    pub steering_direction: std::string::String,

    /// Signed equivalent bicycle-model steering angle.
    /// Positive = left, negative = right.
    pub steering_angle_deg: f64,

    /// SOLA, SAĞA, DÜZ
    pub yaw_direction: std::string::String,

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
    pub summary: std::string::String,

}



impl Default for MerveCommand {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::msg::rmw::MerveCommand::default())
  }
}

impl rosidl_runtime_rs::Message for MerveCommand {
  type RmwMsg = super::msg::rmw::MerveCommand;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        header: std_msgs::msg::Header::into_rmw_message(std::borrow::Cow::Owned(msg.header)).into_owned(),
        state: msg.state.as_str().into(),
        has_command: msg.has_command,
        ackermann_valid: msg.ackermann_valid,
        direction: msg.direction.as_str().into(),
        speed_mps: msg.speed_mps,
        steering_direction: msg.steering_direction.as_str().into(),
        steering_angle_deg: msg.steering_angle_deg,
        yaw_direction: msg.yaw_direction.as_str().into(),
        yaw_rate_deg_s: msg.yaw_rate_deg_s,
        turn_radius_m: msg.turn_radius_m,
        linear_x_mps: msg.linear_x_mps,
        angular_z_radps: msg.angular_z_radps,
        summary: msg.summary.as_str().into(),
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        header: std_msgs::msg::Header::into_rmw_message(std::borrow::Cow::Borrowed(&msg.header)).into_owned(),
        state: msg.state.as_str().into(),
      has_command: msg.has_command,
      ackermann_valid: msg.ackermann_valid,
        direction: msg.direction.as_str().into(),
      speed_mps: msg.speed_mps,
        steering_direction: msg.steering_direction.as_str().into(),
      steering_angle_deg: msg.steering_angle_deg,
        yaw_direction: msg.yaw_direction.as_str().into(),
      yaw_rate_deg_s: msg.yaw_rate_deg_s,
      turn_radius_m: msg.turn_radius_m,
      linear_x_mps: msg.linear_x_mps,
      angular_z_radps: msg.angular_z_radps,
        summary: msg.summary.as_str().into(),
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      header: std_msgs::msg::Header::from_rmw_message(msg.header),
      state: msg.state.to_string(),
      has_command: msg.has_command,
      ackermann_valid: msg.ackermann_valid,
      direction: msg.direction.to_string(),
      speed_mps: msg.speed_mps,
      steering_direction: msg.steering_direction.to_string(),
      steering_angle_deg: msg.steering_angle_deg,
      yaw_direction: msg.yaw_direction.to_string(),
      yaw_rate_deg_s: msg.yaw_rate_deg_s,
      turn_radius_m: msg.turn_radius_m,
      linear_x_mps: msg.linear_x_mps,
      angular_z_radps: msg.angular_z_radps,
      summary: msg.summary.to_string(),
    }
  }
}


// Corresponds to nav2_dry_run_msgs__msg__StableGpsPath
/// A complete Nav2 global path converted to WGS84 GPS points.
/// This message is published only after the source /plan has remained
/// materially unchanged for the configured stability interval.

#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct StableGpsPath {

    // This member is not documented.
    #[allow(missing_docs)]
    pub header: std_msgs::msg::Header,

    /// Increments only when a materially different stable route is published.
    pub route_id: u32,

    /// Original Nav2 Path frame, normally "map".
    pub source_frame: std::string::String,

    /// Total 2D length of the source Nav2 path in metres.
    pub total_length_m: f64,

    /// WGS84 points in the same order as the original Nav2 path.
    pub points: Vec<sensor_msgs::msg::NavSatFix>,

}



impl Default for StableGpsPath {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::msg::rmw::StableGpsPath::default())
  }
}

impl rosidl_runtime_rs::Message for StableGpsPath {
  type RmwMsg = super::msg::rmw::StableGpsPath;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        header: std_msgs::msg::Header::into_rmw_message(std::borrow::Cow::Owned(msg.header)).into_owned(),
        route_id: msg.route_id,
        source_frame: msg.source_frame.as_str().into(),
        total_length_m: msg.total_length_m,
        points: msg.points
          .into_iter()
          .map(|elem| sensor_msgs::msg::NavSatFix::into_rmw_message(std::borrow::Cow::Owned(elem)).into_owned())
          .collect(),
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        header: std_msgs::msg::Header::into_rmw_message(std::borrow::Cow::Borrowed(&msg.header)).into_owned(),
      route_id: msg.route_id,
        source_frame: msg.source_frame.as_str().into(),
      total_length_m: msg.total_length_m,
        points: msg.points
          .iter()
          .map(|elem| sensor_msgs::msg::NavSatFix::into_rmw_message(std::borrow::Cow::Borrowed(elem)).into_owned())
          .collect(),
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      header: std_msgs::msg::Header::from_rmw_message(msg.header),
      route_id: msg.route_id,
      source_frame: msg.source_frame.to_string(),
      total_length_m: msg.total_length_m,
      points: msg.points
          .into_iter()
          .map(sensor_msgs::msg::NavSatFix::from_rmw_message)
          .collect(),
    }
  }
}


