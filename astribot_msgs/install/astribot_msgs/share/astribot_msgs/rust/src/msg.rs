#[cfg(feature = "serde")]
use serde::{Deserialize, Serialize};



// Corresponds to astribot_msgs__msg__AstribotControlCommand

// This struct is not documented.
#[allow(missing_docs)]

#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct AstribotControlCommand {

    // This member is not documented.
    #[allow(missing_docs)]
    pub name_list: Vec<std::string::String>,


    // This member is not documented.
    #[allow(missing_docs)]
    pub dofs_list: Vec<f32>,


    // This member is not documented.
    #[allow(missing_docs)]
    pub command_list: Vec<f32>,


    // This member is not documented.
    #[allow(missing_docs)]
    pub control_way: std::string::String,


    // This member is not documented.
    #[allow(missing_docs)]
    pub frame: std::string::String,


    // This member is not documented.
    #[allow(missing_docs)]
    pub use_wbc: bool,


    // This member is not documented.
    #[allow(missing_docs)]
    pub add_default_torso: bool,

}



impl Default for AstribotControlCommand {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::msg::rmw::AstribotControlCommand::default())
  }
}

impl rosidl_runtime_rs::Message for AstribotControlCommand {
  type RmwMsg = super::msg::rmw::AstribotControlCommand;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        name_list: msg.name_list
          .into_iter()
          .map(|elem| elem.as_str().into())
          .collect(),
        dofs_list: msg.dofs_list.as_slice().into(),
        command_list: msg.command_list.as_slice().into(),
        control_way: msg.control_way.as_str().into(),
        frame: msg.frame.as_str().into(),
        use_wbc: msg.use_wbc,
        add_default_torso: msg.add_default_torso,
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        name_list: msg.name_list
          .iter()
          .map(|elem| elem.as_str().into())
          .collect(),
        dofs_list: msg.dofs_list.as_slice().into(),
        command_list: msg.command_list.as_slice().into(),
        control_way: msg.control_way.as_str().into(),
        frame: msg.frame.as_str().into(),
      use_wbc: msg.use_wbc,
      add_default_torso: msg.add_default_torso,
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      name_list: msg.name_list
          .into_iter()
          .map(|elem| elem.to_string())
          .collect(),
      dofs_list: msg.dofs_list.into(),
      command_list: msg.command_list.into(),
      control_way: msg.control_way.to_string(),
      frame: msg.frame.to_string(),
      use_wbc: msg.use_wbc,
      add_default_torso: msg.add_default_torso,
    }
  }
}


// Corresponds to astribot_msgs__msg__AstribotHeader

// This struct is not documented.
#[allow(missing_docs)]

#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct AstribotHeader {

    // This member is not documented.
    #[allow(missing_docs)]
    pub seq: u64,


    // This member is not documented.
    #[allow(missing_docs)]
    pub time_meas: u64,


    // This member is not documented.
    #[allow(missing_docs)]
    pub time_pub: u64,

}



impl Default for AstribotHeader {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::msg::rmw::AstribotHeader::default())
  }
}

impl rosidl_runtime_rs::Message for AstribotHeader {
  type RmwMsg = super::msg::rmw::AstribotHeader;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        seq: msg.seq,
        time_meas: msg.time_meas,
        time_pub: msg.time_pub,
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
      seq: msg.seq,
      time_meas: msg.time_meas,
      time_pub: msg.time_pub,
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      seq: msg.seq,
      time_meas: msg.time_meas,
      time_pub: msg.time_pub,
    }
  }
}


// Corresponds to astribot_msgs__msg__AstribotHeartbeat

// This struct is not documented.
#[allow(missing_docs)]

#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct AstribotHeartbeat {

    // This member is not documented.
    #[allow(missing_docs)]
    pub header: super::msg::AstribotHeader,


    // This member is not documented.
    #[allow(missing_docs)]
    pub node_name: std_msgs::msg::String,

}



impl Default for AstribotHeartbeat {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::msg::rmw::AstribotHeartbeat::default())
  }
}

impl rosidl_runtime_rs::Message for AstribotHeartbeat {
  type RmwMsg = super::msg::rmw::AstribotHeartbeat;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        header: super::msg::AstribotHeader::into_rmw_message(std::borrow::Cow::Owned(msg.header)).into_owned(),
        node_name: std_msgs::msg::String::into_rmw_message(std::borrow::Cow::Owned(msg.node_name)).into_owned(),
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        header: super::msg::AstribotHeader::into_rmw_message(std::borrow::Cow::Borrowed(&msg.header)).into_owned(),
        node_name: std_msgs::msg::String::into_rmw_message(std::borrow::Cow::Borrowed(&msg.node_name)).into_owned(),
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      header: super::msg::AstribotHeader::from_rmw_message(msg.header),
      node_name: std_msgs::msg::String::from_rmw_message(msg.node_name),
    }
  }
}


// Corresponds to astribot_msgs__msg__AstribotSerializedProtoMsg

// This struct is not documented.
#[allow(missing_docs)]

#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct AstribotSerializedProtoMsg {

    // This member is not documented.
    #[allow(missing_docs)]
    pub data: Vec<u8>,

}



impl Default for AstribotSerializedProtoMsg {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::msg::rmw::AstribotSerializedProtoMsg::default())
  }
}

impl rosidl_runtime_rs::Message for AstribotSerializedProtoMsg {
  type RmwMsg = super::msg::rmw::AstribotSerializedProtoMsg;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        data: msg.data.as_slice().into(),
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        data: msg.data.as_slice().into(),
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      data: msg.data.into(),
    }
  }
}


// Corresponds to astribot_msgs__msg__BrakeCommand
/// 1: open brake
/// 0: close brake

#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct BrakeCommand {

    // This member is not documented.
    #[allow(missing_docs)]
    pub brake: i32,

}

impl BrakeCommand {

    // This constant is not documented.
    #[allow(missing_docs)]
    pub const OPEN_BREAK_CMD: i32 = 1;


    // This constant is not documented.
    #[allow(missing_docs)]
    pub const CLOSE_BREAK_CMD: i32 = 0;

}


impl Default for BrakeCommand {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::msg::rmw::BrakeCommand::default())
  }
}

impl rosidl_runtime_rs::Message for BrakeCommand {
  type RmwMsg = super::msg::rmw::BrakeCommand;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        brake: msg.brake,
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
      brake: msg.brake,
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      brake: msg.brake,
    }
  }
}


// Corresponds to astribot_msgs__msg__CustomPoint
/// Livox costom pointcloud format.

#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct CustomPoint {
    /// offset time relative to the base time
    pub offset_time: u32,

    /// X axis, unit:m
    pub x: f32,

    /// Y axis, unit:m
    pub y: f32,

    /// Z axis, unit:m
    pub z: f32,

    /// reflectivity, 0~255
    pub reflectivity: u8,

    /// livox tag
    pub tag: u8,

    /// laser number in lidar
    pub line: u8,

}



impl Default for CustomPoint {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::msg::rmw::CustomPoint::default())
  }
}

impl rosidl_runtime_rs::Message for CustomPoint {
  type RmwMsg = super::msg::rmw::CustomPoint;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        offset_time: msg.offset_time,
        x: msg.x,
        y: msg.y,
        z: msg.z,
        reflectivity: msg.reflectivity,
        tag: msg.tag,
        line: msg.line,
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
      offset_time: msg.offset_time,
      x: msg.x,
      y: msg.y,
      z: msg.z,
      reflectivity: msg.reflectivity,
      tag: msg.tag,
      line: msg.line,
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      offset_time: msg.offset_time,
      x: msg.x,
      y: msg.y,
      z: msg.z,
      reflectivity: msg.reflectivity,
      tag: msg.tag,
      line: msg.line,
    }
  }
}


// Corresponds to astribot_msgs__msg__DoubleArray

// This struct is not documented.
#[allow(missing_docs)]

#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct DoubleArray {

    // This member is not documented.
    #[allow(missing_docs)]
    pub header: std_msgs::msg::Header,


    // This member is not documented.
    #[allow(missing_docs)]
    pub data: Vec<f64>,

}



impl Default for DoubleArray {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::msg::rmw::DoubleArray::default())
  }
}

impl rosidl_runtime_rs::Message for DoubleArray {
  type RmwMsg = super::msg::rmw::DoubleArray;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        header: std_msgs::msg::Header::into_rmw_message(std::borrow::Cow::Owned(msg.header)).into_owned(),
        data: msg.data.as_slice().into(),
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        header: std_msgs::msg::Header::into_rmw_message(std::borrow::Cow::Borrowed(&msg.header)).into_owned(),
        data: msg.data.as_slice().into(),
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      header: std_msgs::msg::Header::from_rmw_message(msg.header),
      data: msg.data.into(),
    }
  }
}


// Corresponds to astribot_msgs__msg__EncoderCollectorState
/// Message representing the state of an encoder collector

#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct EncoderCollectorState {
    /// Position in radians
    pub position_rad: f32,

    /// Velocity in radians per second
    pub velocity_rps: f32,

    /// Acceleration in radians per second squared
    pub acceleration_rpss: f32,

    /// Receive sequence count
    pub rx_sequence_count: u8,

}



impl Default for EncoderCollectorState {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::msg::rmw::EncoderCollectorState::default())
  }
}

impl rosidl_runtime_rs::Message for EncoderCollectorState {
  type RmwMsg = super::msg::rmw::EncoderCollectorState;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        position_rad: msg.position_rad,
        velocity_rps: msg.velocity_rps,
        acceleration_rpss: msg.acceleration_rpss,
        rx_sequence_count: msg.rx_sequence_count,
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
      position_rad: msg.position_rad,
      velocity_rps: msg.velocity_rps,
      acceleration_rpss: msg.acceleration_rpss,
      rx_sequence_count: msg.rx_sequence_count,
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      position_rad: msg.position_rad,
      velocity_rps: msg.velocity_rps,
      acceleration_rpss: msg.acceleration_rpss,
      rx_sequence_count: msg.rx_sequence_count,
    }
  }
}


// Corresponds to astribot_msgs__msg__LaunchRequest
/// 启动/停止的目标类型

#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct LaunchRequest {

    // This member is not documented.
    #[allow(missing_docs)]
    pub launch_target: u8,


    // This member is not documented.
    #[allow(missing_docs)]
    pub launch_action: u8,

}

impl LaunchRequest {

    // This constant is not documented.
    #[allow(missing_docs)]
    pub const ENUM_UNKNOWN: u8 = 0;


    // This constant is not documented.
    #[allow(missing_docs)]
    pub const ENUM_ASTRIBOT_CAMERA: u8 = 1;


    // This constant is not documented.
    #[allow(missing_docs)]
    pub const ENUM_ASTRIBOT_JOY: u8 = 2;


    // This constant is not documented.
    #[allow(missing_docs)]
    pub const ENUM_ASTRIBOT_VR: u8 = 3;


    // This constant is not documented.
    #[allow(missing_docs)]
    pub const ENUM_ASTRIBOT_MIC: u8 = 4;


    // This constant is not documented.
    #[allow(missing_docs)]
    pub const ENUM_ASTRIBOT_LIDAR: u8 = 5;


    // This constant is not documented.
    #[allow(missing_docs)]
    pub const ENUM_ASTRIBOT_TELEOP: u8 = 6;


    // This constant is not documented.
    #[allow(missing_docs)]
    pub const ENUM_REMOTE_CONTROL_SEETHROUGH: u8 = 7;

    /// 启动或停止类型
    pub const ENUM_DEACTIVE: u8 = 1;


    // This constant is not documented.
    #[allow(missing_docs)]
    pub const ENUM_ACTIVE: u8 = 2;

}


impl Default for LaunchRequest {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::msg::rmw::LaunchRequest::default())
  }
}

impl rosidl_runtime_rs::Message for LaunchRequest {
  type RmwMsg = super::msg::rmw::LaunchRequest;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        launch_target: msg.launch_target,
        launch_action: msg.launch_action,
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
      launch_target: msg.launch_target,
      launch_action: msg.launch_action,
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      launch_target: msg.launch_target,
      launch_action: msg.launch_action,
    }
  }
}


// Corresponds to astribot_msgs__msg__LivoxCustomMsg
/// Livox publish pointcloud msg format.

#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct LivoxCustomMsg {
    /// ROS standard message header
    pub header: std_msgs::msg::Header,

    /// The time of first point
    pub timebase: u64,

    /// Total number of pointclouds
    pub point_num: u32,

    /// Lidar device id number
    pub lidar_id: u8,

    /// Reserved use
    pub rsvd: [u8; 3],

    /// Pointcloud data
    pub points: Vec<super::msg::CustomPoint>,

}



impl Default for LivoxCustomMsg {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::msg::rmw::LivoxCustomMsg::default())
  }
}

impl rosidl_runtime_rs::Message for LivoxCustomMsg {
  type RmwMsg = super::msg::rmw::LivoxCustomMsg;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        header: std_msgs::msg::Header::into_rmw_message(std::borrow::Cow::Owned(msg.header)).into_owned(),
        timebase: msg.timebase,
        point_num: msg.point_num,
        lidar_id: msg.lidar_id,
        rsvd: msg.rsvd,
        points: msg.points
          .into_iter()
          .map(|elem| super::msg::CustomPoint::into_rmw_message(std::borrow::Cow::Owned(elem)).into_owned())
          .collect(),
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        header: std_msgs::msg::Header::into_rmw_message(std::borrow::Cow::Borrowed(&msg.header)).into_owned(),
      timebase: msg.timebase,
      point_num: msg.point_num,
      lidar_id: msg.lidar_id,
        rsvd: msg.rsvd,
        points: msg.points
          .iter()
          .map(|elem| super::msg::CustomPoint::into_rmw_message(std::borrow::Cow::Borrowed(elem)).into_owned())
          .collect(),
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      header: std_msgs::msg::Header::from_rmw_message(msg.header),
      timebase: msg.timebase,
      point_num: msg.point_num,
      lidar_id: msg.lidar_id,
      rsvd: msg.rsvd,
      points: msg.points
          .into_iter()
          .map(super::msg::CustomPoint::from_rmw_message)
          .collect(),
    }
  }
}


// Corresponds to astribot_msgs__msg__MotorCommand

// This struct is not documented.
#[allow(missing_docs)]

#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct MotorCommand {
    /// Control parameters
    /// Proportional gain
    pub kp: [f64; 9],

    /// Derivative gain
    pub kd: [f64; 9],

    /// Position setpoint
    pub p: [f64; 9],

    /// Velocity setpoint
    pub v: [f64; 9],

    /// Feedforward torque
    pub t_ff: [f64; 9],

    /// Torque limit
    pub t_limit: [f64; 9],

    /// Brake release status
    pub break_relase: [i8; 9],

    /// Slave derivative gain
    pub kd_slave: [f64; 9],

    /// Velocity setpoint for slave motors
    pub vel_slave: [f64; 9],

    /// Motor IDs (variable length)
    /// List of motor IDs to control
    pub motor_id_list: Vec<i32>,

}

impl MotorCommand {
    /// Matches the existing constant
    pub const MAX_MOTOR_NUM: u8 = 9;

}


impl Default for MotorCommand {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::msg::rmw::MotorCommand::default())
  }
}

impl rosidl_runtime_rs::Message for MotorCommand {
  type RmwMsg = super::msg::rmw::MotorCommand;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        kp: msg.kp,
        kd: msg.kd,
        p: msg.p,
        v: msg.v,
        t_ff: msg.t_ff,
        t_limit: msg.t_limit,
        break_relase: msg.break_relase,
        kd_slave: msg.kd_slave,
        vel_slave: msg.vel_slave,
        motor_id_list: msg.motor_id_list.as_slice().into(),
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        kp: msg.kp,
        kd: msg.kd,
        p: msg.p,
        v: msg.v,
        t_ff: msg.t_ff,
        t_limit: msg.t_limit,
        break_relase: msg.break_relase,
        kd_slave: msg.kd_slave,
        vel_slave: msg.vel_slave,
        motor_id_list: msg.motor_id_list.as_slice().into(),
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      kp: msg.kp,
      kd: msg.kd,
      p: msg.p,
      v: msg.v,
      t_ff: msg.t_ff,
      t_limit: msg.t_limit,
      break_relase: msg.break_relase,
      kd_slave: msg.kd_slave,
      vel_slave: msg.vel_slave,
      motor_id_list: msg.motor_id_list.into(),
    }
  }
}


// Corresponds to astribot_msgs__msg__MotorState

// This struct is not documented.
#[allow(missing_docs)]

#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct MotorState {
    /// Position, velocity, and dynamics arrays
    /// Position
    pub p: [f64; 9],

    /// Velocity
    pub v: [f64; 9],

    /// Current
    pub c: [f64; 9],

    /// Voltage
    pub vol: [f64; 9],

    /// Acceleration
    pub acc: [f64; 9],

    /// CAN communication status
    pub can_count: [u8; 9],


    // This member is not documented.
    #[allow(missing_docs)]
    pub can_count_last: [u8; 9],

    /// For CanErrorStatus, you might need a separate message or define it here
    /// If using a simple approach for now:
    /// Error status for each motor
    pub can_error: [u8; 9],

    /// Joint sensor data
    /// Joint encoder status
    pub j_s: [bool; 9],

    /// Joint position (rad)
    pub j_p: [f64; 9],

    /// Joint velocity (rad/s)
    pub j_v: [f64; 9],

    /// Joint acceleration (rad/s^2)
    pub j_a: [f64; 9],

}

impl MotorState {
    /// Kept for documentation purposes
    pub const MAX_MOTOR_NUM: u8 = 9;

}


impl Default for MotorState {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::msg::rmw::MotorState::default())
  }
}

impl rosidl_runtime_rs::Message for MotorState {
  type RmwMsg = super::msg::rmw::MotorState;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        p: msg.p,
        v: msg.v,
        c: msg.c,
        vol: msg.vol,
        acc: msg.acc,
        can_count: msg.can_count,
        can_count_last: msg.can_count_last,
        can_error: msg.can_error,
        j_s: msg.j_s,
        j_p: msg.j_p,
        j_v: msg.j_v,
        j_a: msg.j_a,
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        p: msg.p,
        v: msg.v,
        c: msg.c,
        vol: msg.vol,
        acc: msg.acc,
        can_count: msg.can_count,
        can_count_last: msg.can_count_last,
        can_error: msg.can_error,
        j_s: msg.j_s,
        j_p: msg.j_p,
        j_v: msg.j_v,
        j_a: msg.j_a,
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      p: msg.p,
      v: msg.v,
      c: msg.c,
      vol: msg.vol,
      acc: msg.acc,
      can_count: msg.can_count,
      can_count_last: msg.can_count_last,
      can_error: msg.can_error,
      j_s: msg.j_s,
      j_p: msg.j_p,
      j_v: msg.j_v,
      j_a: msg.j_a,
    }
  }
}


// Corresponds to astribot_msgs__msg__RobotCartesianState

// This struct is not documented.
#[allow(missing_docs)]

#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct RobotCartesianState {

    // This member is not documented.
    #[allow(missing_docs)]
    pub header: std_msgs::msg::Header,


    // This member is not documented.
    #[allow(missing_docs)]
    pub pose: geometry_msgs::msg::Pose,


    // This member is not documented.
    #[allow(missing_docs)]
    pub twist: geometry_msgs::msg::Twist,


    // This member is not documented.
    #[allow(missing_docs)]
    pub wrench: geometry_msgs::msg::Wrench,

}



impl Default for RobotCartesianState {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::msg::rmw::RobotCartesianState::default())
  }
}

impl rosidl_runtime_rs::Message for RobotCartesianState {
  type RmwMsg = super::msg::rmw::RobotCartesianState;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        header: std_msgs::msg::Header::into_rmw_message(std::borrow::Cow::Owned(msg.header)).into_owned(),
        pose: geometry_msgs::msg::Pose::into_rmw_message(std::borrow::Cow::Owned(msg.pose)).into_owned(),
        twist: geometry_msgs::msg::Twist::into_rmw_message(std::borrow::Cow::Owned(msg.twist)).into_owned(),
        wrench: geometry_msgs::msg::Wrench::into_rmw_message(std::borrow::Cow::Owned(msg.wrench)).into_owned(),
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        header: std_msgs::msg::Header::into_rmw_message(std::borrow::Cow::Borrowed(&msg.header)).into_owned(),
        pose: geometry_msgs::msg::Pose::into_rmw_message(std::borrow::Cow::Borrowed(&msg.pose)).into_owned(),
        twist: geometry_msgs::msg::Twist::into_rmw_message(std::borrow::Cow::Borrowed(&msg.twist)).into_owned(),
        wrench: geometry_msgs::msg::Wrench::into_rmw_message(std::borrow::Cow::Borrowed(&msg.wrench)).into_owned(),
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      header: std_msgs::msg::Header::from_rmw_message(msg.header),
      pose: geometry_msgs::msg::Pose::from_rmw_message(msg.pose),
      twist: geometry_msgs::msg::Twist::from_rmw_message(msg.twist),
      wrench: geometry_msgs::msg::Wrench::from_rmw_message(msg.wrench),
    }
  }
}


// Corresponds to astribot_msgs__msg__RobotCartesianStates

// This struct is not documented.
#[allow(missing_docs)]

#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct RobotCartesianStates {

    // This member is not documented.
    #[allow(missing_docs)]
    pub header: std_msgs::msg::Header,


    // This member is not documented.
    #[allow(missing_docs)]
    pub names: Vec<std::string::String>,


    // This member is not documented.
    #[allow(missing_docs)]
    pub states: Vec<super::msg::RobotCartesianState>,

}



impl Default for RobotCartesianStates {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::msg::rmw::RobotCartesianStates::default())
  }
}

impl rosidl_runtime_rs::Message for RobotCartesianStates {
  type RmwMsg = super::msg::rmw::RobotCartesianStates;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        header: std_msgs::msg::Header::into_rmw_message(std::borrow::Cow::Owned(msg.header)).into_owned(),
        names: msg.names
          .into_iter()
          .map(|elem| elem.as_str().into())
          .collect(),
        states: msg.states
          .into_iter()
          .map(|elem| super::msg::RobotCartesianState::into_rmw_message(std::borrow::Cow::Owned(elem)).into_owned())
          .collect(),
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        header: std_msgs::msg::Header::into_rmw_message(std::borrow::Cow::Borrowed(&msg.header)).into_owned(),
        names: msg.names
          .iter()
          .map(|elem| elem.as_str().into())
          .collect(),
        states: msg.states
          .iter()
          .map(|elem| super::msg::RobotCartesianState::into_rmw_message(std::borrow::Cow::Borrowed(elem)).into_owned())
          .collect(),
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      header: std_msgs::msg::Header::from_rmw_message(msg.header),
      names: msg.names
          .into_iter()
          .map(|elem| elem.to_string())
          .collect(),
      states: msg.states
          .into_iter()
          .map(super::msg::RobotCartesianState::from_rmw_message)
          .collect(),
    }
  }
}


// Corresponds to astribot_msgs__msg__RobotJointController

// This struct is not documented.
#[allow(missing_docs)]

#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct RobotJointController {

    // This member is not documented.
    #[allow(missing_docs)]
    pub header: std_msgs::msg::Header,


    // This member is not documented.
    #[allow(missing_docs)]
    pub mode: i8,


    // This member is not documented.
    #[allow(missing_docs)]
    pub name: Vec<std::string::String>,


    // This member is not documented.
    #[allow(missing_docs)]
    pub command: Vec<f64>,

}



impl Default for RobotJointController {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::msg::rmw::RobotJointController::default())
  }
}

impl rosidl_runtime_rs::Message for RobotJointController {
  type RmwMsg = super::msg::rmw::RobotJointController;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        header: std_msgs::msg::Header::into_rmw_message(std::borrow::Cow::Owned(msg.header)).into_owned(),
        mode: msg.mode,
        name: msg.name
          .into_iter()
          .map(|elem| elem.as_str().into())
          .collect(),
        command: msg.command.as_slice().into(),
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        header: std_msgs::msg::Header::into_rmw_message(std::borrow::Cow::Borrowed(&msg.header)).into_owned(),
      mode: msg.mode,
        name: msg.name
          .iter()
          .map(|elem| elem.as_str().into())
          .collect(),
        command: msg.command.as_slice().into(),
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      header: std_msgs::msg::Header::from_rmw_message(msg.header),
      mode: msg.mode,
      name: msg.name
          .into_iter()
          .map(|elem| elem.to_string())
          .collect(),
      command: msg.command.into(),
    }
  }
}


// Corresponds to astribot_msgs__msg__RobotJointState

// This struct is not documented.
#[allow(missing_docs)]

#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct RobotJointState {

    // This member is not documented.
    #[allow(missing_docs)]
    pub header: std_msgs::msg::Header,


    // This member is not documented.
    #[allow(missing_docs)]
    pub mode: i8,


    // This member is not documented.
    #[allow(missing_docs)]
    pub name: Vec<std::string::String>,


    // This member is not documented.
    #[allow(missing_docs)]
    pub position: Vec<f64>,


    // This member is not documented.
    #[allow(missing_docs)]
    pub velocity: Vec<f64>,


    // This member is not documented.
    #[allow(missing_docs)]
    pub acceleration: Vec<f64>,


    // This member is not documented.
    #[allow(missing_docs)]
    pub torque: Vec<f64>,

}



impl Default for RobotJointState {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::msg::rmw::RobotJointState::default())
  }
}

impl rosidl_runtime_rs::Message for RobotJointState {
  type RmwMsg = super::msg::rmw::RobotJointState;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        header: std_msgs::msg::Header::into_rmw_message(std::borrow::Cow::Owned(msg.header)).into_owned(),
        mode: msg.mode,
        name: msg.name
          .into_iter()
          .map(|elem| elem.as_str().into())
          .collect(),
        position: msg.position.as_slice().into(),
        velocity: msg.velocity.as_slice().into(),
        acceleration: msg.acceleration.as_slice().into(),
        torque: msg.torque.as_slice().into(),
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        header: std_msgs::msg::Header::into_rmw_message(std::borrow::Cow::Borrowed(&msg.header)).into_owned(),
      mode: msg.mode,
        name: msg.name
          .iter()
          .map(|elem| elem.as_str().into())
          .collect(),
        position: msg.position.as_slice().into(),
        velocity: msg.velocity.as_slice().into(),
        acceleration: msg.acceleration.as_slice().into(),
        torque: msg.torque.as_slice().into(),
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      header: std_msgs::msg::Header::from_rmw_message(msg.header),
      mode: msg.mode,
      name: msg.name
          .into_iter()
          .map(|elem| elem.to_string())
          .collect(),
      position: msg.position.into(),
      velocity: msg.velocity.into(),
      acceleration: msg.acceleration.into(),
      torque: msg.torque.into(),
    }
  }
}


// Corresponds to astribot_msgs__msg__RobotVisualStates

// This struct is not documented.
#[allow(missing_docs)]

#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct RobotVisualStates {

    // This member is not documented.
    #[allow(missing_docs)]
    pub header: std_msgs::msg::Header,


    // This member is not documented.
    #[allow(missing_docs)]
    pub id: Vec<std::string::String>,


    // This member is not documented.
    #[allow(missing_docs)]
    pub pose: Vec<geometry_msgs::msg::Pose>,


    // This member is not documented.
    #[allow(missing_docs)]
    pub twist: Vec<geometry_msgs::msg::Twist>,

}



impl Default for RobotVisualStates {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::msg::rmw::RobotVisualStates::default())
  }
}

impl rosidl_runtime_rs::Message for RobotVisualStates {
  type RmwMsg = super::msg::rmw::RobotVisualStates;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        header: std_msgs::msg::Header::into_rmw_message(std::borrow::Cow::Owned(msg.header)).into_owned(),
        id: msg.id
          .into_iter()
          .map(|elem| elem.as_str().into())
          .collect(),
        pose: msg.pose
          .into_iter()
          .map(|elem| geometry_msgs::msg::Pose::into_rmw_message(std::borrow::Cow::Owned(elem)).into_owned())
          .collect(),
        twist: msg.twist
          .into_iter()
          .map(|elem| geometry_msgs::msg::Twist::into_rmw_message(std::borrow::Cow::Owned(elem)).into_owned())
          .collect(),
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        header: std_msgs::msg::Header::into_rmw_message(std::borrow::Cow::Borrowed(&msg.header)).into_owned(),
        id: msg.id
          .iter()
          .map(|elem| elem.as_str().into())
          .collect(),
        pose: msg.pose
          .iter()
          .map(|elem| geometry_msgs::msg::Pose::into_rmw_message(std::borrow::Cow::Borrowed(elem)).into_owned())
          .collect(),
        twist: msg.twist
          .iter()
          .map(|elem| geometry_msgs::msg::Twist::into_rmw_message(std::borrow::Cow::Borrowed(elem)).into_owned())
          .collect(),
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      header: std_msgs::msg::Header::from_rmw_message(msg.header),
      id: msg.id
          .into_iter()
          .map(|elem| elem.to_string())
          .collect(),
      pose: msg.pose
          .into_iter()
          .map(geometry_msgs::msg::Pose::from_rmw_message)
          .collect(),
      twist: msg.twist
          .into_iter()
          .map(geometry_msgs::msg::Twist::from_rmw_message)
          .collect(),
    }
  }
}


// Corresponds to astribot_msgs__msg__SlaveMotorCommand

// This struct is not documented.
#[allow(missing_docs)]

#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct SlaveMotorCommand {

    // This member is not documented.
    #[allow(missing_docs)]
    pub header: super::msg::AstribotHeader,


    // This member is not documented.
    #[allow(missing_docs)]
    pub slave_motor_command: [super::msg::MotorCommand; 3],

}

impl SlaveMotorCommand {

    // This constant is not documented.
    #[allow(missing_docs)]
    pub const MAX_SLAVE_MOTOR: u8 = 3;

}


impl Default for SlaveMotorCommand {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::msg::rmw::SlaveMotorCommand::default())
  }
}

impl rosidl_runtime_rs::Message for SlaveMotorCommand {
  type RmwMsg = super::msg::rmw::SlaveMotorCommand;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        header: super::msg::AstribotHeader::into_rmw_message(std::borrow::Cow::Owned(msg.header)).into_owned(),
        slave_motor_command: msg.slave_motor_command
          .map(|elem| super::msg::MotorCommand::into_rmw_message(std::borrow::Cow::Owned(elem)).into_owned()),
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        header: super::msg::AstribotHeader::into_rmw_message(std::borrow::Cow::Borrowed(&msg.header)).into_owned(),
        slave_motor_command: msg.slave_motor_command
          .iter()
          .map(|elem| super::msg::MotorCommand::into_rmw_message(std::borrow::Cow::Borrowed(elem)).into_owned())
          .collect::<Vec<_>>()
          .try_into()
          .unwrap(),
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      header: super::msg::AstribotHeader::from_rmw_message(msg.header),
      slave_motor_command: msg.slave_motor_command
        .map(super::msg::MotorCommand::from_rmw_message),
    }
  }
}


// Corresponds to astribot_msgs__msg__SlaveMotorState

// This struct is not documented.
#[allow(missing_docs)]

#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct SlaveMotorState {

    // This member is not documented.
    #[allow(missing_docs)]
    pub header: super::msg::AstribotHeader,


    // This member is not documented.
    #[allow(missing_docs)]
    pub slave_motor_state: [super::msg::MotorState; 3],

}

impl SlaveMotorState {
    /// Kept for documentation purposes
    pub const MAX_SLAVE_MOTOR: u8 = 3;

}


impl Default for SlaveMotorState {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::msg::rmw::SlaveMotorState::default())
  }
}

impl rosidl_runtime_rs::Message for SlaveMotorState {
  type RmwMsg = super::msg::rmw::SlaveMotorState;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        header: super::msg::AstribotHeader::into_rmw_message(std::borrow::Cow::Owned(msg.header)).into_owned(),
        slave_motor_state: msg.slave_motor_state
          .map(|elem| super::msg::MotorState::into_rmw_message(std::borrow::Cow::Owned(elem)).into_owned()),
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        header: super::msg::AstribotHeader::into_rmw_message(std::borrow::Cow::Borrowed(&msg.header)).into_owned(),
        slave_motor_state: msg.slave_motor_state
          .iter()
          .map(|elem| super::msg::MotorState::into_rmw_message(std::borrow::Cow::Borrowed(elem)).into_owned())
          .collect::<Vec<_>>()
          .try_into()
          .unwrap(),
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      header: super::msg::AstribotHeader::from_rmw_message(msg.header),
      slave_motor_state: msg.slave_motor_state
        .map(super::msg::MotorState::from_rmw_message),
    }
  }
}


// Corresponds to astribot_msgs__msg__StorageReponse

// This struct is not documented.
#[allow(missing_docs)]

#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct StorageReponse {

    // This member is not documented.
    #[allow(missing_docs)]
    pub is_success: bool,


    // This member is not documented.
    #[allow(missing_docs)]
    pub response: std::string::String,

}



impl Default for StorageReponse {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::msg::rmw::StorageReponse::default())
  }
}

impl rosidl_runtime_rs::Message for StorageReponse {
  type RmwMsg = super::msg::rmw::StorageReponse;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        is_success: msg.is_success,
        response: msg.response.as_str().into(),
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
      is_success: msg.is_success,
        response: msg.response.as_str().into(),
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      is_success: msg.is_success,
      response: msg.response.to_string(),
    }
  }
}


// Corresponds to astribot_msgs__msg__StorageRequest

// This struct is not documented.
#[allow(missing_docs)]

#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct StorageRequest {

    // This member is not documented.
    #[allow(missing_docs)]
    pub uuid: std::string::String,


    // This member is not documented.
    #[allow(missing_docs)]
    pub storage_type: u8,


    // This member is not documented.
    #[allow(missing_docs)]
    pub tag_content: std::string::String,


    // This member is not documented.
    #[allow(missing_docs)]
    pub topic_list: std::string::String,

}

impl StorageRequest {

    // This constant is not documented.
    #[allow(missing_docs)]
    pub const TYPE_RECORD_MODE: u8 = 0;


    // This constant is not documented.
    #[allow(missing_docs)]
    pub const TYPE_START_RECORD: u8 = 1;


    // This constant is not documented.
    #[allow(missing_docs)]
    pub const TYPE_STOP_RECORD: u8 = 2;


    // This constant is not documented.
    #[allow(missing_docs)]
    pub const TYPE_SNAPSHOT_MODE: u8 = 3;


    // This constant is not documented.
    #[allow(missing_docs)]
    pub const TYPE_TRIGGER_SNAPSHOT: u8 = 4;


    // This constant is not documented.
    #[allow(missing_docs)]
    pub const TYPE_INACTIVE_MODE: u8 = 5;


    // This constant is not documented.
    #[allow(missing_docs)]
    pub const TYPE_SAVE_DATA: u8 = 6;


    // This constant is not documented.
    #[allow(missing_docs)]
    pub const TYPE_DELETE_DATA: u8 = 7;

}


impl Default for StorageRequest {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::msg::rmw::StorageRequest::default())
  }
}

impl rosidl_runtime_rs::Message for StorageRequest {
  type RmwMsg = super::msg::rmw::StorageRequest;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        uuid: msg.uuid.as_str().into(),
        storage_type: msg.storage_type,
        tag_content: msg.tag_content.as_str().into(),
        topic_list: msg.topic_list.as_str().into(),
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        uuid: msg.uuid.as_str().into(),
      storage_type: msg.storage_type,
        tag_content: msg.tag_content.as_str().into(),
        topic_list: msg.topic_list.as_str().into(),
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      uuid: msg.uuid.to_string(),
      storage_type: msg.storage_type,
      tag_content: msg.tag_content.to_string(),
      topic_list: msg.topic_list.to_string(),
    }
  }
}


// Corresponds to astribot_msgs__msg__WholeBodyCtrlCmd
/// Request

#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct WholeBodyCtrlCmd {

    // This member is not documented.
    #[allow(missing_docs)]
    pub header: super::msg::AstribotHeader,

    /// Twist for left and right arms (linear and angular velocity)
    pub left_arm_twist: geometry_msgs::msg::Twist,


    // This member is not documented.
    #[allow(missing_docs)]
    pub right_arm_twist: geometry_msgs::msg::Twist,


    // This member is not documented.
    #[allow(missing_docs)]
    pub torso_twist: geometry_msgs::msg::Twist,

    /// [x,y,z,qx,qy,qz,qw] desired poses in world frame for cartesian commands
    pub pose_world_to_torso_desired: Vec<f64>,


    // This member is not documented.
    #[allow(missing_docs)]
    pub pose_world_to_left_arm_desired: Vec<f64>,


    // This member is not documented.
    #[allow(missing_docs)]
    pub pose_world_to_right_arm_desired: Vec<f64>,


    // This member is not documented.
    #[allow(missing_docs)]
    pub pose_world_to_chassis_current: Vec<f64>,


    // This member is not documented.
    #[allow(missing_docs)]
    pub torso_open_loop: bool,


    // This member is not documented.
    #[allow(missing_docs)]
    pub enable_collision_avoidance: bool,

    /// # !!!It will not work!!! Reset WBC first loop flag if true
    /// bool first_flag
    /// Current smooth time (0.0 to smooth_duration)
    pub smooth_t: f64,

    /// Total duration for smooth transition (default: 1.0)
    pub smooth_duration: f64,

}



impl Default for WholeBodyCtrlCmd {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::msg::rmw::WholeBodyCtrlCmd::default())
  }
}

impl rosidl_runtime_rs::Message for WholeBodyCtrlCmd {
  type RmwMsg = super::msg::rmw::WholeBodyCtrlCmd;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        header: super::msg::AstribotHeader::into_rmw_message(std::borrow::Cow::Owned(msg.header)).into_owned(),
        left_arm_twist: geometry_msgs::msg::Twist::into_rmw_message(std::borrow::Cow::Owned(msg.left_arm_twist)).into_owned(),
        right_arm_twist: geometry_msgs::msg::Twist::into_rmw_message(std::borrow::Cow::Owned(msg.right_arm_twist)).into_owned(),
        torso_twist: geometry_msgs::msg::Twist::into_rmw_message(std::borrow::Cow::Owned(msg.torso_twist)).into_owned(),
        pose_world_to_torso_desired: msg.pose_world_to_torso_desired.as_slice().into(),
        pose_world_to_left_arm_desired: msg.pose_world_to_left_arm_desired.as_slice().into(),
        pose_world_to_right_arm_desired: msg.pose_world_to_right_arm_desired.as_slice().into(),
        pose_world_to_chassis_current: msg.pose_world_to_chassis_current.as_slice().into(),
        torso_open_loop: msg.torso_open_loop,
        enable_collision_avoidance: msg.enable_collision_avoidance,
        smooth_t: msg.smooth_t,
        smooth_duration: msg.smooth_duration,
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        header: super::msg::AstribotHeader::into_rmw_message(std::borrow::Cow::Borrowed(&msg.header)).into_owned(),
        left_arm_twist: geometry_msgs::msg::Twist::into_rmw_message(std::borrow::Cow::Borrowed(&msg.left_arm_twist)).into_owned(),
        right_arm_twist: geometry_msgs::msg::Twist::into_rmw_message(std::borrow::Cow::Borrowed(&msg.right_arm_twist)).into_owned(),
        torso_twist: geometry_msgs::msg::Twist::into_rmw_message(std::borrow::Cow::Borrowed(&msg.torso_twist)).into_owned(),
        pose_world_to_torso_desired: msg.pose_world_to_torso_desired.as_slice().into(),
        pose_world_to_left_arm_desired: msg.pose_world_to_left_arm_desired.as_slice().into(),
        pose_world_to_right_arm_desired: msg.pose_world_to_right_arm_desired.as_slice().into(),
        pose_world_to_chassis_current: msg.pose_world_to_chassis_current.as_slice().into(),
      torso_open_loop: msg.torso_open_loop,
      enable_collision_avoidance: msg.enable_collision_avoidance,
      smooth_t: msg.smooth_t,
      smooth_duration: msg.smooth_duration,
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      header: super::msg::AstribotHeader::from_rmw_message(msg.header),
      left_arm_twist: geometry_msgs::msg::Twist::from_rmw_message(msg.left_arm_twist),
      right_arm_twist: geometry_msgs::msg::Twist::from_rmw_message(msg.right_arm_twist),
      torso_twist: geometry_msgs::msg::Twist::from_rmw_message(msg.torso_twist),
      pose_world_to_torso_desired: msg.pose_world_to_torso_desired.into(),
      pose_world_to_left_arm_desired: msg.pose_world_to_left_arm_desired.into(),
      pose_world_to_right_arm_desired: msg.pose_world_to_right_arm_desired.into(),
      pose_world_to_chassis_current: msg.pose_world_to_chassis_current.into(),
      torso_open_loop: msg.torso_open_loop,
      enable_collision_avoidance: msg.enable_collision_avoidance,
      smooth_t: msg.smooth_t,
      smooth_duration: msg.smooth_duration,
    }
  }
}


