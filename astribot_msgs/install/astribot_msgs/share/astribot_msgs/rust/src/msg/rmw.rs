#[cfg(feature = "serde")]
use serde::{Deserialize, Serialize};


#[link(name = "astribot_msgs__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__astribot_msgs__msg__AstribotControlCommand() -> *const std::ffi::c_void;
}

#[link(name = "astribot_msgs__rosidl_generator_c")]
extern "C" {
    fn astribot_msgs__msg__AstribotControlCommand__init(msg: *mut AstribotControlCommand) -> bool;
    fn astribot_msgs__msg__AstribotControlCommand__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<AstribotControlCommand>, size: usize) -> bool;
    fn astribot_msgs__msg__AstribotControlCommand__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<AstribotControlCommand>);
    fn astribot_msgs__msg__AstribotControlCommand__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<AstribotControlCommand>, out_seq: *mut rosidl_runtime_rs::Sequence<AstribotControlCommand>) -> bool;
}

// Corresponds to astribot_msgs__msg__AstribotControlCommand
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct AstribotControlCommand {

    // This member is not documented.
    #[allow(missing_docs)]
    pub name_list: rosidl_runtime_rs::Sequence<rosidl_runtime_rs::String>,


    // This member is not documented.
    #[allow(missing_docs)]
    pub dofs_list: rosidl_runtime_rs::Sequence<f32>,


    // This member is not documented.
    #[allow(missing_docs)]
    pub command_list: rosidl_runtime_rs::Sequence<f32>,


    // This member is not documented.
    #[allow(missing_docs)]
    pub control_way: rosidl_runtime_rs::String,


    // This member is not documented.
    #[allow(missing_docs)]
    pub frame: rosidl_runtime_rs::String,


    // This member is not documented.
    #[allow(missing_docs)]
    pub use_wbc: bool,


    // This member is not documented.
    #[allow(missing_docs)]
    pub add_default_torso: bool,

}



impl Default for AstribotControlCommand {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !astribot_msgs__msg__AstribotControlCommand__init(&mut msg as *mut _) {
        panic!("Call to astribot_msgs__msg__AstribotControlCommand__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for AstribotControlCommand {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { astribot_msgs__msg__AstribotControlCommand__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { astribot_msgs__msg__AstribotControlCommand__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { astribot_msgs__msg__AstribotControlCommand__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for AstribotControlCommand {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for AstribotControlCommand where Self: Sized {
  const TYPE_NAME: &'static str = "astribot_msgs/msg/AstribotControlCommand";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__astribot_msgs__msg__AstribotControlCommand() }
  }
}


#[link(name = "astribot_msgs__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__astribot_msgs__msg__AstribotHeader() -> *const std::ffi::c_void;
}

#[link(name = "astribot_msgs__rosidl_generator_c")]
extern "C" {
    fn astribot_msgs__msg__AstribotHeader__init(msg: *mut AstribotHeader) -> bool;
    fn astribot_msgs__msg__AstribotHeader__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<AstribotHeader>, size: usize) -> bool;
    fn astribot_msgs__msg__AstribotHeader__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<AstribotHeader>);
    fn astribot_msgs__msg__AstribotHeader__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<AstribotHeader>, out_seq: *mut rosidl_runtime_rs::Sequence<AstribotHeader>) -> bool;
}

// Corresponds to astribot_msgs__msg__AstribotHeader
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[repr(C)]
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
    unsafe {
      let mut msg = std::mem::zeroed();
      if !astribot_msgs__msg__AstribotHeader__init(&mut msg as *mut _) {
        panic!("Call to astribot_msgs__msg__AstribotHeader__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for AstribotHeader {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { astribot_msgs__msg__AstribotHeader__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { astribot_msgs__msg__AstribotHeader__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { astribot_msgs__msg__AstribotHeader__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for AstribotHeader {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for AstribotHeader where Self: Sized {
  const TYPE_NAME: &'static str = "astribot_msgs/msg/AstribotHeader";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__astribot_msgs__msg__AstribotHeader() }
  }
}


#[link(name = "astribot_msgs__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__astribot_msgs__msg__AstribotHeartbeat() -> *const std::ffi::c_void;
}

#[link(name = "astribot_msgs__rosidl_generator_c")]
extern "C" {
    fn astribot_msgs__msg__AstribotHeartbeat__init(msg: *mut AstribotHeartbeat) -> bool;
    fn astribot_msgs__msg__AstribotHeartbeat__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<AstribotHeartbeat>, size: usize) -> bool;
    fn astribot_msgs__msg__AstribotHeartbeat__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<AstribotHeartbeat>);
    fn astribot_msgs__msg__AstribotHeartbeat__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<AstribotHeartbeat>, out_seq: *mut rosidl_runtime_rs::Sequence<AstribotHeartbeat>) -> bool;
}

// Corresponds to astribot_msgs__msg__AstribotHeartbeat
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct AstribotHeartbeat {

    // This member is not documented.
    #[allow(missing_docs)]
    pub header: super::super::msg::rmw::AstribotHeader,


    // This member is not documented.
    #[allow(missing_docs)]
    pub node_name: std_msgs::msg::rmw::String,

}



impl Default for AstribotHeartbeat {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !astribot_msgs__msg__AstribotHeartbeat__init(&mut msg as *mut _) {
        panic!("Call to astribot_msgs__msg__AstribotHeartbeat__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for AstribotHeartbeat {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { astribot_msgs__msg__AstribotHeartbeat__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { astribot_msgs__msg__AstribotHeartbeat__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { astribot_msgs__msg__AstribotHeartbeat__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for AstribotHeartbeat {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for AstribotHeartbeat where Self: Sized {
  const TYPE_NAME: &'static str = "astribot_msgs/msg/AstribotHeartbeat";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__astribot_msgs__msg__AstribotHeartbeat() }
  }
}


#[link(name = "astribot_msgs__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__astribot_msgs__msg__AstribotSerializedProtoMsg() -> *const std::ffi::c_void;
}

#[link(name = "astribot_msgs__rosidl_generator_c")]
extern "C" {
    fn astribot_msgs__msg__AstribotSerializedProtoMsg__init(msg: *mut AstribotSerializedProtoMsg) -> bool;
    fn astribot_msgs__msg__AstribotSerializedProtoMsg__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<AstribotSerializedProtoMsg>, size: usize) -> bool;
    fn astribot_msgs__msg__AstribotSerializedProtoMsg__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<AstribotSerializedProtoMsg>);
    fn astribot_msgs__msg__AstribotSerializedProtoMsg__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<AstribotSerializedProtoMsg>, out_seq: *mut rosidl_runtime_rs::Sequence<AstribotSerializedProtoMsg>) -> bool;
}

// Corresponds to astribot_msgs__msg__AstribotSerializedProtoMsg
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct AstribotSerializedProtoMsg {

    // This member is not documented.
    #[allow(missing_docs)]
    pub data: rosidl_runtime_rs::Sequence<u8>,

}



impl Default for AstribotSerializedProtoMsg {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !astribot_msgs__msg__AstribotSerializedProtoMsg__init(&mut msg as *mut _) {
        panic!("Call to astribot_msgs__msg__AstribotSerializedProtoMsg__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for AstribotSerializedProtoMsg {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { astribot_msgs__msg__AstribotSerializedProtoMsg__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { astribot_msgs__msg__AstribotSerializedProtoMsg__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { astribot_msgs__msg__AstribotSerializedProtoMsg__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for AstribotSerializedProtoMsg {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for AstribotSerializedProtoMsg where Self: Sized {
  const TYPE_NAME: &'static str = "astribot_msgs/msg/AstribotSerializedProtoMsg";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__astribot_msgs__msg__AstribotSerializedProtoMsg() }
  }
}


#[link(name = "astribot_msgs__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__astribot_msgs__msg__BrakeCommand() -> *const std::ffi::c_void;
}

#[link(name = "astribot_msgs__rosidl_generator_c")]
extern "C" {
    fn astribot_msgs__msg__BrakeCommand__init(msg: *mut BrakeCommand) -> bool;
    fn astribot_msgs__msg__BrakeCommand__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<BrakeCommand>, size: usize) -> bool;
    fn astribot_msgs__msg__BrakeCommand__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<BrakeCommand>);
    fn astribot_msgs__msg__BrakeCommand__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<BrakeCommand>, out_seq: *mut rosidl_runtime_rs::Sequence<BrakeCommand>) -> bool;
}

// Corresponds to astribot_msgs__msg__BrakeCommand
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]

/// 1: open brake
/// 0: close brake

#[repr(C)]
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
    unsafe {
      let mut msg = std::mem::zeroed();
      if !astribot_msgs__msg__BrakeCommand__init(&mut msg as *mut _) {
        panic!("Call to astribot_msgs__msg__BrakeCommand__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for BrakeCommand {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { astribot_msgs__msg__BrakeCommand__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { astribot_msgs__msg__BrakeCommand__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { astribot_msgs__msg__BrakeCommand__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for BrakeCommand {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for BrakeCommand where Self: Sized {
  const TYPE_NAME: &'static str = "astribot_msgs/msg/BrakeCommand";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__astribot_msgs__msg__BrakeCommand() }
  }
}


#[link(name = "astribot_msgs__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__astribot_msgs__msg__CustomPoint() -> *const std::ffi::c_void;
}

#[link(name = "astribot_msgs__rosidl_generator_c")]
extern "C" {
    fn astribot_msgs__msg__CustomPoint__init(msg: *mut CustomPoint) -> bool;
    fn astribot_msgs__msg__CustomPoint__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<CustomPoint>, size: usize) -> bool;
    fn astribot_msgs__msg__CustomPoint__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<CustomPoint>);
    fn astribot_msgs__msg__CustomPoint__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<CustomPoint>, out_seq: *mut rosidl_runtime_rs::Sequence<CustomPoint>) -> bool;
}

// Corresponds to astribot_msgs__msg__CustomPoint
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]

/// Livox costom pointcloud format.

#[repr(C)]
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
    unsafe {
      let mut msg = std::mem::zeroed();
      if !astribot_msgs__msg__CustomPoint__init(&mut msg as *mut _) {
        panic!("Call to astribot_msgs__msg__CustomPoint__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for CustomPoint {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { astribot_msgs__msg__CustomPoint__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { astribot_msgs__msg__CustomPoint__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { astribot_msgs__msg__CustomPoint__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for CustomPoint {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for CustomPoint where Self: Sized {
  const TYPE_NAME: &'static str = "astribot_msgs/msg/CustomPoint";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__astribot_msgs__msg__CustomPoint() }
  }
}


#[link(name = "astribot_msgs__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__astribot_msgs__msg__DoubleArray() -> *const std::ffi::c_void;
}

#[link(name = "astribot_msgs__rosidl_generator_c")]
extern "C" {
    fn astribot_msgs__msg__DoubleArray__init(msg: *mut DoubleArray) -> bool;
    fn astribot_msgs__msg__DoubleArray__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<DoubleArray>, size: usize) -> bool;
    fn astribot_msgs__msg__DoubleArray__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<DoubleArray>);
    fn astribot_msgs__msg__DoubleArray__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<DoubleArray>, out_seq: *mut rosidl_runtime_rs::Sequence<DoubleArray>) -> bool;
}

// Corresponds to astribot_msgs__msg__DoubleArray
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct DoubleArray {

    // This member is not documented.
    #[allow(missing_docs)]
    pub header: std_msgs::msg::rmw::Header,


    // This member is not documented.
    #[allow(missing_docs)]
    pub data: rosidl_runtime_rs::Sequence<f64>,

}



impl Default for DoubleArray {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !astribot_msgs__msg__DoubleArray__init(&mut msg as *mut _) {
        panic!("Call to astribot_msgs__msg__DoubleArray__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for DoubleArray {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { astribot_msgs__msg__DoubleArray__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { astribot_msgs__msg__DoubleArray__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { astribot_msgs__msg__DoubleArray__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for DoubleArray {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for DoubleArray where Self: Sized {
  const TYPE_NAME: &'static str = "astribot_msgs/msg/DoubleArray";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__astribot_msgs__msg__DoubleArray() }
  }
}


#[link(name = "astribot_msgs__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__astribot_msgs__msg__EncoderCollectorState() -> *const std::ffi::c_void;
}

#[link(name = "astribot_msgs__rosidl_generator_c")]
extern "C" {
    fn astribot_msgs__msg__EncoderCollectorState__init(msg: *mut EncoderCollectorState) -> bool;
    fn astribot_msgs__msg__EncoderCollectorState__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<EncoderCollectorState>, size: usize) -> bool;
    fn astribot_msgs__msg__EncoderCollectorState__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<EncoderCollectorState>);
    fn astribot_msgs__msg__EncoderCollectorState__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<EncoderCollectorState>, out_seq: *mut rosidl_runtime_rs::Sequence<EncoderCollectorState>) -> bool;
}

// Corresponds to astribot_msgs__msg__EncoderCollectorState
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]

/// Message representing the state of an encoder collector

#[repr(C)]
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
    unsafe {
      let mut msg = std::mem::zeroed();
      if !astribot_msgs__msg__EncoderCollectorState__init(&mut msg as *mut _) {
        panic!("Call to astribot_msgs__msg__EncoderCollectorState__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for EncoderCollectorState {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { astribot_msgs__msg__EncoderCollectorState__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { astribot_msgs__msg__EncoderCollectorState__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { astribot_msgs__msg__EncoderCollectorState__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for EncoderCollectorState {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for EncoderCollectorState where Self: Sized {
  const TYPE_NAME: &'static str = "astribot_msgs/msg/EncoderCollectorState";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__astribot_msgs__msg__EncoderCollectorState() }
  }
}


#[link(name = "astribot_msgs__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__astribot_msgs__msg__LaunchRequest() -> *const std::ffi::c_void;
}

#[link(name = "astribot_msgs__rosidl_generator_c")]
extern "C" {
    fn astribot_msgs__msg__LaunchRequest__init(msg: *mut LaunchRequest) -> bool;
    fn astribot_msgs__msg__LaunchRequest__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<LaunchRequest>, size: usize) -> bool;
    fn astribot_msgs__msg__LaunchRequest__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<LaunchRequest>);
    fn astribot_msgs__msg__LaunchRequest__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<LaunchRequest>, out_seq: *mut rosidl_runtime_rs::Sequence<LaunchRequest>) -> bool;
}

// Corresponds to astribot_msgs__msg__LaunchRequest
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]

/// 启动/停止的目标类型

#[repr(C)]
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
    unsafe {
      let mut msg = std::mem::zeroed();
      if !astribot_msgs__msg__LaunchRequest__init(&mut msg as *mut _) {
        panic!("Call to astribot_msgs__msg__LaunchRequest__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for LaunchRequest {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { astribot_msgs__msg__LaunchRequest__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { astribot_msgs__msg__LaunchRequest__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { astribot_msgs__msg__LaunchRequest__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for LaunchRequest {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for LaunchRequest where Self: Sized {
  const TYPE_NAME: &'static str = "astribot_msgs/msg/LaunchRequest";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__astribot_msgs__msg__LaunchRequest() }
  }
}


#[link(name = "astribot_msgs__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__astribot_msgs__msg__LivoxCustomMsg() -> *const std::ffi::c_void;
}

#[link(name = "astribot_msgs__rosidl_generator_c")]
extern "C" {
    fn astribot_msgs__msg__LivoxCustomMsg__init(msg: *mut LivoxCustomMsg) -> bool;
    fn astribot_msgs__msg__LivoxCustomMsg__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<LivoxCustomMsg>, size: usize) -> bool;
    fn astribot_msgs__msg__LivoxCustomMsg__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<LivoxCustomMsg>);
    fn astribot_msgs__msg__LivoxCustomMsg__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<LivoxCustomMsg>, out_seq: *mut rosidl_runtime_rs::Sequence<LivoxCustomMsg>) -> bool;
}

// Corresponds to astribot_msgs__msg__LivoxCustomMsg
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]

/// Livox publish pointcloud msg format.

#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct LivoxCustomMsg {
    /// ROS standard message header
    pub header: std_msgs::msg::rmw::Header,

    /// The time of first point
    pub timebase: u64,

    /// Total number of pointclouds
    pub point_num: u32,

    /// Lidar device id number
    pub lidar_id: u8,

    /// Reserved use
    pub rsvd: [u8; 3],

    /// Pointcloud data
    pub points: rosidl_runtime_rs::Sequence<super::super::msg::rmw::CustomPoint>,

}



impl Default for LivoxCustomMsg {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !astribot_msgs__msg__LivoxCustomMsg__init(&mut msg as *mut _) {
        panic!("Call to astribot_msgs__msg__LivoxCustomMsg__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for LivoxCustomMsg {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { astribot_msgs__msg__LivoxCustomMsg__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { astribot_msgs__msg__LivoxCustomMsg__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { astribot_msgs__msg__LivoxCustomMsg__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for LivoxCustomMsg {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for LivoxCustomMsg where Self: Sized {
  const TYPE_NAME: &'static str = "astribot_msgs/msg/LivoxCustomMsg";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__astribot_msgs__msg__LivoxCustomMsg() }
  }
}


#[link(name = "astribot_msgs__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__astribot_msgs__msg__MotorCommand() -> *const std::ffi::c_void;
}

#[link(name = "astribot_msgs__rosidl_generator_c")]
extern "C" {
    fn astribot_msgs__msg__MotorCommand__init(msg: *mut MotorCommand) -> bool;
    fn astribot_msgs__msg__MotorCommand__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<MotorCommand>, size: usize) -> bool;
    fn astribot_msgs__msg__MotorCommand__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<MotorCommand>);
    fn astribot_msgs__msg__MotorCommand__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<MotorCommand>, out_seq: *mut rosidl_runtime_rs::Sequence<MotorCommand>) -> bool;
}

// Corresponds to astribot_msgs__msg__MotorCommand
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[repr(C)]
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
    pub motor_id_list: rosidl_runtime_rs::Sequence<i32>,

}

impl MotorCommand {
    /// Matches the existing constant
    pub const MAX_MOTOR_NUM: u8 = 9;

}


impl Default for MotorCommand {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !astribot_msgs__msg__MotorCommand__init(&mut msg as *mut _) {
        panic!("Call to astribot_msgs__msg__MotorCommand__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for MotorCommand {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { astribot_msgs__msg__MotorCommand__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { astribot_msgs__msg__MotorCommand__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { astribot_msgs__msg__MotorCommand__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for MotorCommand {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for MotorCommand where Self: Sized {
  const TYPE_NAME: &'static str = "astribot_msgs/msg/MotorCommand";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__astribot_msgs__msg__MotorCommand() }
  }
}


#[link(name = "astribot_msgs__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__astribot_msgs__msg__MotorState() -> *const std::ffi::c_void;
}

#[link(name = "astribot_msgs__rosidl_generator_c")]
extern "C" {
    fn astribot_msgs__msg__MotorState__init(msg: *mut MotorState) -> bool;
    fn astribot_msgs__msg__MotorState__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<MotorState>, size: usize) -> bool;
    fn astribot_msgs__msg__MotorState__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<MotorState>);
    fn astribot_msgs__msg__MotorState__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<MotorState>, out_seq: *mut rosidl_runtime_rs::Sequence<MotorState>) -> bool;
}

// Corresponds to astribot_msgs__msg__MotorState
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[repr(C)]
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
    unsafe {
      let mut msg = std::mem::zeroed();
      if !astribot_msgs__msg__MotorState__init(&mut msg as *mut _) {
        panic!("Call to astribot_msgs__msg__MotorState__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for MotorState {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { astribot_msgs__msg__MotorState__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { astribot_msgs__msg__MotorState__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { astribot_msgs__msg__MotorState__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for MotorState {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for MotorState where Self: Sized {
  const TYPE_NAME: &'static str = "astribot_msgs/msg/MotorState";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__astribot_msgs__msg__MotorState() }
  }
}


#[link(name = "astribot_msgs__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__astribot_msgs__msg__RobotCartesianState() -> *const std::ffi::c_void;
}

#[link(name = "astribot_msgs__rosidl_generator_c")]
extern "C" {
    fn astribot_msgs__msg__RobotCartesianState__init(msg: *mut RobotCartesianState) -> bool;
    fn astribot_msgs__msg__RobotCartesianState__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<RobotCartesianState>, size: usize) -> bool;
    fn astribot_msgs__msg__RobotCartesianState__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<RobotCartesianState>);
    fn astribot_msgs__msg__RobotCartesianState__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<RobotCartesianState>, out_seq: *mut rosidl_runtime_rs::Sequence<RobotCartesianState>) -> bool;
}

// Corresponds to astribot_msgs__msg__RobotCartesianState
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct RobotCartesianState {

    // This member is not documented.
    #[allow(missing_docs)]
    pub header: std_msgs::msg::rmw::Header,


    // This member is not documented.
    #[allow(missing_docs)]
    pub pose: geometry_msgs::msg::rmw::Pose,


    // This member is not documented.
    #[allow(missing_docs)]
    pub twist: geometry_msgs::msg::rmw::Twist,


    // This member is not documented.
    #[allow(missing_docs)]
    pub wrench: geometry_msgs::msg::rmw::Wrench,

}



impl Default for RobotCartesianState {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !astribot_msgs__msg__RobotCartesianState__init(&mut msg as *mut _) {
        panic!("Call to astribot_msgs__msg__RobotCartesianState__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for RobotCartesianState {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { astribot_msgs__msg__RobotCartesianState__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { astribot_msgs__msg__RobotCartesianState__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { astribot_msgs__msg__RobotCartesianState__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for RobotCartesianState {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for RobotCartesianState where Self: Sized {
  const TYPE_NAME: &'static str = "astribot_msgs/msg/RobotCartesianState";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__astribot_msgs__msg__RobotCartesianState() }
  }
}


#[link(name = "astribot_msgs__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__astribot_msgs__msg__RobotCartesianStates() -> *const std::ffi::c_void;
}

#[link(name = "astribot_msgs__rosidl_generator_c")]
extern "C" {
    fn astribot_msgs__msg__RobotCartesianStates__init(msg: *mut RobotCartesianStates) -> bool;
    fn astribot_msgs__msg__RobotCartesianStates__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<RobotCartesianStates>, size: usize) -> bool;
    fn astribot_msgs__msg__RobotCartesianStates__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<RobotCartesianStates>);
    fn astribot_msgs__msg__RobotCartesianStates__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<RobotCartesianStates>, out_seq: *mut rosidl_runtime_rs::Sequence<RobotCartesianStates>) -> bool;
}

// Corresponds to astribot_msgs__msg__RobotCartesianStates
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct RobotCartesianStates {

    // This member is not documented.
    #[allow(missing_docs)]
    pub header: std_msgs::msg::rmw::Header,


    // This member is not documented.
    #[allow(missing_docs)]
    pub names: rosidl_runtime_rs::Sequence<rosidl_runtime_rs::String>,


    // This member is not documented.
    #[allow(missing_docs)]
    pub states: rosidl_runtime_rs::Sequence<super::super::msg::rmw::RobotCartesianState>,

}



impl Default for RobotCartesianStates {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !astribot_msgs__msg__RobotCartesianStates__init(&mut msg as *mut _) {
        panic!("Call to astribot_msgs__msg__RobotCartesianStates__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for RobotCartesianStates {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { astribot_msgs__msg__RobotCartesianStates__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { astribot_msgs__msg__RobotCartesianStates__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { astribot_msgs__msg__RobotCartesianStates__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for RobotCartesianStates {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for RobotCartesianStates where Self: Sized {
  const TYPE_NAME: &'static str = "astribot_msgs/msg/RobotCartesianStates";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__astribot_msgs__msg__RobotCartesianStates() }
  }
}


#[link(name = "astribot_msgs__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__astribot_msgs__msg__RobotJointController() -> *const std::ffi::c_void;
}

#[link(name = "astribot_msgs__rosidl_generator_c")]
extern "C" {
    fn astribot_msgs__msg__RobotJointController__init(msg: *mut RobotJointController) -> bool;
    fn astribot_msgs__msg__RobotJointController__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<RobotJointController>, size: usize) -> bool;
    fn astribot_msgs__msg__RobotJointController__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<RobotJointController>);
    fn astribot_msgs__msg__RobotJointController__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<RobotJointController>, out_seq: *mut rosidl_runtime_rs::Sequence<RobotJointController>) -> bool;
}

// Corresponds to astribot_msgs__msg__RobotJointController
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct RobotJointController {

    // This member is not documented.
    #[allow(missing_docs)]
    pub header: std_msgs::msg::rmw::Header,


    // This member is not documented.
    #[allow(missing_docs)]
    pub mode: i8,


    // This member is not documented.
    #[allow(missing_docs)]
    pub name: rosidl_runtime_rs::Sequence<rosidl_runtime_rs::String>,


    // This member is not documented.
    #[allow(missing_docs)]
    pub command: rosidl_runtime_rs::Sequence<f64>,

}



impl Default for RobotJointController {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !astribot_msgs__msg__RobotJointController__init(&mut msg as *mut _) {
        panic!("Call to astribot_msgs__msg__RobotJointController__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for RobotJointController {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { astribot_msgs__msg__RobotJointController__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { astribot_msgs__msg__RobotJointController__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { astribot_msgs__msg__RobotJointController__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for RobotJointController {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for RobotJointController where Self: Sized {
  const TYPE_NAME: &'static str = "astribot_msgs/msg/RobotJointController";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__astribot_msgs__msg__RobotJointController() }
  }
}


#[link(name = "astribot_msgs__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__astribot_msgs__msg__RobotJointState() -> *const std::ffi::c_void;
}

#[link(name = "astribot_msgs__rosidl_generator_c")]
extern "C" {
    fn astribot_msgs__msg__RobotJointState__init(msg: *mut RobotJointState) -> bool;
    fn astribot_msgs__msg__RobotJointState__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<RobotJointState>, size: usize) -> bool;
    fn astribot_msgs__msg__RobotJointState__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<RobotJointState>);
    fn astribot_msgs__msg__RobotJointState__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<RobotJointState>, out_seq: *mut rosidl_runtime_rs::Sequence<RobotJointState>) -> bool;
}

// Corresponds to astribot_msgs__msg__RobotJointState
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct RobotJointState {

    // This member is not documented.
    #[allow(missing_docs)]
    pub header: std_msgs::msg::rmw::Header,


    // This member is not documented.
    #[allow(missing_docs)]
    pub mode: i8,


    // This member is not documented.
    #[allow(missing_docs)]
    pub name: rosidl_runtime_rs::Sequence<rosidl_runtime_rs::String>,


    // This member is not documented.
    #[allow(missing_docs)]
    pub position: rosidl_runtime_rs::Sequence<f64>,


    // This member is not documented.
    #[allow(missing_docs)]
    pub velocity: rosidl_runtime_rs::Sequence<f64>,


    // This member is not documented.
    #[allow(missing_docs)]
    pub acceleration: rosidl_runtime_rs::Sequence<f64>,


    // This member is not documented.
    #[allow(missing_docs)]
    pub torque: rosidl_runtime_rs::Sequence<f64>,

}



impl Default for RobotJointState {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !astribot_msgs__msg__RobotJointState__init(&mut msg as *mut _) {
        panic!("Call to astribot_msgs__msg__RobotJointState__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for RobotJointState {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { astribot_msgs__msg__RobotJointState__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { astribot_msgs__msg__RobotJointState__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { astribot_msgs__msg__RobotJointState__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for RobotJointState {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for RobotJointState where Self: Sized {
  const TYPE_NAME: &'static str = "astribot_msgs/msg/RobotJointState";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__astribot_msgs__msg__RobotJointState() }
  }
}


#[link(name = "astribot_msgs__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__astribot_msgs__msg__RobotVisualStates() -> *const std::ffi::c_void;
}

#[link(name = "astribot_msgs__rosidl_generator_c")]
extern "C" {
    fn astribot_msgs__msg__RobotVisualStates__init(msg: *mut RobotVisualStates) -> bool;
    fn astribot_msgs__msg__RobotVisualStates__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<RobotVisualStates>, size: usize) -> bool;
    fn astribot_msgs__msg__RobotVisualStates__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<RobotVisualStates>);
    fn astribot_msgs__msg__RobotVisualStates__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<RobotVisualStates>, out_seq: *mut rosidl_runtime_rs::Sequence<RobotVisualStates>) -> bool;
}

// Corresponds to astribot_msgs__msg__RobotVisualStates
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct RobotVisualStates {

    // This member is not documented.
    #[allow(missing_docs)]
    pub header: std_msgs::msg::rmw::Header,


    // This member is not documented.
    #[allow(missing_docs)]
    pub id: rosidl_runtime_rs::Sequence<rosidl_runtime_rs::String>,


    // This member is not documented.
    #[allow(missing_docs)]
    pub pose: rosidl_runtime_rs::Sequence<geometry_msgs::msg::rmw::Pose>,


    // This member is not documented.
    #[allow(missing_docs)]
    pub twist: rosidl_runtime_rs::Sequence<geometry_msgs::msg::rmw::Twist>,

}



impl Default for RobotVisualStates {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !astribot_msgs__msg__RobotVisualStates__init(&mut msg as *mut _) {
        panic!("Call to astribot_msgs__msg__RobotVisualStates__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for RobotVisualStates {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { astribot_msgs__msg__RobotVisualStates__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { astribot_msgs__msg__RobotVisualStates__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { astribot_msgs__msg__RobotVisualStates__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for RobotVisualStates {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for RobotVisualStates where Self: Sized {
  const TYPE_NAME: &'static str = "astribot_msgs/msg/RobotVisualStates";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__astribot_msgs__msg__RobotVisualStates() }
  }
}


#[link(name = "astribot_msgs__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__astribot_msgs__msg__SlaveMotorCommand() -> *const std::ffi::c_void;
}

#[link(name = "astribot_msgs__rosidl_generator_c")]
extern "C" {
    fn astribot_msgs__msg__SlaveMotorCommand__init(msg: *mut SlaveMotorCommand) -> bool;
    fn astribot_msgs__msg__SlaveMotorCommand__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<SlaveMotorCommand>, size: usize) -> bool;
    fn astribot_msgs__msg__SlaveMotorCommand__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<SlaveMotorCommand>);
    fn astribot_msgs__msg__SlaveMotorCommand__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<SlaveMotorCommand>, out_seq: *mut rosidl_runtime_rs::Sequence<SlaveMotorCommand>) -> bool;
}

// Corresponds to astribot_msgs__msg__SlaveMotorCommand
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct SlaveMotorCommand {

    // This member is not documented.
    #[allow(missing_docs)]
    pub header: super::super::msg::rmw::AstribotHeader,


    // This member is not documented.
    #[allow(missing_docs)]
    pub slave_motor_command: [super::super::msg::rmw::MotorCommand; 3],

}

impl SlaveMotorCommand {

    // This constant is not documented.
    #[allow(missing_docs)]
    pub const MAX_SLAVE_MOTOR: u8 = 3;

}


impl Default for SlaveMotorCommand {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !astribot_msgs__msg__SlaveMotorCommand__init(&mut msg as *mut _) {
        panic!("Call to astribot_msgs__msg__SlaveMotorCommand__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for SlaveMotorCommand {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { astribot_msgs__msg__SlaveMotorCommand__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { astribot_msgs__msg__SlaveMotorCommand__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { astribot_msgs__msg__SlaveMotorCommand__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for SlaveMotorCommand {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for SlaveMotorCommand where Self: Sized {
  const TYPE_NAME: &'static str = "astribot_msgs/msg/SlaveMotorCommand";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__astribot_msgs__msg__SlaveMotorCommand() }
  }
}


#[link(name = "astribot_msgs__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__astribot_msgs__msg__SlaveMotorState() -> *const std::ffi::c_void;
}

#[link(name = "astribot_msgs__rosidl_generator_c")]
extern "C" {
    fn astribot_msgs__msg__SlaveMotorState__init(msg: *mut SlaveMotorState) -> bool;
    fn astribot_msgs__msg__SlaveMotorState__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<SlaveMotorState>, size: usize) -> bool;
    fn astribot_msgs__msg__SlaveMotorState__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<SlaveMotorState>);
    fn astribot_msgs__msg__SlaveMotorState__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<SlaveMotorState>, out_seq: *mut rosidl_runtime_rs::Sequence<SlaveMotorState>) -> bool;
}

// Corresponds to astribot_msgs__msg__SlaveMotorState
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct SlaveMotorState {

    // This member is not documented.
    #[allow(missing_docs)]
    pub header: super::super::msg::rmw::AstribotHeader,


    // This member is not documented.
    #[allow(missing_docs)]
    pub slave_motor_state: [super::super::msg::rmw::MotorState; 3],

}

impl SlaveMotorState {
    /// Kept for documentation purposes
    pub const MAX_SLAVE_MOTOR: u8 = 3;

}


impl Default for SlaveMotorState {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !astribot_msgs__msg__SlaveMotorState__init(&mut msg as *mut _) {
        panic!("Call to astribot_msgs__msg__SlaveMotorState__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for SlaveMotorState {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { astribot_msgs__msg__SlaveMotorState__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { astribot_msgs__msg__SlaveMotorState__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { astribot_msgs__msg__SlaveMotorState__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for SlaveMotorState {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for SlaveMotorState where Self: Sized {
  const TYPE_NAME: &'static str = "astribot_msgs/msg/SlaveMotorState";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__astribot_msgs__msg__SlaveMotorState() }
  }
}


#[link(name = "astribot_msgs__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__astribot_msgs__msg__StorageReponse() -> *const std::ffi::c_void;
}

#[link(name = "astribot_msgs__rosidl_generator_c")]
extern "C" {
    fn astribot_msgs__msg__StorageReponse__init(msg: *mut StorageReponse) -> bool;
    fn astribot_msgs__msg__StorageReponse__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<StorageReponse>, size: usize) -> bool;
    fn astribot_msgs__msg__StorageReponse__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<StorageReponse>);
    fn astribot_msgs__msg__StorageReponse__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<StorageReponse>, out_seq: *mut rosidl_runtime_rs::Sequence<StorageReponse>) -> bool;
}

// Corresponds to astribot_msgs__msg__StorageReponse
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct StorageReponse {

    // This member is not documented.
    #[allow(missing_docs)]
    pub is_success: bool,


    // This member is not documented.
    #[allow(missing_docs)]
    pub response: rosidl_runtime_rs::String,

}



impl Default for StorageReponse {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !astribot_msgs__msg__StorageReponse__init(&mut msg as *mut _) {
        panic!("Call to astribot_msgs__msg__StorageReponse__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for StorageReponse {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { astribot_msgs__msg__StorageReponse__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { astribot_msgs__msg__StorageReponse__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { astribot_msgs__msg__StorageReponse__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for StorageReponse {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for StorageReponse where Self: Sized {
  const TYPE_NAME: &'static str = "astribot_msgs/msg/StorageReponse";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__astribot_msgs__msg__StorageReponse() }
  }
}


#[link(name = "astribot_msgs__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__astribot_msgs__msg__StorageRequest() -> *const std::ffi::c_void;
}

#[link(name = "astribot_msgs__rosidl_generator_c")]
extern "C" {
    fn astribot_msgs__msg__StorageRequest__init(msg: *mut StorageRequest) -> bool;
    fn astribot_msgs__msg__StorageRequest__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<StorageRequest>, size: usize) -> bool;
    fn astribot_msgs__msg__StorageRequest__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<StorageRequest>);
    fn astribot_msgs__msg__StorageRequest__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<StorageRequest>, out_seq: *mut rosidl_runtime_rs::Sequence<StorageRequest>) -> bool;
}

// Corresponds to astribot_msgs__msg__StorageRequest
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct StorageRequest {

    // This member is not documented.
    #[allow(missing_docs)]
    pub uuid: rosidl_runtime_rs::String,


    // This member is not documented.
    #[allow(missing_docs)]
    pub storage_type: u8,


    // This member is not documented.
    #[allow(missing_docs)]
    pub tag_content: rosidl_runtime_rs::String,


    // This member is not documented.
    #[allow(missing_docs)]
    pub topic_list: rosidl_runtime_rs::String,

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
    unsafe {
      let mut msg = std::mem::zeroed();
      if !astribot_msgs__msg__StorageRequest__init(&mut msg as *mut _) {
        panic!("Call to astribot_msgs__msg__StorageRequest__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for StorageRequest {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { astribot_msgs__msg__StorageRequest__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { astribot_msgs__msg__StorageRequest__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { astribot_msgs__msg__StorageRequest__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for StorageRequest {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for StorageRequest where Self: Sized {
  const TYPE_NAME: &'static str = "astribot_msgs/msg/StorageRequest";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__astribot_msgs__msg__StorageRequest() }
  }
}


#[link(name = "astribot_msgs__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__astribot_msgs__msg__WholeBodyCtrlCmd() -> *const std::ffi::c_void;
}

#[link(name = "astribot_msgs__rosidl_generator_c")]
extern "C" {
    fn astribot_msgs__msg__WholeBodyCtrlCmd__init(msg: *mut WholeBodyCtrlCmd) -> bool;
    fn astribot_msgs__msg__WholeBodyCtrlCmd__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<WholeBodyCtrlCmd>, size: usize) -> bool;
    fn astribot_msgs__msg__WholeBodyCtrlCmd__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<WholeBodyCtrlCmd>);
    fn astribot_msgs__msg__WholeBodyCtrlCmd__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<WholeBodyCtrlCmd>, out_seq: *mut rosidl_runtime_rs::Sequence<WholeBodyCtrlCmd>) -> bool;
}

// Corresponds to astribot_msgs__msg__WholeBodyCtrlCmd
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]

/// Request

#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct WholeBodyCtrlCmd {

    // This member is not documented.
    #[allow(missing_docs)]
    pub header: super::super::msg::rmw::AstribotHeader,

    /// Twist for left and right arms (linear and angular velocity)
    pub left_arm_twist: geometry_msgs::msg::rmw::Twist,


    // This member is not documented.
    #[allow(missing_docs)]
    pub right_arm_twist: geometry_msgs::msg::rmw::Twist,


    // This member is not documented.
    #[allow(missing_docs)]
    pub torso_twist: geometry_msgs::msg::rmw::Twist,

    /// [x,y,z,qx,qy,qz,qw] desired poses in world frame for cartesian commands
    pub pose_world_to_torso_desired: rosidl_runtime_rs::Sequence<f64>,


    // This member is not documented.
    #[allow(missing_docs)]
    pub pose_world_to_left_arm_desired: rosidl_runtime_rs::Sequence<f64>,


    // This member is not documented.
    #[allow(missing_docs)]
    pub pose_world_to_right_arm_desired: rosidl_runtime_rs::Sequence<f64>,


    // This member is not documented.
    #[allow(missing_docs)]
    pub pose_world_to_chassis_current: rosidl_runtime_rs::Sequence<f64>,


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
    unsafe {
      let mut msg = std::mem::zeroed();
      if !astribot_msgs__msg__WholeBodyCtrlCmd__init(&mut msg as *mut _) {
        panic!("Call to astribot_msgs__msg__WholeBodyCtrlCmd__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for WholeBodyCtrlCmd {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { astribot_msgs__msg__WholeBodyCtrlCmd__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { astribot_msgs__msg__WholeBodyCtrlCmd__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { astribot_msgs__msg__WholeBodyCtrlCmd__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for WholeBodyCtrlCmd {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for WholeBodyCtrlCmd where Self: Sized {
  const TYPE_NAME: &'static str = "astribot_msgs/msg/WholeBodyCtrlCmd";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__astribot_msgs__msg__WholeBodyCtrlCmd() }
  }
}


