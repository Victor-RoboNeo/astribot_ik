
#[cfg(feature = "serde")]
use serde::{Deserialize, Serialize};


#[link(name = "astribot_msgs__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__astribot_msgs__action__Storage_Goal() -> *const std::ffi::c_void;
}

#[link(name = "astribot_msgs__rosidl_generator_c")]
extern "C" {
    fn astribot_msgs__action__Storage_Goal__init(msg: *mut Storage_Goal) -> bool;
    fn astribot_msgs__action__Storage_Goal__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<Storage_Goal>, size: usize) -> bool;
    fn astribot_msgs__action__Storage_Goal__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<Storage_Goal>);
    fn astribot_msgs__action__Storage_Goal__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<Storage_Goal>, out_seq: *mut rosidl_runtime_rs::Sequence<Storage_Goal>) -> bool;
}

// Corresponds to astribot_msgs__action__Storage_Goal
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct Storage_Goal {
    /// list of topics need to record
    pub topic_list: rosidl_runtime_rs::String,

    /// 0 表示采用数采模式并发送需要录制的话题
    /// 1 表示触发数采
    /// 2 表示采用快照模式并发送需要录制的话题
    /// 3 表示触发快照
    pub storage_type: i32,

    /// 触发时间
    pub trigger_time: i64,

    /// 最终数据归档的目标文件夹
    pub archive_path: rosidl_runtime_rs::String,

}



impl Default for Storage_Goal {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !astribot_msgs__action__Storage_Goal__init(&mut msg as *mut _) {
        panic!("Call to astribot_msgs__action__Storage_Goal__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for Storage_Goal {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { astribot_msgs__action__Storage_Goal__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { astribot_msgs__action__Storage_Goal__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { astribot_msgs__action__Storage_Goal__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for Storage_Goal {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for Storage_Goal where Self: Sized {
  const TYPE_NAME: &'static str = "astribot_msgs/action/Storage_Goal";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__astribot_msgs__action__Storage_Goal() }
  }
}


#[link(name = "astribot_msgs__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__astribot_msgs__action__Storage_Result() -> *const std::ffi::c_void;
}

#[link(name = "astribot_msgs__rosidl_generator_c")]
extern "C" {
    fn astribot_msgs__action__Storage_Result__init(msg: *mut Storage_Result) -> bool;
    fn astribot_msgs__action__Storage_Result__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<Storage_Result>, size: usize) -> bool;
    fn astribot_msgs__action__Storage_Result__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<Storage_Result>);
    fn astribot_msgs__action__Storage_Result__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<Storage_Result>, out_seq: *mut rosidl_runtime_rs::Sequence<Storage_Result>) -> bool;
}

// Corresponds to astribot_msgs__action__Storage_Result
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct Storage_Result {

    // This member is not documented.
    #[allow(missing_docs)]
    pub dir_path: rosidl_runtime_rs::String,


    // This member is not documented.
    #[allow(missing_docs)]
    pub miss_topic_list: rosidl_runtime_rs::String,

}



impl Default for Storage_Result {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !astribot_msgs__action__Storage_Result__init(&mut msg as *mut _) {
        panic!("Call to astribot_msgs__action__Storage_Result__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for Storage_Result {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { astribot_msgs__action__Storage_Result__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { astribot_msgs__action__Storage_Result__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { astribot_msgs__action__Storage_Result__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for Storage_Result {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for Storage_Result where Self: Sized {
  const TYPE_NAME: &'static str = "astribot_msgs/action/Storage_Result";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__astribot_msgs__action__Storage_Result() }
  }
}


#[link(name = "astribot_msgs__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__astribot_msgs__action__Storage_Feedback() -> *const std::ffi::c_void;
}

#[link(name = "astribot_msgs__rosidl_generator_c")]
extern "C" {
    fn astribot_msgs__action__Storage_Feedback__init(msg: *mut Storage_Feedback) -> bool;
    fn astribot_msgs__action__Storage_Feedback__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<Storage_Feedback>, size: usize) -> bool;
    fn astribot_msgs__action__Storage_Feedback__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<Storage_Feedback>);
    fn astribot_msgs__action__Storage_Feedback__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<Storage_Feedback>, out_seq: *mut rosidl_runtime_rs::Sequence<Storage_Feedback>) -> bool;
}

// Corresponds to astribot_msgs__action__Storage_Feedback
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct Storage_Feedback {

    // This member is not documented.
    #[allow(missing_docs)]
    pub seconds: i32,


    // This member is not documented.
    #[allow(missing_docs)]
    pub disk_space: i32,


    // This member is not documented.
    #[allow(missing_docs)]
    pub miss_topic_list: rosidl_runtime_rs::String,


    // This member is not documented.
    #[allow(missing_docs)]
    pub status: u32,

}

impl Storage_Feedback {

    // This constant is not documented.
    #[allow(missing_docs)]
    pub const STATUS_RECORDING: u32 = 3;


    // This constant is not documented.
    #[allow(missing_docs)]
    pub const STATUS_UPDATE: u32 = 4;


    // This constant is not documented.
    #[allow(missing_docs)]
    pub const STATUS_STOP: u32 = 5;

}


impl Default for Storage_Feedback {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !astribot_msgs__action__Storage_Feedback__init(&mut msg as *mut _) {
        panic!("Call to astribot_msgs__action__Storage_Feedback__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for Storage_Feedback {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { astribot_msgs__action__Storage_Feedback__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { astribot_msgs__action__Storage_Feedback__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { astribot_msgs__action__Storage_Feedback__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for Storage_Feedback {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for Storage_Feedback where Self: Sized {
  const TYPE_NAME: &'static str = "astribot_msgs/action/Storage_Feedback";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__astribot_msgs__action__Storage_Feedback() }
  }
}


#[link(name = "astribot_msgs__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__astribot_msgs__action__Storage_FeedbackMessage() -> *const std::ffi::c_void;
}

#[link(name = "astribot_msgs__rosidl_generator_c")]
extern "C" {
    fn astribot_msgs__action__Storage_FeedbackMessage__init(msg: *mut Storage_FeedbackMessage) -> bool;
    fn astribot_msgs__action__Storage_FeedbackMessage__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<Storage_FeedbackMessage>, size: usize) -> bool;
    fn astribot_msgs__action__Storage_FeedbackMessage__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<Storage_FeedbackMessage>);
    fn astribot_msgs__action__Storage_FeedbackMessage__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<Storage_FeedbackMessage>, out_seq: *mut rosidl_runtime_rs::Sequence<Storage_FeedbackMessage>) -> bool;
}

// Corresponds to astribot_msgs__action__Storage_FeedbackMessage
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct Storage_FeedbackMessage {

    // This member is not documented.
    #[allow(missing_docs)]
    pub goal_id: unique_identifier_msgs::msg::rmw::UUID,


    // This member is not documented.
    #[allow(missing_docs)]
    pub feedback: super::super::action::rmw::Storage_Feedback,

}



impl Default for Storage_FeedbackMessage {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !astribot_msgs__action__Storage_FeedbackMessage__init(&mut msg as *mut _) {
        panic!("Call to astribot_msgs__action__Storage_FeedbackMessage__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for Storage_FeedbackMessage {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { astribot_msgs__action__Storage_FeedbackMessage__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { astribot_msgs__action__Storage_FeedbackMessage__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { astribot_msgs__action__Storage_FeedbackMessage__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for Storage_FeedbackMessage {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for Storage_FeedbackMessage where Self: Sized {
  const TYPE_NAME: &'static str = "astribot_msgs/action/Storage_FeedbackMessage";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__astribot_msgs__action__Storage_FeedbackMessage() }
  }
}




#[link(name = "astribot_msgs__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__astribot_msgs__action__Storage_SendGoal_Request() -> *const std::ffi::c_void;
}

#[link(name = "astribot_msgs__rosidl_generator_c")]
extern "C" {
    fn astribot_msgs__action__Storage_SendGoal_Request__init(msg: *mut Storage_SendGoal_Request) -> bool;
    fn astribot_msgs__action__Storage_SendGoal_Request__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<Storage_SendGoal_Request>, size: usize) -> bool;
    fn astribot_msgs__action__Storage_SendGoal_Request__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<Storage_SendGoal_Request>);
    fn astribot_msgs__action__Storage_SendGoal_Request__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<Storage_SendGoal_Request>, out_seq: *mut rosidl_runtime_rs::Sequence<Storage_SendGoal_Request>) -> bool;
}

// Corresponds to astribot_msgs__action__Storage_SendGoal_Request
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct Storage_SendGoal_Request {

    // This member is not documented.
    #[allow(missing_docs)]
    pub goal_id: unique_identifier_msgs::msg::rmw::UUID,


    // This member is not documented.
    #[allow(missing_docs)]
    pub goal: super::super::action::rmw::Storage_Goal,

}



impl Default for Storage_SendGoal_Request {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !astribot_msgs__action__Storage_SendGoal_Request__init(&mut msg as *mut _) {
        panic!("Call to astribot_msgs__action__Storage_SendGoal_Request__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for Storage_SendGoal_Request {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { astribot_msgs__action__Storage_SendGoal_Request__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { astribot_msgs__action__Storage_SendGoal_Request__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { astribot_msgs__action__Storage_SendGoal_Request__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for Storage_SendGoal_Request {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for Storage_SendGoal_Request where Self: Sized {
  const TYPE_NAME: &'static str = "astribot_msgs/action/Storage_SendGoal_Request";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__astribot_msgs__action__Storage_SendGoal_Request() }
  }
}


#[link(name = "astribot_msgs__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__astribot_msgs__action__Storage_SendGoal_Response() -> *const std::ffi::c_void;
}

#[link(name = "astribot_msgs__rosidl_generator_c")]
extern "C" {
    fn astribot_msgs__action__Storage_SendGoal_Response__init(msg: *mut Storage_SendGoal_Response) -> bool;
    fn astribot_msgs__action__Storage_SendGoal_Response__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<Storage_SendGoal_Response>, size: usize) -> bool;
    fn astribot_msgs__action__Storage_SendGoal_Response__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<Storage_SendGoal_Response>);
    fn astribot_msgs__action__Storage_SendGoal_Response__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<Storage_SendGoal_Response>, out_seq: *mut rosidl_runtime_rs::Sequence<Storage_SendGoal_Response>) -> bool;
}

// Corresponds to astribot_msgs__action__Storage_SendGoal_Response
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct Storage_SendGoal_Response {

    // This member is not documented.
    #[allow(missing_docs)]
    pub accepted: bool,


    // This member is not documented.
    #[allow(missing_docs)]
    pub stamp: builtin_interfaces::msg::rmw::Time,

}



impl Default for Storage_SendGoal_Response {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !astribot_msgs__action__Storage_SendGoal_Response__init(&mut msg as *mut _) {
        panic!("Call to astribot_msgs__action__Storage_SendGoal_Response__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for Storage_SendGoal_Response {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { astribot_msgs__action__Storage_SendGoal_Response__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { astribot_msgs__action__Storage_SendGoal_Response__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { astribot_msgs__action__Storage_SendGoal_Response__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for Storage_SendGoal_Response {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for Storage_SendGoal_Response where Self: Sized {
  const TYPE_NAME: &'static str = "astribot_msgs/action/Storage_SendGoal_Response";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__astribot_msgs__action__Storage_SendGoal_Response() }
  }
}


#[link(name = "astribot_msgs__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__astribot_msgs__action__Storage_GetResult_Request() -> *const std::ffi::c_void;
}

#[link(name = "astribot_msgs__rosidl_generator_c")]
extern "C" {
    fn astribot_msgs__action__Storage_GetResult_Request__init(msg: *mut Storage_GetResult_Request) -> bool;
    fn astribot_msgs__action__Storage_GetResult_Request__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<Storage_GetResult_Request>, size: usize) -> bool;
    fn astribot_msgs__action__Storage_GetResult_Request__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<Storage_GetResult_Request>);
    fn astribot_msgs__action__Storage_GetResult_Request__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<Storage_GetResult_Request>, out_seq: *mut rosidl_runtime_rs::Sequence<Storage_GetResult_Request>) -> bool;
}

// Corresponds to astribot_msgs__action__Storage_GetResult_Request
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct Storage_GetResult_Request {

    // This member is not documented.
    #[allow(missing_docs)]
    pub goal_id: unique_identifier_msgs::msg::rmw::UUID,

}



impl Default for Storage_GetResult_Request {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !astribot_msgs__action__Storage_GetResult_Request__init(&mut msg as *mut _) {
        panic!("Call to astribot_msgs__action__Storage_GetResult_Request__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for Storage_GetResult_Request {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { astribot_msgs__action__Storage_GetResult_Request__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { astribot_msgs__action__Storage_GetResult_Request__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { astribot_msgs__action__Storage_GetResult_Request__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for Storage_GetResult_Request {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for Storage_GetResult_Request where Self: Sized {
  const TYPE_NAME: &'static str = "astribot_msgs/action/Storage_GetResult_Request";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__astribot_msgs__action__Storage_GetResult_Request() }
  }
}


#[link(name = "astribot_msgs__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__astribot_msgs__action__Storage_GetResult_Response() -> *const std::ffi::c_void;
}

#[link(name = "astribot_msgs__rosidl_generator_c")]
extern "C" {
    fn astribot_msgs__action__Storage_GetResult_Response__init(msg: *mut Storage_GetResult_Response) -> bool;
    fn astribot_msgs__action__Storage_GetResult_Response__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<Storage_GetResult_Response>, size: usize) -> bool;
    fn astribot_msgs__action__Storage_GetResult_Response__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<Storage_GetResult_Response>);
    fn astribot_msgs__action__Storage_GetResult_Response__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<Storage_GetResult_Response>, out_seq: *mut rosidl_runtime_rs::Sequence<Storage_GetResult_Response>) -> bool;
}

// Corresponds to astribot_msgs__action__Storage_GetResult_Response
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct Storage_GetResult_Response {

    // This member is not documented.
    #[allow(missing_docs)]
    pub status: i8,


    // This member is not documented.
    #[allow(missing_docs)]
    pub result: super::super::action::rmw::Storage_Result,

}



impl Default for Storage_GetResult_Response {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !astribot_msgs__action__Storage_GetResult_Response__init(&mut msg as *mut _) {
        panic!("Call to astribot_msgs__action__Storage_GetResult_Response__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for Storage_GetResult_Response {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { astribot_msgs__action__Storage_GetResult_Response__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { astribot_msgs__action__Storage_GetResult_Response__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { astribot_msgs__action__Storage_GetResult_Response__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for Storage_GetResult_Response {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for Storage_GetResult_Response where Self: Sized {
  const TYPE_NAME: &'static str = "astribot_msgs/action/Storage_GetResult_Response";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__astribot_msgs__action__Storage_GetResult_Response() }
  }
}






#[link(name = "astribot_msgs__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_service_type_support_handle__astribot_msgs__action__Storage_SendGoal() -> *const std::ffi::c_void;
}

// Corresponds to astribot_msgs__action__Storage_SendGoal
#[allow(missing_docs, non_camel_case_types)]
pub struct Storage_SendGoal;

impl rosidl_runtime_rs::Service for Storage_SendGoal {
    type Request = Storage_SendGoal_Request;
    type Response = Storage_SendGoal_Response;

    fn get_type_support() -> *const std::ffi::c_void {
        // SAFETY: No preconditions for this function.
        unsafe { rosidl_typesupport_c__get_service_type_support_handle__astribot_msgs__action__Storage_SendGoal() }
    }
}




#[link(name = "astribot_msgs__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_service_type_support_handle__astribot_msgs__action__Storage_GetResult() -> *const std::ffi::c_void;
}

// Corresponds to astribot_msgs__action__Storage_GetResult
#[allow(missing_docs, non_camel_case_types)]
pub struct Storage_GetResult;

impl rosidl_runtime_rs::Service for Storage_GetResult {
    type Request = Storage_GetResult_Request;
    type Response = Storage_GetResult_Response;

    fn get_type_support() -> *const std::ffi::c_void {
        // SAFETY: No preconditions for this function.
        unsafe { rosidl_typesupport_c__get_service_type_support_handle__astribot_msgs__action__Storage_GetResult() }
    }
}


