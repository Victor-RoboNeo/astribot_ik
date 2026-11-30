#[cfg(feature = "serde")]
use serde::{Deserialize, Serialize};



#[link(name = "astribot_msgs__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__astribot_msgs__srv__AstribotHeaderSrv_Request() -> *const std::ffi::c_void;
}

#[link(name = "astribot_msgs__rosidl_generator_c")]
extern "C" {
    fn astribot_msgs__srv__AstribotHeaderSrv_Request__init(msg: *mut AstribotHeaderSrv_Request) -> bool;
    fn astribot_msgs__srv__AstribotHeaderSrv_Request__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<AstribotHeaderSrv_Request>, size: usize) -> bool;
    fn astribot_msgs__srv__AstribotHeaderSrv_Request__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<AstribotHeaderSrv_Request>);
    fn astribot_msgs__srv__AstribotHeaderSrv_Request__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<AstribotHeaderSrv_Request>, out_seq: *mut rosidl_runtime_rs::Sequence<AstribotHeaderSrv_Request>) -> bool;
}

// Corresponds to astribot_msgs__srv__AstribotHeaderSrv_Request
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct AstribotHeaderSrv_Request {

    // This member is not documented.
    #[allow(missing_docs)]
    pub header: super::super::msg::rmw::AstribotHeader,

}



impl Default for AstribotHeaderSrv_Request {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !astribot_msgs__srv__AstribotHeaderSrv_Request__init(&mut msg as *mut _) {
        panic!("Call to astribot_msgs__srv__AstribotHeaderSrv_Request__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for AstribotHeaderSrv_Request {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { astribot_msgs__srv__AstribotHeaderSrv_Request__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { astribot_msgs__srv__AstribotHeaderSrv_Request__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { astribot_msgs__srv__AstribotHeaderSrv_Request__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for AstribotHeaderSrv_Request {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for AstribotHeaderSrv_Request where Self: Sized {
  const TYPE_NAME: &'static str = "astribot_msgs/srv/AstribotHeaderSrv_Request";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__astribot_msgs__srv__AstribotHeaderSrv_Request() }
  }
}


#[link(name = "astribot_msgs__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__astribot_msgs__srv__AstribotHeaderSrv_Response() -> *const std::ffi::c_void;
}

#[link(name = "astribot_msgs__rosidl_generator_c")]
extern "C" {
    fn astribot_msgs__srv__AstribotHeaderSrv_Response__init(msg: *mut AstribotHeaderSrv_Response) -> bool;
    fn astribot_msgs__srv__AstribotHeaderSrv_Response__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<AstribotHeaderSrv_Response>, size: usize) -> bool;
    fn astribot_msgs__srv__AstribotHeaderSrv_Response__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<AstribotHeaderSrv_Response>);
    fn astribot_msgs__srv__AstribotHeaderSrv_Response__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<AstribotHeaderSrv_Response>, out_seq: *mut rosidl_runtime_rs::Sequence<AstribotHeaderSrv_Response>) -> bool;
}

// Corresponds to astribot_msgs__srv__AstribotHeaderSrv_Response
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct AstribotHeaderSrv_Response {

    // This member is not documented.
    #[allow(missing_docs)]
    pub header: super::super::msg::rmw::AstribotHeader,

}



impl Default for AstribotHeaderSrv_Response {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !astribot_msgs__srv__AstribotHeaderSrv_Response__init(&mut msg as *mut _) {
        panic!("Call to astribot_msgs__srv__AstribotHeaderSrv_Response__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for AstribotHeaderSrv_Response {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { astribot_msgs__srv__AstribotHeaderSrv_Response__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { astribot_msgs__srv__AstribotHeaderSrv_Response__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { astribot_msgs__srv__AstribotHeaderSrv_Response__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for AstribotHeaderSrv_Response {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for AstribotHeaderSrv_Response where Self: Sized {
  const TYPE_NAME: &'static str = "astribot_msgs/srv/AstribotHeaderSrv_Response";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__astribot_msgs__srv__AstribotHeaderSrv_Response() }
  }
}


#[link(name = "astribot_msgs__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__astribot_msgs__srv__DoubleArrayRequest_Request() -> *const std::ffi::c_void;
}

#[link(name = "astribot_msgs__rosidl_generator_c")]
extern "C" {
    fn astribot_msgs__srv__DoubleArrayRequest_Request__init(msg: *mut DoubleArrayRequest_Request) -> bool;
    fn astribot_msgs__srv__DoubleArrayRequest_Request__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<DoubleArrayRequest_Request>, size: usize) -> bool;
    fn astribot_msgs__srv__DoubleArrayRequest_Request__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<DoubleArrayRequest_Request>);
    fn astribot_msgs__srv__DoubleArrayRequest_Request__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<DoubleArrayRequest_Request>, out_seq: *mut rosidl_runtime_rs::Sequence<DoubleArrayRequest_Request>) -> bool;
}

// Corresponds to astribot_msgs__srv__DoubleArrayRequest_Request
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct DoubleArrayRequest_Request {

    // This member is not documented.
    #[allow(missing_docs)]
    pub header: std_msgs::msg::rmw::Header,


    // This member is not documented.
    #[allow(missing_docs)]
    pub data: rosidl_runtime_rs::Sequence<f64>,

}



impl Default for DoubleArrayRequest_Request {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !astribot_msgs__srv__DoubleArrayRequest_Request__init(&mut msg as *mut _) {
        panic!("Call to astribot_msgs__srv__DoubleArrayRequest_Request__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for DoubleArrayRequest_Request {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { astribot_msgs__srv__DoubleArrayRequest_Request__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { astribot_msgs__srv__DoubleArrayRequest_Request__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { astribot_msgs__srv__DoubleArrayRequest_Request__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for DoubleArrayRequest_Request {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for DoubleArrayRequest_Request where Self: Sized {
  const TYPE_NAME: &'static str = "astribot_msgs/srv/DoubleArrayRequest_Request";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__astribot_msgs__srv__DoubleArrayRequest_Request() }
  }
}


#[link(name = "astribot_msgs__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__astribot_msgs__srv__DoubleArrayRequest_Response() -> *const std::ffi::c_void;
}

#[link(name = "astribot_msgs__rosidl_generator_c")]
extern "C" {
    fn astribot_msgs__srv__DoubleArrayRequest_Response__init(msg: *mut DoubleArrayRequest_Response) -> bool;
    fn astribot_msgs__srv__DoubleArrayRequest_Response__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<DoubleArrayRequest_Response>, size: usize) -> bool;
    fn astribot_msgs__srv__DoubleArrayRequest_Response__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<DoubleArrayRequest_Response>);
    fn astribot_msgs__srv__DoubleArrayRequest_Response__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<DoubleArrayRequest_Response>, out_seq: *mut rosidl_runtime_rs::Sequence<DoubleArrayRequest_Response>) -> bool;
}

// Corresponds to astribot_msgs__srv__DoubleArrayRequest_Response
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct DoubleArrayRequest_Response {

    // This member is not documented.
    #[allow(missing_docs)]
    pub header: std_msgs::msg::rmw::Header,


    // This member is not documented.
    #[allow(missing_docs)]
    pub data: rosidl_runtime_rs::Sequence<f64>,

}



impl Default for DoubleArrayRequest_Response {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !astribot_msgs__srv__DoubleArrayRequest_Response__init(&mut msg as *mut _) {
        panic!("Call to astribot_msgs__srv__DoubleArrayRequest_Response__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for DoubleArrayRequest_Response {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { astribot_msgs__srv__DoubleArrayRequest_Response__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { astribot_msgs__srv__DoubleArrayRequest_Response__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { astribot_msgs__srv__DoubleArrayRequest_Response__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for DoubleArrayRequest_Response {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for DoubleArrayRequest_Response where Self: Sized {
  const TYPE_NAME: &'static str = "astribot_msgs/srv/DoubleArrayRequest_Response";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__astribot_msgs__srv__DoubleArrayRequest_Response() }
  }
}


#[link(name = "astribot_msgs__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__astribot_msgs__srv__LaunchRequestSrv_Request() -> *const std::ffi::c_void;
}

#[link(name = "astribot_msgs__rosidl_generator_c")]
extern "C" {
    fn astribot_msgs__srv__LaunchRequestSrv_Request__init(msg: *mut LaunchRequestSrv_Request) -> bool;
    fn astribot_msgs__srv__LaunchRequestSrv_Request__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<LaunchRequestSrv_Request>, size: usize) -> bool;
    fn astribot_msgs__srv__LaunchRequestSrv_Request__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<LaunchRequestSrv_Request>);
    fn astribot_msgs__srv__LaunchRequestSrv_Request__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<LaunchRequestSrv_Request>, out_seq: *mut rosidl_runtime_rs::Sequence<LaunchRequestSrv_Request>) -> bool;
}

// Corresponds to astribot_msgs__srv__LaunchRequestSrv_Request
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct LaunchRequestSrv_Request {

    // This member is not documented.
    #[allow(missing_docs)]
    pub request: super::super::msg::rmw::LaunchRequest,

}



impl Default for LaunchRequestSrv_Request {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !astribot_msgs__srv__LaunchRequestSrv_Request__init(&mut msg as *mut _) {
        panic!("Call to astribot_msgs__srv__LaunchRequestSrv_Request__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for LaunchRequestSrv_Request {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { astribot_msgs__srv__LaunchRequestSrv_Request__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { astribot_msgs__srv__LaunchRequestSrv_Request__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { astribot_msgs__srv__LaunchRequestSrv_Request__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for LaunchRequestSrv_Request {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for LaunchRequestSrv_Request where Self: Sized {
  const TYPE_NAME: &'static str = "astribot_msgs/srv/LaunchRequestSrv_Request";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__astribot_msgs__srv__LaunchRequestSrv_Request() }
  }
}


#[link(name = "astribot_msgs__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__astribot_msgs__srv__LaunchRequestSrv_Response() -> *const std::ffi::c_void;
}

#[link(name = "astribot_msgs__rosidl_generator_c")]
extern "C" {
    fn astribot_msgs__srv__LaunchRequestSrv_Response__init(msg: *mut LaunchRequestSrv_Response) -> bool;
    fn astribot_msgs__srv__LaunchRequestSrv_Response__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<LaunchRequestSrv_Response>, size: usize) -> bool;
    fn astribot_msgs__srv__LaunchRequestSrv_Response__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<LaunchRequestSrv_Response>);
    fn astribot_msgs__srv__LaunchRequestSrv_Response__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<LaunchRequestSrv_Response>, out_seq: *mut rosidl_runtime_rs::Sequence<LaunchRequestSrv_Response>) -> bool;
}

// Corresponds to astribot_msgs__srv__LaunchRequestSrv_Response
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct LaunchRequestSrv_Response {

    // This member is not documented.
    #[allow(missing_docs)]
    pub response: bool,


    // This member is not documented.
    #[allow(missing_docs)]
    pub message: rosidl_runtime_rs::String,

}



impl Default for LaunchRequestSrv_Response {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !astribot_msgs__srv__LaunchRequestSrv_Response__init(&mut msg as *mut _) {
        panic!("Call to astribot_msgs__srv__LaunchRequestSrv_Response__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for LaunchRequestSrv_Response {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { astribot_msgs__srv__LaunchRequestSrv_Response__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { astribot_msgs__srv__LaunchRequestSrv_Response__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { astribot_msgs__srv__LaunchRequestSrv_Response__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for LaunchRequestSrv_Response {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for LaunchRequestSrv_Response where Self: Sized {
  const TYPE_NAME: &'static str = "astribot_msgs/srv/LaunchRequestSrv_Response";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__astribot_msgs__srv__LaunchRequestSrv_Response() }
  }
}


#[link(name = "astribot_msgs__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__astribot_msgs__srv__RawRequest_Request() -> *const std::ffi::c_void;
}

#[link(name = "astribot_msgs__rosidl_generator_c")]
extern "C" {
    fn astribot_msgs__srv__RawRequest_Request__init(msg: *mut RawRequest_Request) -> bool;
    fn astribot_msgs__srv__RawRequest_Request__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<RawRequest_Request>, size: usize) -> bool;
    fn astribot_msgs__srv__RawRequest_Request__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<RawRequest_Request>);
    fn astribot_msgs__srv__RawRequest_Request__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<RawRequest_Request>, out_seq: *mut rosidl_runtime_rs::Sequence<RawRequest_Request>) -> bool;
}

// Corresponds to astribot_msgs__srv__RawRequest_Request
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct RawRequest_Request {

    // This member is not documented.
    #[allow(missing_docs)]
    pub request: rosidl_runtime_rs::String,

}



impl Default for RawRequest_Request {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !astribot_msgs__srv__RawRequest_Request__init(&mut msg as *mut _) {
        panic!("Call to astribot_msgs__srv__RawRequest_Request__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for RawRequest_Request {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { astribot_msgs__srv__RawRequest_Request__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { astribot_msgs__srv__RawRequest_Request__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { astribot_msgs__srv__RawRequest_Request__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for RawRequest_Request {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for RawRequest_Request where Self: Sized {
  const TYPE_NAME: &'static str = "astribot_msgs/srv/RawRequest_Request";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__astribot_msgs__srv__RawRequest_Request() }
  }
}


#[link(name = "astribot_msgs__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__astribot_msgs__srv__RawRequest_Response() -> *const std::ffi::c_void;
}

#[link(name = "astribot_msgs__rosidl_generator_c")]
extern "C" {
    fn astribot_msgs__srv__RawRequest_Response__init(msg: *mut RawRequest_Response) -> bool;
    fn astribot_msgs__srv__RawRequest_Response__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<RawRequest_Response>, size: usize) -> bool;
    fn astribot_msgs__srv__RawRequest_Response__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<RawRequest_Response>);
    fn astribot_msgs__srv__RawRequest_Response__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<RawRequest_Response>, out_seq: *mut rosidl_runtime_rs::Sequence<RawRequest_Response>) -> bool;
}

// Corresponds to astribot_msgs__srv__RawRequest_Response
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct RawRequest_Response {

    // This member is not documented.
    #[allow(missing_docs)]
    pub response: rosidl_runtime_rs::String,

}



impl Default for RawRequest_Response {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !astribot_msgs__srv__RawRequest_Response__init(&mut msg as *mut _) {
        panic!("Call to astribot_msgs__srv__RawRequest_Response__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for RawRequest_Response {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { astribot_msgs__srv__RawRequest_Response__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { astribot_msgs__srv__RawRequest_Response__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { astribot_msgs__srv__RawRequest_Response__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for RawRequest_Response {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for RawRequest_Response where Self: Sized {
  const TYPE_NAME: &'static str = "astribot_msgs/srv/RawRequest_Response";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__astribot_msgs__srv__RawRequest_Response() }
  }
}


#[link(name = "astribot_msgs__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__astribot_msgs__srv__RebootRequestService_Request() -> *const std::ffi::c_void;
}

#[link(name = "astribot_msgs__rosidl_generator_c")]
extern "C" {
    fn astribot_msgs__srv__RebootRequestService_Request__init(msg: *mut RebootRequestService_Request) -> bool;
    fn astribot_msgs__srv__RebootRequestService_Request__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<RebootRequestService_Request>, size: usize) -> bool;
    fn astribot_msgs__srv__RebootRequestService_Request__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<RebootRequestService_Request>);
    fn astribot_msgs__srv__RebootRequestService_Request__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<RebootRequestService_Request>, out_seq: *mut rosidl_runtime_rs::Sequence<RebootRequestService_Request>) -> bool;
}

// Corresponds to astribot_msgs__srv__RebootRequestService_Request
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct RebootRequestService_Request {

    // This member is not documented.
    #[allow(missing_docs)]
    pub structure_needs_at_least_one_member: u8,

}



impl Default for RebootRequestService_Request {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !astribot_msgs__srv__RebootRequestService_Request__init(&mut msg as *mut _) {
        panic!("Call to astribot_msgs__srv__RebootRequestService_Request__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for RebootRequestService_Request {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { astribot_msgs__srv__RebootRequestService_Request__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { astribot_msgs__srv__RebootRequestService_Request__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { astribot_msgs__srv__RebootRequestService_Request__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for RebootRequestService_Request {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for RebootRequestService_Request where Self: Sized {
  const TYPE_NAME: &'static str = "astribot_msgs/srv/RebootRequestService_Request";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__astribot_msgs__srv__RebootRequestService_Request() }
  }
}


#[link(name = "astribot_msgs__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__astribot_msgs__srv__RebootRequestService_Response() -> *const std::ffi::c_void;
}

#[link(name = "astribot_msgs__rosidl_generator_c")]
extern "C" {
    fn astribot_msgs__srv__RebootRequestService_Response__init(msg: *mut RebootRequestService_Response) -> bool;
    fn astribot_msgs__srv__RebootRequestService_Response__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<RebootRequestService_Response>, size: usize) -> bool;
    fn astribot_msgs__srv__RebootRequestService_Response__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<RebootRequestService_Response>);
    fn astribot_msgs__srv__RebootRequestService_Response__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<RebootRequestService_Response>, out_seq: *mut rosidl_runtime_rs::Sequence<RebootRequestService_Response>) -> bool;
}

// Corresponds to astribot_msgs__srv__RebootRequestService_Response
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct RebootRequestService_Response {

    // This member is not documented.
    #[allow(missing_docs)]
    pub response: bool,


    // This member is not documented.
    #[allow(missing_docs)]
    pub message: rosidl_runtime_rs::String,

}



impl Default for RebootRequestService_Response {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !astribot_msgs__srv__RebootRequestService_Response__init(&mut msg as *mut _) {
        panic!("Call to astribot_msgs__srv__RebootRequestService_Response__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for RebootRequestService_Response {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { astribot_msgs__srv__RebootRequestService_Response__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { astribot_msgs__srv__RebootRequestService_Response__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { astribot_msgs__srv__RebootRequestService_Response__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for RebootRequestService_Response {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for RebootRequestService_Response where Self: Sized {
  const TYPE_NAME: &'static str = "astribot_msgs/srv/RebootRequestService_Response";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__astribot_msgs__srv__RebootRequestService_Response() }
  }
}


#[link(name = "astribot_msgs__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__astribot_msgs__srv__StorageService_Request() -> *const std::ffi::c_void;
}

#[link(name = "astribot_msgs__rosidl_generator_c")]
extern "C" {
    fn astribot_msgs__srv__StorageService_Request__init(msg: *mut StorageService_Request) -> bool;
    fn astribot_msgs__srv__StorageService_Request__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<StorageService_Request>, size: usize) -> bool;
    fn astribot_msgs__srv__StorageService_Request__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<StorageService_Request>);
    fn astribot_msgs__srv__StorageService_Request__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<StorageService_Request>, out_seq: *mut rosidl_runtime_rs::Sequence<StorageService_Request>) -> bool;
}

// Corresponds to astribot_msgs__srv__StorageService_Request
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct StorageService_Request {

    // This member is not documented.
    #[allow(missing_docs)]
    pub request: super::super::msg::rmw::StorageRequest,

}



impl Default for StorageService_Request {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !astribot_msgs__srv__StorageService_Request__init(&mut msg as *mut _) {
        panic!("Call to astribot_msgs__srv__StorageService_Request__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for StorageService_Request {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { astribot_msgs__srv__StorageService_Request__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { astribot_msgs__srv__StorageService_Request__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { astribot_msgs__srv__StorageService_Request__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for StorageService_Request {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for StorageService_Request where Self: Sized {
  const TYPE_NAME: &'static str = "astribot_msgs/srv/StorageService_Request";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__astribot_msgs__srv__StorageService_Request() }
  }
}


#[link(name = "astribot_msgs__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__astribot_msgs__srv__StorageService_Response() -> *const std::ffi::c_void;
}

#[link(name = "astribot_msgs__rosidl_generator_c")]
extern "C" {
    fn astribot_msgs__srv__StorageService_Response__init(msg: *mut StorageService_Response) -> bool;
    fn astribot_msgs__srv__StorageService_Response__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<StorageService_Response>, size: usize) -> bool;
    fn astribot_msgs__srv__StorageService_Response__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<StorageService_Response>);
    fn astribot_msgs__srv__StorageService_Response__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<StorageService_Response>, out_seq: *mut rosidl_runtime_rs::Sequence<StorageService_Response>) -> bool;
}

// Corresponds to astribot_msgs__srv__StorageService_Response
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct StorageService_Response {

    // This member is not documented.
    #[allow(missing_docs)]
    pub response: super::super::msg::rmw::StorageReponse,

}



impl Default for StorageService_Response {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !astribot_msgs__srv__StorageService_Response__init(&mut msg as *mut _) {
        panic!("Call to astribot_msgs__srv__StorageService_Response__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for StorageService_Response {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { astribot_msgs__srv__StorageService_Response__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { astribot_msgs__srv__StorageService_Response__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { astribot_msgs__srv__StorageService_Response__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for StorageService_Response {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for StorageService_Response where Self: Sized {
  const TYPE_NAME: &'static str = "astribot_msgs/srv/StorageService_Response";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__astribot_msgs__srv__StorageService_Response() }
  }
}






#[link(name = "astribot_msgs__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_service_type_support_handle__astribot_msgs__srv__AstribotHeaderSrv() -> *const std::ffi::c_void;
}

// Corresponds to astribot_msgs__srv__AstribotHeaderSrv
#[allow(missing_docs, non_camel_case_types)]
pub struct AstribotHeaderSrv;

impl rosidl_runtime_rs::Service for AstribotHeaderSrv {
    type Request = AstribotHeaderSrv_Request;
    type Response = AstribotHeaderSrv_Response;

    fn get_type_support() -> *const std::ffi::c_void {
        // SAFETY: No preconditions for this function.
        unsafe { rosidl_typesupport_c__get_service_type_support_handle__astribot_msgs__srv__AstribotHeaderSrv() }
    }
}




#[link(name = "astribot_msgs__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_service_type_support_handle__astribot_msgs__srv__DoubleArrayRequest() -> *const std::ffi::c_void;
}

// Corresponds to astribot_msgs__srv__DoubleArrayRequest
#[allow(missing_docs, non_camel_case_types)]
pub struct DoubleArrayRequest;

impl rosidl_runtime_rs::Service for DoubleArrayRequest {
    type Request = DoubleArrayRequest_Request;
    type Response = DoubleArrayRequest_Response;

    fn get_type_support() -> *const std::ffi::c_void {
        // SAFETY: No preconditions for this function.
        unsafe { rosidl_typesupport_c__get_service_type_support_handle__astribot_msgs__srv__DoubleArrayRequest() }
    }
}




#[link(name = "astribot_msgs__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_service_type_support_handle__astribot_msgs__srv__LaunchRequestSrv() -> *const std::ffi::c_void;
}

// Corresponds to astribot_msgs__srv__LaunchRequestSrv
#[allow(missing_docs, non_camel_case_types)]
pub struct LaunchRequestSrv;

impl rosidl_runtime_rs::Service for LaunchRequestSrv {
    type Request = LaunchRequestSrv_Request;
    type Response = LaunchRequestSrv_Response;

    fn get_type_support() -> *const std::ffi::c_void {
        // SAFETY: No preconditions for this function.
        unsafe { rosidl_typesupport_c__get_service_type_support_handle__astribot_msgs__srv__LaunchRequestSrv() }
    }
}




#[link(name = "astribot_msgs__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_service_type_support_handle__astribot_msgs__srv__RawRequest() -> *const std::ffi::c_void;
}

// Corresponds to astribot_msgs__srv__RawRequest
#[allow(missing_docs, non_camel_case_types)]
pub struct RawRequest;

impl rosidl_runtime_rs::Service for RawRequest {
    type Request = RawRequest_Request;
    type Response = RawRequest_Response;

    fn get_type_support() -> *const std::ffi::c_void {
        // SAFETY: No preconditions for this function.
        unsafe { rosidl_typesupport_c__get_service_type_support_handle__astribot_msgs__srv__RawRequest() }
    }
}




#[link(name = "astribot_msgs__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_service_type_support_handle__astribot_msgs__srv__RebootRequestService() -> *const std::ffi::c_void;
}

// Corresponds to astribot_msgs__srv__RebootRequestService
#[allow(missing_docs, non_camel_case_types)]
pub struct RebootRequestService;

impl rosidl_runtime_rs::Service for RebootRequestService {
    type Request = RebootRequestService_Request;
    type Response = RebootRequestService_Response;

    fn get_type_support() -> *const std::ffi::c_void {
        // SAFETY: No preconditions for this function.
        unsafe { rosidl_typesupport_c__get_service_type_support_handle__astribot_msgs__srv__RebootRequestService() }
    }
}




#[link(name = "astribot_msgs__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_service_type_support_handle__astribot_msgs__srv__StorageService() -> *const std::ffi::c_void;
}

// Corresponds to astribot_msgs__srv__StorageService
#[allow(missing_docs, non_camel_case_types)]
pub struct StorageService;

impl rosidl_runtime_rs::Service for StorageService {
    type Request = StorageService_Request;
    type Response = StorageService_Response;

    fn get_type_support() -> *const std::ffi::c_void {
        // SAFETY: No preconditions for this function.
        unsafe { rosidl_typesupport_c__get_service_type_support_handle__astribot_msgs__srv__StorageService() }
    }
}


