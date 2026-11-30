#[cfg(feature = "serde")]
use serde::{Deserialize, Serialize};




// Corresponds to astribot_msgs__srv__AstribotHeaderSrv_Request

// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct AstribotHeaderSrv_Request {

    // This member is not documented.
    #[allow(missing_docs)]
    pub header: super::msg::AstribotHeader,

}



impl Default for AstribotHeaderSrv_Request {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::srv::rmw::AstribotHeaderSrv_Request::default())
  }
}

impl rosidl_runtime_rs::Message for AstribotHeaderSrv_Request {
  type RmwMsg = super::srv::rmw::AstribotHeaderSrv_Request;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        header: super::msg::AstribotHeader::into_rmw_message(std::borrow::Cow::Owned(msg.header)).into_owned(),
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        header: super::msg::AstribotHeader::into_rmw_message(std::borrow::Cow::Borrowed(&msg.header)).into_owned(),
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      header: super::msg::AstribotHeader::from_rmw_message(msg.header),
    }
  }
}


// Corresponds to astribot_msgs__srv__AstribotHeaderSrv_Response

// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct AstribotHeaderSrv_Response {

    // This member is not documented.
    #[allow(missing_docs)]
    pub header: super::msg::AstribotHeader,

}



impl Default for AstribotHeaderSrv_Response {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::srv::rmw::AstribotHeaderSrv_Response::default())
  }
}

impl rosidl_runtime_rs::Message for AstribotHeaderSrv_Response {
  type RmwMsg = super::srv::rmw::AstribotHeaderSrv_Response;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        header: super::msg::AstribotHeader::into_rmw_message(std::borrow::Cow::Owned(msg.header)).into_owned(),
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        header: super::msg::AstribotHeader::into_rmw_message(std::borrow::Cow::Borrowed(&msg.header)).into_owned(),
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      header: super::msg::AstribotHeader::from_rmw_message(msg.header),
    }
  }
}


// Corresponds to astribot_msgs__srv__DoubleArrayRequest_Request

// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct DoubleArrayRequest_Request {

    // This member is not documented.
    #[allow(missing_docs)]
    pub header: std_msgs::msg::Header,


    // This member is not documented.
    #[allow(missing_docs)]
    pub data: Vec<f64>,

}



impl Default for DoubleArrayRequest_Request {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::srv::rmw::DoubleArrayRequest_Request::default())
  }
}

impl rosidl_runtime_rs::Message for DoubleArrayRequest_Request {
  type RmwMsg = super::srv::rmw::DoubleArrayRequest_Request;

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


// Corresponds to astribot_msgs__srv__DoubleArrayRequest_Response

// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct DoubleArrayRequest_Response {

    // This member is not documented.
    #[allow(missing_docs)]
    pub header: std_msgs::msg::Header,


    // This member is not documented.
    #[allow(missing_docs)]
    pub data: Vec<f64>,

}



impl Default for DoubleArrayRequest_Response {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::srv::rmw::DoubleArrayRequest_Response::default())
  }
}

impl rosidl_runtime_rs::Message for DoubleArrayRequest_Response {
  type RmwMsg = super::srv::rmw::DoubleArrayRequest_Response;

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


// Corresponds to astribot_msgs__srv__LaunchRequestSrv_Request

// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct LaunchRequestSrv_Request {

    // This member is not documented.
    #[allow(missing_docs)]
    pub request: super::msg::LaunchRequest,

}



impl Default for LaunchRequestSrv_Request {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::srv::rmw::LaunchRequestSrv_Request::default())
  }
}

impl rosidl_runtime_rs::Message for LaunchRequestSrv_Request {
  type RmwMsg = super::srv::rmw::LaunchRequestSrv_Request;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        request: super::msg::LaunchRequest::into_rmw_message(std::borrow::Cow::Owned(msg.request)).into_owned(),
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        request: super::msg::LaunchRequest::into_rmw_message(std::borrow::Cow::Borrowed(&msg.request)).into_owned(),
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      request: super::msg::LaunchRequest::from_rmw_message(msg.request),
    }
  }
}


// Corresponds to astribot_msgs__srv__LaunchRequestSrv_Response

// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct LaunchRequestSrv_Response {

    // This member is not documented.
    #[allow(missing_docs)]
    pub response: bool,


    // This member is not documented.
    #[allow(missing_docs)]
    pub message: std::string::String,

}



impl Default for LaunchRequestSrv_Response {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::srv::rmw::LaunchRequestSrv_Response::default())
  }
}

impl rosidl_runtime_rs::Message for LaunchRequestSrv_Response {
  type RmwMsg = super::srv::rmw::LaunchRequestSrv_Response;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        response: msg.response,
        message: msg.message.as_str().into(),
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
      response: msg.response,
        message: msg.message.as_str().into(),
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      response: msg.response,
      message: msg.message.to_string(),
    }
  }
}


// Corresponds to astribot_msgs__srv__RawRequest_Request

// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct RawRequest_Request {

    // This member is not documented.
    #[allow(missing_docs)]
    pub request: std::string::String,

}



impl Default for RawRequest_Request {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::srv::rmw::RawRequest_Request::default())
  }
}

impl rosidl_runtime_rs::Message for RawRequest_Request {
  type RmwMsg = super::srv::rmw::RawRequest_Request;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        request: msg.request.as_str().into(),
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        request: msg.request.as_str().into(),
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      request: msg.request.to_string(),
    }
  }
}


// Corresponds to astribot_msgs__srv__RawRequest_Response

// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct RawRequest_Response {

    // This member is not documented.
    #[allow(missing_docs)]
    pub response: std::string::String,

}



impl Default for RawRequest_Response {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::srv::rmw::RawRequest_Response::default())
  }
}

impl rosidl_runtime_rs::Message for RawRequest_Response {
  type RmwMsg = super::srv::rmw::RawRequest_Response;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        response: msg.response.as_str().into(),
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        response: msg.response.as_str().into(),
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      response: msg.response.to_string(),
    }
  }
}


// Corresponds to astribot_msgs__srv__RebootRequestService_Request

// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct RebootRequestService_Request {

    // This member is not documented.
    #[allow(missing_docs)]
    pub structure_needs_at_least_one_member: u8,

}



impl Default for RebootRequestService_Request {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::srv::rmw::RebootRequestService_Request::default())
  }
}

impl rosidl_runtime_rs::Message for RebootRequestService_Request {
  type RmwMsg = super::srv::rmw::RebootRequestService_Request;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        structure_needs_at_least_one_member: msg.structure_needs_at_least_one_member,
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
      structure_needs_at_least_one_member: msg.structure_needs_at_least_one_member,
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      structure_needs_at_least_one_member: msg.structure_needs_at_least_one_member,
    }
  }
}


// Corresponds to astribot_msgs__srv__RebootRequestService_Response

// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct RebootRequestService_Response {

    // This member is not documented.
    #[allow(missing_docs)]
    pub response: bool,


    // This member is not documented.
    #[allow(missing_docs)]
    pub message: std::string::String,

}



impl Default for RebootRequestService_Response {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::srv::rmw::RebootRequestService_Response::default())
  }
}

impl rosidl_runtime_rs::Message for RebootRequestService_Response {
  type RmwMsg = super::srv::rmw::RebootRequestService_Response;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        response: msg.response,
        message: msg.message.as_str().into(),
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
      response: msg.response,
        message: msg.message.as_str().into(),
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      response: msg.response,
      message: msg.message.to_string(),
    }
  }
}


// Corresponds to astribot_msgs__srv__StorageService_Request

// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct StorageService_Request {

    // This member is not documented.
    #[allow(missing_docs)]
    pub request: super::msg::StorageRequest,

}



impl Default for StorageService_Request {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::srv::rmw::StorageService_Request::default())
  }
}

impl rosidl_runtime_rs::Message for StorageService_Request {
  type RmwMsg = super::srv::rmw::StorageService_Request;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        request: super::msg::StorageRequest::into_rmw_message(std::borrow::Cow::Owned(msg.request)).into_owned(),
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        request: super::msg::StorageRequest::into_rmw_message(std::borrow::Cow::Borrowed(&msg.request)).into_owned(),
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      request: super::msg::StorageRequest::from_rmw_message(msg.request),
    }
  }
}


// Corresponds to astribot_msgs__srv__StorageService_Response

// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct StorageService_Response {

    // This member is not documented.
    #[allow(missing_docs)]
    pub response: super::msg::StorageReponse,

}



impl Default for StorageService_Response {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::srv::rmw::StorageService_Response::default())
  }
}

impl rosidl_runtime_rs::Message for StorageService_Response {
  type RmwMsg = super::srv::rmw::StorageService_Response;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        response: super::msg::StorageReponse::into_rmw_message(std::borrow::Cow::Owned(msg.response)).into_owned(),
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        response: super::msg::StorageReponse::into_rmw_message(std::borrow::Cow::Borrowed(&msg.response)).into_owned(),
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      response: super::msg::StorageReponse::from_rmw_message(msg.response),
    }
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


