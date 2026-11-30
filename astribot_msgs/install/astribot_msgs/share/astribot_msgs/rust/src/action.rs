
#[cfg(feature = "serde")]
use serde::{Deserialize, Serialize};



// Corresponds to astribot_msgs__action__Storage_Goal

// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct Storage_Goal {
    /// list of topics need to record
    pub topic_list: std::string::String,

    /// 0 表示采用数采模式并发送需要录制的话题
    /// 1 表示触发数采
    /// 2 表示采用快照模式并发送需要录制的话题
    /// 3 表示触发快照
    pub storage_type: i32,

    /// 触发时间
    pub trigger_time: i64,

    /// 最终数据归档的目标文件夹
    pub archive_path: std::string::String,

}



impl Default for Storage_Goal {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::action::rmw::Storage_Goal::default())
  }
}

impl rosidl_runtime_rs::Message for Storage_Goal {
  type RmwMsg = super::action::rmw::Storage_Goal;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        topic_list: msg.topic_list.as_str().into(),
        storage_type: msg.storage_type,
        trigger_time: msg.trigger_time,
        archive_path: msg.archive_path.as_str().into(),
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        topic_list: msg.topic_list.as_str().into(),
      storage_type: msg.storage_type,
      trigger_time: msg.trigger_time,
        archive_path: msg.archive_path.as_str().into(),
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      topic_list: msg.topic_list.to_string(),
      storage_type: msg.storage_type,
      trigger_time: msg.trigger_time,
      archive_path: msg.archive_path.to_string(),
    }
  }
}


// Corresponds to astribot_msgs__action__Storage_Result

// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct Storage_Result {

    // This member is not documented.
    #[allow(missing_docs)]
    pub dir_path: std::string::String,


    // This member is not documented.
    #[allow(missing_docs)]
    pub miss_topic_list: std::string::String,

}



impl Default for Storage_Result {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::action::rmw::Storage_Result::default())
  }
}

impl rosidl_runtime_rs::Message for Storage_Result {
  type RmwMsg = super::action::rmw::Storage_Result;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        dir_path: msg.dir_path.as_str().into(),
        miss_topic_list: msg.miss_topic_list.as_str().into(),
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        dir_path: msg.dir_path.as_str().into(),
        miss_topic_list: msg.miss_topic_list.as_str().into(),
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      dir_path: msg.dir_path.to_string(),
      miss_topic_list: msg.miss_topic_list.to_string(),
    }
  }
}


// Corresponds to astribot_msgs__action__Storage_Feedback

// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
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
    pub miss_topic_list: std::string::String,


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
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::action::rmw::Storage_Feedback::default())
  }
}

impl rosidl_runtime_rs::Message for Storage_Feedback {
  type RmwMsg = super::action::rmw::Storage_Feedback;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        seconds: msg.seconds,
        disk_space: msg.disk_space,
        miss_topic_list: msg.miss_topic_list.as_str().into(),
        status: msg.status,
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
      seconds: msg.seconds,
      disk_space: msg.disk_space,
        miss_topic_list: msg.miss_topic_list.as_str().into(),
      status: msg.status,
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      seconds: msg.seconds,
      disk_space: msg.disk_space,
      miss_topic_list: msg.miss_topic_list.to_string(),
      status: msg.status,
    }
  }
}


// Corresponds to astribot_msgs__action__Storage_FeedbackMessage

// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct Storage_FeedbackMessage {

    // This member is not documented.
    #[allow(missing_docs)]
    pub goal_id: unique_identifier_msgs::msg::UUID,


    // This member is not documented.
    #[allow(missing_docs)]
    pub feedback: super::action::Storage_Feedback,

}



impl Default for Storage_FeedbackMessage {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::action::rmw::Storage_FeedbackMessage::default())
  }
}

impl rosidl_runtime_rs::Message for Storage_FeedbackMessage {
  type RmwMsg = super::action::rmw::Storage_FeedbackMessage;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        goal_id: unique_identifier_msgs::msg::UUID::into_rmw_message(std::borrow::Cow::Owned(msg.goal_id)).into_owned(),
        feedback: super::action::Storage_Feedback::into_rmw_message(std::borrow::Cow::Owned(msg.feedback)).into_owned(),
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        goal_id: unique_identifier_msgs::msg::UUID::into_rmw_message(std::borrow::Cow::Borrowed(&msg.goal_id)).into_owned(),
        feedback: super::action::Storage_Feedback::into_rmw_message(std::borrow::Cow::Borrowed(&msg.feedback)).into_owned(),
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      goal_id: unique_identifier_msgs::msg::UUID::from_rmw_message(msg.goal_id),
      feedback: super::action::Storage_Feedback::from_rmw_message(msg.feedback),
    }
  }
}






// Corresponds to astribot_msgs__action__Storage_SendGoal_Request

// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct Storage_SendGoal_Request {

    // This member is not documented.
    #[allow(missing_docs)]
    pub goal_id: unique_identifier_msgs::msg::UUID,


    // This member is not documented.
    #[allow(missing_docs)]
    pub goal: super::action::Storage_Goal,

}



impl Default for Storage_SendGoal_Request {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::action::rmw::Storage_SendGoal_Request::default())
  }
}

impl rosidl_runtime_rs::Message for Storage_SendGoal_Request {
  type RmwMsg = super::action::rmw::Storage_SendGoal_Request;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        goal_id: unique_identifier_msgs::msg::UUID::into_rmw_message(std::borrow::Cow::Owned(msg.goal_id)).into_owned(),
        goal: super::action::Storage_Goal::into_rmw_message(std::borrow::Cow::Owned(msg.goal)).into_owned(),
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        goal_id: unique_identifier_msgs::msg::UUID::into_rmw_message(std::borrow::Cow::Borrowed(&msg.goal_id)).into_owned(),
        goal: super::action::Storage_Goal::into_rmw_message(std::borrow::Cow::Borrowed(&msg.goal)).into_owned(),
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      goal_id: unique_identifier_msgs::msg::UUID::from_rmw_message(msg.goal_id),
      goal: super::action::Storage_Goal::from_rmw_message(msg.goal),
    }
  }
}


// Corresponds to astribot_msgs__action__Storage_SendGoal_Response

// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct Storage_SendGoal_Response {

    // This member is not documented.
    #[allow(missing_docs)]
    pub accepted: bool,


    // This member is not documented.
    #[allow(missing_docs)]
    pub stamp: builtin_interfaces::msg::Time,

}



impl Default for Storage_SendGoal_Response {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::action::rmw::Storage_SendGoal_Response::default())
  }
}

impl rosidl_runtime_rs::Message for Storage_SendGoal_Response {
  type RmwMsg = super::action::rmw::Storage_SendGoal_Response;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        accepted: msg.accepted,
        stamp: builtin_interfaces::msg::Time::into_rmw_message(std::borrow::Cow::Owned(msg.stamp)).into_owned(),
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
      accepted: msg.accepted,
        stamp: builtin_interfaces::msg::Time::into_rmw_message(std::borrow::Cow::Borrowed(&msg.stamp)).into_owned(),
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      accepted: msg.accepted,
      stamp: builtin_interfaces::msg::Time::from_rmw_message(msg.stamp),
    }
  }
}


// Corresponds to astribot_msgs__action__Storage_GetResult_Request

// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct Storage_GetResult_Request {

    // This member is not documented.
    #[allow(missing_docs)]
    pub goal_id: unique_identifier_msgs::msg::UUID,

}



impl Default for Storage_GetResult_Request {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::action::rmw::Storage_GetResult_Request::default())
  }
}

impl rosidl_runtime_rs::Message for Storage_GetResult_Request {
  type RmwMsg = super::action::rmw::Storage_GetResult_Request;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        goal_id: unique_identifier_msgs::msg::UUID::into_rmw_message(std::borrow::Cow::Owned(msg.goal_id)).into_owned(),
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        goal_id: unique_identifier_msgs::msg::UUID::into_rmw_message(std::borrow::Cow::Borrowed(&msg.goal_id)).into_owned(),
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      goal_id: unique_identifier_msgs::msg::UUID::from_rmw_message(msg.goal_id),
    }
  }
}


// Corresponds to astribot_msgs__action__Storage_GetResult_Response

// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct Storage_GetResult_Response {

    // This member is not documented.
    #[allow(missing_docs)]
    pub status: i8,


    // This member is not documented.
    #[allow(missing_docs)]
    pub result: super::action::Storage_Result,

}



impl Default for Storage_GetResult_Response {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::action::rmw::Storage_GetResult_Response::default())
  }
}

impl rosidl_runtime_rs::Message for Storage_GetResult_Response {
  type RmwMsg = super::action::rmw::Storage_GetResult_Response;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        status: msg.status,
        result: super::action::Storage_Result::into_rmw_message(std::borrow::Cow::Owned(msg.result)).into_owned(),
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
      status: msg.status,
        result: super::action::Storage_Result::into_rmw_message(std::borrow::Cow::Borrowed(&msg.result)).into_owned(),
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      status: msg.status,
      result: super::action::Storage_Result::from_rmw_message(msg.result),
    }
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






#[link(name = "astribot_msgs__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_action_type_support_handle__astribot_msgs__action__Storage() -> *const std::ffi::c_void;
}

// Corresponds to astribot_msgs__action__Storage
#[allow(missing_docs, non_camel_case_types)]
pub struct Storage;

impl rosidl_runtime_rs::Action for Storage {
  // --- Associated types for client library users ---
  /// The goal message defined in the action definition.
  type Goal = Storage_Goal;

  /// The result message defined in the action definition.
  type Result = Storage_Result;

  /// The feedback message defined in the action definition.
  type Feedback = Storage_Feedback;

  // --- Associated types for client library implementation ---
  /// The feedback message with generic fields which wraps the feedback message.
  type FeedbackMessage = super::action::Storage_FeedbackMessage;

  /// The send_goal service using a wrapped version of the goal message as a request.
  type SendGoalService = super::action::Storage_SendGoal;

  /// The generic service to cancel a goal.
  type CancelGoalService = action_msgs::srv::rmw::CancelGoal;

  /// The get_result service using a wrapped version of the result message as a response.
  type GetResultService = super::action::Storage_GetResult;

  // --- Methods for client library implementation ---
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_action_type_support_handle__astribot_msgs__action__Storage() }
  }

  fn create_goal_request(
    goal_id: &[u8; 16],
    goal: super::action::rmw::Storage_Goal,
  ) -> super::action::rmw::Storage_SendGoal_Request {
   super::action::rmw::Storage_SendGoal_Request {
      goal_id: unique_identifier_msgs::msg::rmw::UUID { uuid: *goal_id },
      goal,
    }
  }

  fn split_goal_request(
    request: super::action::rmw::Storage_SendGoal_Request,
  ) -> (
    [u8; 16],
   super::action::rmw::Storage_Goal,
  ) {
    (request.goal_id.uuid, request.goal)
  }

  fn create_goal_response(
    accepted: bool,
    stamp: (i32, u32),
  ) -> super::action::rmw::Storage_SendGoal_Response {
   super::action::rmw::Storage_SendGoal_Response {
      accepted,
      stamp: builtin_interfaces::msg::rmw::Time {
        sec: stamp.0,
        nanosec: stamp.1,
      },
    }
  }

  fn get_goal_response_accepted(
    response: &super::action::rmw::Storage_SendGoal_Response,
  ) -> bool {
    response.accepted
  }

  fn get_goal_response_stamp(
    response: &super::action::rmw::Storage_SendGoal_Response,
  ) -> (i32, u32) {
    (response.stamp.sec, response.stamp.nanosec)
  }

  fn create_feedback_message(
    goal_id: &[u8; 16],
    feedback: super::action::rmw::Storage_Feedback,
  ) -> super::action::rmw::Storage_FeedbackMessage {
    let mut message = super::action::rmw::Storage_FeedbackMessage::default();
    message.goal_id.uuid = *goal_id;
    message.feedback = feedback;
    message
  }

  fn split_feedback_message(
    feedback: super::action::rmw::Storage_FeedbackMessage,
  ) -> (
    [u8; 16],
   super::action::rmw::Storage_Feedback,
  ) {
    (feedback.goal_id.uuid, feedback.feedback)
  }

  fn create_result_request(
    goal_id: &[u8; 16],
  ) -> super::action::rmw::Storage_GetResult_Request {
   super::action::rmw::Storage_GetResult_Request {
      goal_id: unique_identifier_msgs::msg::rmw::UUID { uuid: *goal_id },
    }
  }

  fn get_result_request_uuid(
    request: &super::action::rmw::Storage_GetResult_Request,
  ) -> &[u8; 16] {
    &request.goal_id.uuid
  }

  fn create_result_response(
    status: i8,
    result: super::action::rmw::Storage_Result,
  ) -> super::action::rmw::Storage_GetResult_Response {
   super::action::rmw::Storage_GetResult_Response {
      status,
      result,
    }
  }

  fn split_result_response(
    response: super::action::rmw::Storage_GetResult_Response
  ) -> (
    i8,
   super::action::rmw::Storage_Result,
  ) {
    (response.status, response.result)
  }
}


