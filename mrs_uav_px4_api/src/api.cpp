/* includes //{ */

#include <rclcpp/rclcpp.hpp>

#include <mrs_uav_hw_api/api.h>

#include <std_srvs/srv/trigger.hpp>

/* #include <mrs_modules_msgs/Bestpos.h> */

#include <nav_msgs/msg/odometry.hpp>

#include <mrs_lib/param_loader.h>
#include <mrs_lib/attitude_converter.h>
#include <mrs_lib/mutex.h>
#include <mrs_lib/publisher_handler.h>
#include <mrs_lib/subscriber_handler.h>
#include <mrs_lib/service_client_handler.h>
#include <mrs_lib/gps_conversions.h>
#include <mrs_lib/geometry/cyclic.h>
#include <mrs_lib/geometry/misc.h>
#include <mrs_lib/errorgraph/error_publisher.h>

#include <std_msgs/msg/float64.hpp>
#include <std_msgs/msg/u_int8.hpp>

#include <geometry_msgs/msg/quaternion_stamped.hpp>

#include <mavros_msgs/msg/attitude_target.hpp>
#include <mavros_msgs/srv/command_long.hpp>
#include <mavros_msgs/srv/set_mode.hpp>
#include <mavros_msgs/msg/state.hpp>
#include <mavros_msgs/msg/extended_state.hpp>
#include <mavros_msgs/msg/rc_in.hpp>
#include <mavros_msgs/msg/altitude.hpp>
#include <mavros_msgs/msg/actuator_control.hpp>
#include <mavros_msgs/msg/gpsraw.hpp>

#include <algorithm>
#include <atomic>
#include <functional>
#include <optional>
#include <string>
#include <vector>
//}

/* defines //{ */

#define PWM_MIDDLE 1500
#define PWM_MIN 1000
#define PWM_MAX 2000
#define PWM_DEADBAND 200
#define PWM_RANGE PWM_MAX - PWM_MIN
#define RAD2DEG(x) ((x) * 180.0 / M_PI)
#define DEG2RAD(x) ((x) * M_PI / 180.0)

//}

/* typedefs //{ */

#if USE_ROS_TIMER == 1
typedef mrs_lib::ROSTimer TimerType;
#else
typedef mrs_lib::ThreadTimer TimerType;
#endif

//}

namespace mrs_uav_px4_api
{

/* class MrsUavPx4Api //{ */

class MrsUavPx4Api : public mrs_uav_hw_api::MrsUavHwApi {

public:
  ~MrsUavPx4Api(){};

  void initialize(const rclcpp::Node::SharedPtr &node, std::shared_ptr<mrs_uav_hw_api::CommonHandlers_t> common_handlers);

  void destroy();

  rclcpp::Node::SharedPtr  node_;
  rclcpp::Clock::SharedPtr clock_;

  rclcpp::CallbackGroup::SharedPtr cbkgrp_subs_;
  rclcpp::CallbackGroup::SharedPtr cbkgrp_sc_;
  rclcpp::CallbackGroup::SharedPtr cbkgrp_timers_;

  // | --------------------- status methods --------------------- |

  mrs_msgs::msg::HwApiStatus       getStatus();
  mrs_msgs::msg::HwApiCapabilities getCapabilities();

  // | --------------------- topic callbacks -------------------- |

  bool callbackActuatorCmd(const mrs_msgs::msg::HwApiActuatorCmd::ConstSharedPtr msg);
  bool callbackControlGroupCmd(const mrs_msgs::msg::HwApiControlGroupCmd::ConstSharedPtr msg);
  bool callbackAttitudeRateCmd(const mrs_msgs::msg::HwApiAttitudeRateCmd::ConstSharedPtr msg);
  bool callbackAttitudeCmd(const mrs_msgs::msg::HwApiAttitudeCmd::ConstSharedPtr msg);
  bool callbackAccelerationHdgRateCmd(const mrs_msgs::msg::HwApiAccelerationHdgRateCmd::ConstSharedPtr msg);
  bool callbackAccelerationHdgCmd(const mrs_msgs::msg::HwApiAccelerationHdgCmd::ConstSharedPtr msg);
  bool callbackVelocityHdgRateCmd(const mrs_msgs::msg::HwApiVelocityHdgRateCmd::ConstSharedPtr msg);
  bool callbackVelocityHdgCmd(const mrs_msgs::msg::HwApiVelocityHdgCmd::ConstSharedPtr msg);
  bool callbackPositionCmd(const mrs_msgs::msg::HwApiPositionCmd::ConstSharedPtr msg);

  void callbackTrackerCmd(const mrs_msgs::msg::TrackerCommand::ConstSharedPtr msg);

  // | -------------------- service callbacks ------------------- |

  std::tuple<bool, std::string> callbackArming(const bool &request);
  std::tuple<bool, std::string> callbackOffboard(void);

private:
  std::atomic<bool> is_initialized_ = false;

  // | -------------------- errorgraph ------------------- |
  enum class error_type_t : uint16_t
  {
    not_receiving_mavros_state,
    not_receiving_outputs,
    no_mavros_subscriber,
  };

  std::shared_ptr<mrs_lib::errorgraph::ErrorPublisher> error_publisher_;

  std::shared_ptr<mrs_uav_hw_api::CommonHandlers_t> common_handlers_;

  rclcpp::Time last_mavros_state_time_;
  std::mutex   mutex_last_mavros_state_time_;

  // | ----------------------- parameters ----------------------- |

  mrs_msgs::msg::HwApiCapabilities _capabilities_;

  std::string _uav_name_;
  std::string _body_frame_name_;
  std::string _world_frame_name_;

  double           _mavros_state_timeout_;
  double           _mavros_state_warning_delay_;
  rclcpp::Duration _topic_timeout_default_       = rclcpp::Duration(0, 0);
  rclcpp::Duration _topic_timeout_battery_state_ = rclcpp::Duration(0, 0);

  bool _simulation_;

  double      _sim_rtk_utm_x_;
  double      _sim_rtk_utm_y_;
  std::string _sim_rtk_utm_zone_;
  double      _sim_rtk_amsl_;

  double _ref_sin_lat;
  double _ref_cos_lat;
  double _ref_lat;
  double _ref_lon;
  double _ref_utm_x;
  double _ref_utm_y;
  bool   _ref_latlon_init = false;

  // | --------------------- service clients -------------------- |

  mrs_lib::ServiceClientHandler<mavros_msgs::srv::CommandLong> sch_mavros_command_long_;
  mrs_lib::ServiceClientHandler<mavros_msgs::srv::SetMode>     sch_mavros_mode_;

  // | ----------------------- subscribers ---------------------- |

  mrs_lib::SubscriberHandler<nav_msgs::msg::Odometry>         sh_ground_truth_;
  mrs_lib::SubscriberHandler<mavros_msgs::msg::State>         sh_mavros_state_;
  mrs_lib::SubscriberHandler<mavros_msgs::msg::ExtendedState> sh_mavros_extended_state_;
  mrs_lib::SubscriberHandler<nav_msgs::msg::Odometry>         sh_mavros_odometry_local_;
  mrs_lib::SubscriberHandler<nav_msgs::msg::Odometry>         sh_mavros_odometry_in_;
  mrs_lib::SubscriberHandler<sensor_msgs::msg::NavSatFix>     sh_mavros_gps_;
  mrs_lib::SubscriberHandler<sensor_msgs::msg::Range>         sh_mavros_distance_sensor_;
  mrs_lib::SubscriberHandler<sensor_msgs::msg::Imu>           sh_mavros_imu_;
  mrs_lib::SubscriberHandler<std_msgs::msg::Float64>          sh_mavros_magnetometer_heading_;
  mrs_lib::SubscriberHandler<sensor_msgs::msg::MagneticField> sh_mavros_magnetic_field_;
  mrs_lib::SubscriberHandler<mavros_msgs::msg::RCIn>          sh_mavros_rc_;
  mrs_lib::SubscriberHandler<mavros_msgs::msg::Altitude>      sh_mavros_altitude_;
  mrs_lib::SubscriberHandler<mavros_msgs::msg::GPSRAW>        sh_gps_status_raw_;
  mrs_lib::SubscriberHandler<sensor_msgs::msg::BatteryState>  sh_mavros_battery_;
  /* mrs_lib::SubscriberHandler<mrs_modules_msgs::msg::Bestpos> sh_rtk_; */

  void callbackGroundTruth(const nav_msgs::msg::Odometry::ConstSharedPtr msg);
  void callbackMavrosState(const mavros_msgs::msg::State::ConstSharedPtr msg);
  void callbackOdometryLocal(const nav_msgs::msg::Odometry::ConstSharedPtr msg);
  void callbackOdometryIn(const nav_msgs::msg::Odometry::ConstSharedPtr msg);
  void callbackNavsatFix(const sensor_msgs::msg::NavSatFix::ConstSharedPtr msg);
  void callbackDistanceSensor(const sensor_msgs::msg::Range::ConstSharedPtr msg);
  void callbackImu(const sensor_msgs::msg::Imu::ConstSharedPtr msg);
  void callbackMagnetometer(const std_msgs::msg::Float64::ConstSharedPtr msg);
  void callbackMagneticField(const sensor_msgs::msg::MagneticField::ConstSharedPtr msg);
  void callbackRC(const mavros_msgs::msg::RCIn::ConstSharedPtr msg);
  void callbackAltitude(const mavros_msgs::msg::Altitude::ConstSharedPtr msg);
  void callbackGpsStatusRaw(const mavros_msgs::msg::GPSRAW::ConstSharedPtr msg);
  void callbackBattery(const sensor_msgs::msg::BatteryState::ConstSharedPtr msg);
  /* void                                                 callbackRTK(const mrs_modules_msgs::msg::Bestpos::ConstSharedPtr msg); */

  void initSubscribers();
  void initPublishers();

  void timeoutMavrosState(void);
  void checkOutputs(void);
  void checkInputs(void);

  uint8_t airborne(const bool connected);

  double RCChannelToRange(const double &rc_value);

  geometry_msgs::msg::Point px4LocalToUtm(const geometry_msgs::msg::Point &px4_position);

  // | ----------------------- publishers ----------------------- |

  mrs_lib::PublisherHandler<mavros_msgs::msg::AttitudeTarget>  ph_mavros_attitude_target_;
  mrs_lib::PublisherHandler<mavros_msgs::msg::ActuatorControl> ph_mavros_actuator_control_;

  // | ------------------------- timers ------------------------- |

  std::shared_ptr<TimerType> timer_main_;

  void timerMain();

  // | ------------------------ variables ----------------------- |

  std::atomic<bool> offboard_ = false;
  std::string       mode_;
  std::atomic<bool> armed_     = false;
  std::atomic<bool> connected_ = false;
  rclcpp::Time      connected_since_; // guarded by mutex_status_
  std::mutex        mutex_status_;

  std::mutex                     mutex_orientation_;
  geometry_msgs::msg::Quaternion orientation_;
  std::mutex                     mutex_angular_velocity_;
  geometry_msgs::msg::Vector3    angular_velocity_;

  // the source topics of the requested outputs, checked by checkOutputs() and reported to the errorgraph together
  struct checked_topic_t
  {
    std::string                                  name;
    std::function<std::optional<rclcpp::Time>()> last_msg_time; // empty before the first message
    bool                                         from_fcu;      // checked only while the FCU is connected
    rclcpp::Duration                             timeout;
  };

  std::vector<checked_topic_t> checked_topics_;
  rclcpp::Time                 topics_since_; // the first valid time of the main timer, the reference for the topics without a message

  // the last Mavros state when the input lost its subscriber, used only by checkInputs()
  std::optional<rclcpp::Time> attitude_no_subscriber_since_;
  std::optional<rclcpp::Time> actuator_control_no_subscriber_since_;

  template <class SubscriberHandler_T>
  void addCheckedTopic(SubscriberHandler_T &subscriber_handler, const bool from_fcu, const rclcpp::Duration &timeout) {
    checked_topics_.push_back({subscriber_handler.topicName(),
                               [&subscriber_handler]() -> std::optional<rclcpp::Time> {
                                 return subscriber_handler.hasMsg() ? std::optional(subscriber_handler.lastMsgTime()) : std::nullopt;
                               },
                               from_fcu, timeout});
  }

  template <class SubscriberHandler_T>
  void addCheckedTopic(SubscriberHandler_T &subscriber_handler, const bool from_fcu) {
    addCheckedTopic(subscriber_handler, from_fcu, _topic_timeout_default_);
  }
};

//}

// --------------------------------------------------------------
// |                   controller's interface                   |
// --------------------------------------------------------------

/* initialize() //{ */

void MrsUavPx4Api::initialize(const rclcpp::Node::SharedPtr &node, std::shared_ptr<mrs_uav_hw_api::CommonHandlers_t> common_handlers) {

  node_            = node;
  clock_           = node_->get_clock();
  common_handlers_ = common_handlers;

  _uav_name_         = common_handlers->getUavName();
  _body_frame_name_  = common_handlers->getBodyFrameName();
  _world_frame_name_ = common_handlers->getWorldFrameName();

  cbkgrp_subs_   = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  cbkgrp_sc_     = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  cbkgrp_timers_ = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);

  last_mavros_state_time_ = rclcpp::Time(0, 0, clock_->get_clock_type());
  connected_since_        = rclcpp::Time(0, 0, clock_->get_clock_type());

  error_publisher_ = std::make_shared<mrs_lib::errorgraph::ErrorPublisher>(node_, clock_, "HwApiManager", "Px4Api");

  // | ------------------- loading parameters ------------------- |

  std::shared_ptr<mrs_lib::ParamLoader> param_loader = common_handlers_->plugin_param_loader;

  common_handlers_->main_param_loader->loadParam("simulation", _simulation_);

  if (!common_handlers_->main_param_loader->loadedSuccessfully()) {
    RCLCPP_ERROR(node_->get_logger(), "Could not load all parameters!");
    error_publisher_->addOneshotError("Could not load all parameters!");
    error_publisher_->flushAndShutdown();
  }

  param_loader->loadParam("mavros_state/timeout", _mavros_state_timeout_);
  param_loader->loadParam("mavros_state/warning_delay", _mavros_state_warning_delay_);

  param_loader->loadParam("topic_timeout/default", _topic_timeout_default_);
  param_loader->loadParam("topic_timeout/battery_state", _topic_timeout_battery_state_);

  param_loader->loadParam("gnss/utm_x", _sim_rtk_utm_x_);
  param_loader->loadParam("gnss/utm_y", _sim_rtk_utm_y_);
  param_loader->loadParam("gnss/utm_zone", _sim_rtk_utm_zone_);
  param_loader->loadParam("gnss/amsl", _sim_rtk_amsl_);

  if (!param_loader->loadedSuccessfully()) {
    RCLCPP_ERROR(node_->get_logger(), "Could not load all parameters!");
    error_publisher_->addOneshotError("Could not load all parameters!");
    error_publisher_->flushAndShutdown();
  }

  // | ---------------------- capabilities ---------------------- |

  // what is requested and implemented
  _capabilities_          = common_handlers_->requested_capabilities;
  _capabilities_.api_name = "Px4Api";

  _capabilities_.accepts_actuator_cmd              = false;
  _capabilities_.accepts_acceleration_hdg_rate_cmd = false;
  _capabilities_.accepts_acceleration_hdg_cmd      = false;
  _capabilities_.accepts_velocity_hdg_rate_cmd     = false;
  _capabilities_.accepts_velocity_hdg_cmd          = false;
  _capabilities_.accepts_position_cmd              = false;
  _capabilities_.accepts_feedforward               = false;

  // both come from the simulator's ground truth
  if (!_simulation_) {
    _capabilities_.produces_rtk          = false;
    _capabilities_.produces_ground_truth = false;
  }

  // the UTM correction of the position and odometry takes its reference from the gnss
  if (!_capabilities_.produces_gnss && (_capabilities_.produces_position || _capabilities_.produces_odometry)) {
    RCLCPP_WARN(
        node_->get_logger(),
        "outputs/gnss is disabled, the position and odometry stay in PX4's local frame without the UTM correction, this is fine when flying without GNSS");
  }

  // | --------------------- service clients -------------------- |

  sch_mavros_command_long_ = mrs_lib::ServiceClientHandler<mavros_msgs::srv::CommandLong>(node_, "~/mavros_cmd_out", cbkgrp_sc_);
  sch_mavros_mode_         = mrs_lib::ServiceClientHandler<mavros_msgs::srv::SetMode>(node_, "~/mavros_set_mode_out", cbkgrp_sc_);


  // | ------------------------- topics ------------------------- |

  initSubscribers();
  initPublishers();

  // | ----------------------- finish init ---------------------- |


  {
    std::function<void()> callback_fcn = std::bind(&MrsUavPx4Api::timerMain, this);

    mrs_lib::TimerHandlerOptions opts;

    opts.node           = node_;
    opts.autostart      = true;
    opts.callback_group = cbkgrp_timers_;

    timer_main_ = std::make_shared<TimerType>(opts, rclcpp::Rate(10.0, clock_), callback_fcn);
  }

  RCLCPP_INFO(node_->get_logger(), "initialized");

  is_initialized_ = true;
}

//}

/* destroy() //{ */

void MrsUavPx4Api::destroy() {

  timer_main_->stop();
}

//}

/* getStatus() //{ */

mrs_msgs::msg::HwApiStatus MrsUavPx4Api::getStatus() {

  mrs_msgs::msg::HwApiStatus status;

  {
    std::scoped_lock lock(mutex_status_);

    status.stamp     = clock_->now();
    status.armed     = armed_;
    status.offboard  = offboard_;
    status.connected = connected_;
    status.airborne  = airborne(status.connected);
    status.mode      = mode_;
  }

  return status;
}

//}

/* airborne() //{ */

uint8_t MrsUavPx4Api::airborne(const bool connected) {

  if (!connected) {
    return mrs_msgs::msg::HwApiStatus::AIRBORNE_UNKNOWN;
  }

  if (!sh_mavros_extended_state_.hasMsg()) {

    const double since_connect = (clock_->now() - connected_since_).seconds();

    if (since_connect > 3.0) {
      RCLCPP_WARN_THROTTLE(node_->get_logger(), *clock_, 10000,
                           "no mavros extended_state received %.1f s after connecting, airborne is UNKNOWN -- is EXTENDED_SYS_STATE streamed (extras.txt)?",
                           since_connect);
    }

    return mrs_msgs::msg::HwApiStatus::AIRBORNE_UNKNOWN;
  }

  const double age = (clock_->now() - sh_mavros_extended_state_.lastMsgTime()).seconds();

  // EXTENDED_SYS_STATE should stream at 100 Hz (pixhawk_sdcard_config extras.txt); PX4's default is 1 Hz
  if (age > 0.2) {
    RCLCPP_WARN_THROTTLE(node_->get_logger(), *clock_, 10000,
                         "mavros extended_state is %.2f s old, expected ~100 Hz -- is EXTENDED_SYS_STATE streamed at 100 Hz (extras.txt)?", age);
  }

  // a frozen value would misreport MANUAL/ARMED forever; UNKNOWN makes consumers fall back to the safe default
  if (age > 1.0) {
    return mrs_msgs::msg::HwApiStatus::AIRBORNE_UNKNOWN;
  }
  switch (sh_mavros_extended_state_.getMsg()->landed_state) {
  case mavros_msgs::msg::ExtendedState::LANDED_STATE_ON_GROUND:
    return mrs_msgs::msg::HwApiStatus::AIRBORNE_NO;
  case mavros_msgs::msg::ExtendedState::LANDED_STATE_IN_AIR:
  case mavros_msgs::msg::ExtendedState::LANDED_STATE_TAKEOFF:
  case mavros_msgs::msg::ExtendedState::LANDED_STATE_LANDING:
    return mrs_msgs::msg::HwApiStatus::AIRBORNE_YES;
  default: // UNDEFINED (land detector not initialized yet) and anything unexpected
    return mrs_msgs::msg::HwApiStatus::AIRBORNE_UNKNOWN;
  }
}

//}

/* getCapabilities() //{ */

mrs_msgs::msg::HwApiCapabilities MrsUavPx4Api::getCapabilities() {

  _capabilities_.stamp = clock_->now();

  return _capabilities_;
}

//}

/* callbackControlActuatorCmd() //{ */

bool MrsUavPx4Api::callbackActuatorCmd([[maybe_unused]] const mrs_msgs::msg::HwApiActuatorCmd::ConstSharedPtr msg) {

  RCLCPP_INFO_ONCE(node_->get_logger(), "getting actuator cmd");

  return false;
}

//}

/* callbackControlGroupCmd() //{ */

bool MrsUavPx4Api::callbackControlGroupCmd(const mrs_msgs::msg::HwApiControlGroupCmd::ConstSharedPtr msg) {

  RCLCPP_INFO_ONCE(node_->get_logger(), "getting control group cmd");

  if (!_capabilities_.accepts_control_group_cmd) {
    RCLCPP_ERROR(node_->get_logger(), "the control group input is not enabled in the config file");
    return false;
  }

  mavros_msgs::msg::ActuatorControl msg_out;

  msg_out.header.frame_id = "base_link";
  msg_out.header.stamp    = msg->stamp;

  msg_out.controls[0] = msg->roll;
  msg_out.controls[1] = -msg->pitch;
  msg_out.controls[2] = -msg->yaw;
  msg_out.controls[3] = msg->throttle;

  ph_mavros_actuator_control_.publish(msg_out);

  return true;
}

//}

/* callbackAttitudeRateCmd() //{ */

bool MrsUavPx4Api::callbackAttitudeRateCmd(const mrs_msgs::msg::HwApiAttitudeRateCmd::ConstSharedPtr msg) {

  RCLCPP_INFO_ONCE(node_->get_logger(), "getting attitude rate cmd");

  if (!_capabilities_.accepts_attitude_rate_cmd) {
    RCLCPP_ERROR_THROTTLE(node_->get_logger(), *clock_, 1000, "attitude rate input is not enabled in the config file");
    return false;
  }

  mavros_msgs::msg::AttitudeTarget attitude_target;

  attitude_target.header.frame_id = "base_link";
  attitude_target.header.stamp    = msg->stamp;

  attitude_target.body_rate = msg->body_rate;
  attitude_target.thrust    = msg->throttle;

  attitude_target.type_mask = attitude_target.IGNORE_ATTITUDE;

  ph_mavros_attitude_target_.publish(attitude_target);

  return true;
}

//}

/* callbackAttitudeCmd() //{ */

bool MrsUavPx4Api::callbackAttitudeCmd(const mrs_msgs::msg::HwApiAttitudeCmd::ConstSharedPtr msg) {

  RCLCPP_INFO_ONCE(node_->get_logger(), "getting attitude cmd");

  if (!_capabilities_.accepts_attitude_cmd) {
    RCLCPP_ERROR_THROTTLE(node_->get_logger(), *clock_, 1000, "attitude input is not enabled in the config file");
    return false;
  }

  mavros_msgs::msg::AttitudeTarget attitude_target;

  attitude_target.header.frame_id = "base_link";
  attitude_target.header.stamp    = msg->stamp;

  attitude_target.orientation.x = msg->orientation.x;
  attitude_target.orientation.y = msg->orientation.y;
  attitude_target.orientation.z = msg->orientation.z;
  attitude_target.orientation.w = msg->orientation.w;

  attitude_target.thrust = msg->throttle;

  attitude_target.type_mask = attitude_target.IGNORE_YAW_RATE | attitude_target.IGNORE_ROLL_RATE | attitude_target.IGNORE_PITCH_RATE;

  ph_mavros_attitude_target_.publish(attitude_target);

  return true;
}

//}

/* callbackAccelerationHdgRateCmd() //{ */

bool MrsUavPx4Api::callbackAccelerationHdgRateCmd([[maybe_unused]] const mrs_msgs::msg::HwApiAccelerationHdgRateCmd::ConstSharedPtr msg) {

  RCLCPP_INFO_ONCE(node_->get_logger(), "getting acceleration+hdg rate cmd");

  return false;
}

//}

/* callbackAccelerationHdgCmd() //{ */

bool MrsUavPx4Api::callbackAccelerationHdgCmd([[maybe_unused]] const mrs_msgs::msg::HwApiAccelerationHdgCmd::ConstSharedPtr msg) {

  RCLCPP_INFO_ONCE(node_->get_logger(), "getting acceleration+hdg cmd");

  return false;
}

//}

/* callbackVelocityHdgRateCmd() //{ */

bool MrsUavPx4Api::callbackVelocityHdgRateCmd([[maybe_unused]] const mrs_msgs::msg::HwApiVelocityHdgRateCmd::ConstSharedPtr msg) {

  RCLCPP_INFO_ONCE(node_->get_logger(), "getting velocity+hdg rate cmd");

  return false;
}

//}

/* callbackVelocityHdgCmd() //{ */

bool MrsUavPx4Api::callbackVelocityHdgCmd([[maybe_unused]] const mrs_msgs::msg::HwApiVelocityHdgCmd::ConstSharedPtr msg) {

  RCLCPP_INFO_ONCE(node_->get_logger(), "getting velocity+hdg cmd");

  return false;
}

//}

/* callbackPositionCmd() //{ */

bool MrsUavPx4Api::callbackPositionCmd([[maybe_unused]] const mrs_msgs::msg::HwApiPositionCmd::ConstSharedPtr msg) {

  RCLCPP_INFO_ONCE(node_->get_logger(), "getting position cmd");

  return false;
}

//}

/* callbackTrackerCmd() //{ */

void MrsUavPx4Api::callbackTrackerCmd([[maybe_unused]] const mrs_msgs::msg::TrackerCommand::ConstSharedPtr msg) {
}

//}

/* callbackArming() //{ */

std::tuple<bool, std::string> MrsUavPx4Api::callbackArming([[maybe_unused]] const bool &request) {

  std::stringstream ss;

  auto srv_out = std::make_shared<mavros_msgs::srv::CommandLong::Request>();

  // when REALWORLD AND ARM:=TRUE
  if (!_simulation_ && request) {

    ss << "can not arm by service when not in simulation! You should arm the drone by the RC controller only!";
    RCLCPP_ERROR_STREAM_THROTTLE(node_->get_logger(), *clock_, 1000, "" << ss.str());

    return {false, ss.str()};
  }

  srv_out->broadcast    = false;
  srv_out->command      = 400; // the code for arming
  srv_out->confirmation = true;

  srv_out->param1 = request ? 1 : 0;     // arm or disarm?
  srv_out->param2 = request ? 0 : 21196; // 21196 allows to disarm even in mid-flight
  srv_out->param3 = 0;
  srv_out->param4 = 0;
  srv_out->param5 = 0;
  srv_out->param6 = 0;
  srv_out->param7 = 0;

  RCLCPP_INFO(node_->get_logger(), "calling for %s", request ? "arming" : "disarming");

  bool success = false;

  auto response = sch_mavros_command_long_.callSync(srv_out);

  if (response) {

    success = response.value()->success;

    if (success) {

      ss << "service call for " << (request ? "arming" : "disarming") << " was successful";
      RCLCPP_INFO_STREAM_THROTTLE(node_->get_logger(), *clock_, 1000, "" << ss.str());

    } else {

      ss << "service call for " << (request ? "arming" : "disarming") << " failed";
      RCLCPP_ERROR_STREAM_THROTTLE(node_->get_logger(), *clock_, 1000, "" << ss.str());
    }

  } else {

    ss << "failed to call Mavros CommandLong service";
    RCLCPP_ERROR(node_->get_logger(), "%s", ss.str().c_str());
  }

  return {success, ss.str()};
}

//}

/* callbackOffboard() //{ */

std::tuple<bool, std::string> MrsUavPx4Api::callbackOffboard(void) {

  std::stringstream ss;

  auto srv_out = std::make_shared<mavros_msgs::srv::SetMode::Request>();

  srv_out->base_mode   = 0;
  srv_out->custom_mode = "OFFBOARD";

  bool success = false;

  auto response = sch_mavros_mode_.callSync(srv_out);

  if (response) {

    if (response.value()->mode_sent != 1) {

      ss << "service call for offboard failed, returned " << response.value()->mode_sent;

      RCLCPP_WARN_THROTTLE(node_->get_logger(), *clock_, 1000, "%s", ss.str().c_str());

    } else {

      ss << "switched to offboard mode";
      success = true;
    }
  } else {

    ss << "failed to call Mavros SetMode service";
    RCLCPP_ERROR_THROTTLE(node_->get_logger(), *clock_, 1000, "%s", ss.str().c_str());
  }

  return {success, ss.str()};
}

//}

// | ------------------- additional methods ------------------- |

/* initSubscribers() //{ */

void MrsUavPx4Api::initSubscribers() {

  rclcpp::QoS qos_profile(10);
  qos_profile.reliability(RMW_QOS_POLICY_RELIABILITY_BEST_EFFORT);

  mrs_lib::SubscriberHandlerOptions shopts;
  shopts.node                                = node_;
  shopts.node_name                           = "MrsHwPx4Api";
  shopts.no_message_timeout                  = mrs_lib::no_timeout; // checkOutputs() reports the topics without data
  shopts.threadsafe                          = true;
  shopts.autostart                           = true;
  shopts.subscription_options.callback_group = cbkgrp_subs_;
  shopts.qos                                 = qos_profile;

  if (_capabilities_.produces_ground_truth || _capabilities_.produces_rtk) {
    sh_ground_truth_ = mrs_lib::SubscriberHandler<nav_msgs::msg::Odometry>(shopts, "~/ground_truth_in", &MrsUavPx4Api::callbackGroundTruth, this);
    addCheckedTopic(sh_ground_truth_, false);
  }

  /* if (!_simulation_) { */
  /* sh_rtk_ = mrs_lib::SubscriberHandler<mrs_modules_msgs::msg::Bestpos>(shopts, "rtk_in", &MrsUavPx4Api::callbackRTK, this); */
  /* } */

  sh_mavros_state_ = mrs_lib::SubscriberHandler<mavros_msgs::msg::State>(shopts, "~/mavros_state_in", &MrsUavPx4Api::callbackMavrosState, this);

  if (_capabilities_.produces_position || _capabilities_.produces_velocity || _capabilities_.produces_odometry) {
    sh_mavros_odometry_local_ =
        mrs_lib::SubscriberHandler<nav_msgs::msg::Odometry>(shopts, "~/mavros_local_position_in", &MrsUavPx4Api::callbackOdometryLocal, this);
    addCheckedTopic(sh_mavros_odometry_local_, true);
  }

  // odometry takes its orientation and angular velocity from here too
  if (_capabilities_.produces_orientation || _capabilities_.produces_angular_velocity || _capabilities_.produces_odometry) {
    sh_mavros_odometry_in_ = mrs_lib::SubscriberHandler<nav_msgs::msg::Odometry>(shopts, "~/mavros_odometry_in", &MrsUavPx4Api::callbackOdometryIn, this);
    addCheckedTopic(sh_mavros_odometry_in_, true);
  }

  if (_capabilities_.produces_gnss) {
    sh_mavros_gps_ = mrs_lib::SubscriberHandler<sensor_msgs::msg::NavSatFix>(shopts, "~/mavros_global_position_in", &MrsUavPx4Api::callbackNavsatFix, this);
    addCheckedTopic(sh_mavros_gps_, true);
  }

  if (_capabilities_.produces_distance_sensor) {
    sh_mavros_distance_sensor_ = mrs_lib::SubscriberHandler<sensor_msgs::msg::Range>(shopts, "~/mavros_garmin_in", &MrsUavPx4Api::callbackDistanceSensor, this);
    addCheckedTopic(sh_mavros_distance_sensor_, true);
  }

  if (_capabilities_.produces_imu) {
    sh_mavros_imu_ = mrs_lib::SubscriberHandler<sensor_msgs::msg::Imu>(shopts, "~/mavros_imu_in", &MrsUavPx4Api::callbackImu, this);
    addCheckedTopic(sh_mavros_imu_, true);
  }

  if (_capabilities_.produces_magnetometer_heading) {
    sh_mavros_magnetometer_heading_ =
        mrs_lib::SubscriberHandler<std_msgs::msg::Float64>(shopts, "~/mavros_magnetometer_in", &MrsUavPx4Api::callbackMagnetometer, this);
    addCheckedTopic(sh_mavros_magnetometer_heading_, true);
  }

  if (_capabilities_.produces_magnetic_field) {
    sh_mavros_magnetic_field_ =
        mrs_lib::SubscriberHandler<sensor_msgs::msg::MagneticField>(shopts, "~/mavros_magnetic_field_in", &MrsUavPx4Api::callbackMagneticField, this);
    addCheckedTopic(sh_mavros_magnetic_field_, true);
  }

  if (_capabilities_.produces_altitude) {
    sh_mavros_altitude_ = mrs_lib::SubscriberHandler<mavros_msgs::msg::Altitude>(shopts, "~/mavros_altitude_in", &MrsUavPx4Api::callbackAltitude, this);
    addCheckedTopic(sh_mavros_altitude_, true);
  }

  if (_capabilities_.produces_gnss_status) {
    sh_gps_status_raw_ = mrs_lib::SubscriberHandler<mavros_msgs::msg::GPSRAW>(shopts, "~/mavros_gps_status_raw_in", &MrsUavPx4Api::callbackGpsStatusRaw, this);
    addCheckedTopic(sh_gps_status_raw_, true);
  }

  if (_capabilities_.produces_rc_channels || _capabilities_.produces_rc_rssi) {
    sh_mavros_rc_ = mrs_lib::SubscriberHandler<mavros_msgs::msg::RCIn>(shopts, "~/mavros_rc_in", &MrsUavPx4Api::callbackRC, this);

    // not in simulation, PX4 SITL has no RC and battery
    if (!_simulation_) {
      addCheckedTopic(sh_mavros_rc_, true);
    }
  }

  sh_mavros_extended_state_ = mrs_lib::SubscriberHandler<mavros_msgs::msg::ExtendedState>(shopts, "~/mavros_extended_state_in");

  if (_capabilities_.produces_battery_state) {
    sh_mavros_battery_ = mrs_lib::SubscriberHandler<sensor_msgs::msg::BatteryState>(shopts, "~/mavros_battery_in", &MrsUavPx4Api::callbackBattery, this);

    if (!_simulation_) {
      addCheckedTopic(sh_mavros_battery_, true, _topic_timeout_battery_state_);
    }
  }
}

//}

/* initPublishers() //{ */

void MrsUavPx4Api::initPublishers() {

  if (_capabilities_.accepts_attitude_cmd || _capabilities_.accepts_attitude_rate_cmd) {
    ph_mavros_attitude_target_ = mrs_lib::PublisherHandler<mavros_msgs::msg::AttitudeTarget>(node_, "~/mavros_attitude_setpoint_out");
  }

  if (_capabilities_.accepts_control_group_cmd) {
    ph_mavros_actuator_control_ = mrs_lib::PublisherHandler<mavros_msgs::msg::ActuatorControl>(node_, "~/mavros_actuator_control_out");
  }
}

//}

/* checkOutputs() //{ */

// reports the requested outputs whose source topic has no message for longer than the timeout; the data from the FCU only while it is connected,
// otherwise the missing connection is the problem
void MrsUavPx4Api::checkOutputs(void) {

  const rclcpp::Time now             = clock_->now();
  const bool         connected       = connected_;
  const rclcpp::Time connected_since = mrs_lib::get_mutexed(mutex_status_, connected_since_);
  const rclcpp::Time last_state      = mrs_lib::get_mutexed(mutex_last_mavros_state_time_, last_mavros_state_time_);

  std::string not_receiving;

  for (const auto &topic : checked_topics_) {

    if (topic.from_fcu && !connected) {
      continue;
    }

    rclcpp::Time since = topic.from_fcu ? connected_since : topics_since_;

    if (const auto last_msg_time = topic.last_msg_time()) {
      since = std::max(since, *last_msg_time);
    }

    // the data from the FCU is aged at the last Mavros state: a lost link stops both, so it is reported only as the connection
    const rclcpp::Time reference = topic.from_fcu ? last_state : now;

    if (reference - since > topic.timeout) {
      not_receiving += (not_receiving.empty() ? "Not receiving " : ", ") + topic.name;
    }
  }

  if (!not_receiving.empty()) {
    RCLCPP_WARN_THROTTLE(node_->get_logger(), *clock_, 1000, "%s", not_receiving.c_str());
    error_publisher_->addGeneralError(error_type_t::not_receiving_outputs, not_receiving);
  }
}

//}

/* checkInputs() //{ */

// reports the requested inputs whose Mavros topic has no subscriber, i.e. the commands are dropped
void MrsUavPx4Api::checkInputs(void) {

  bool         connected;
  rclcpp::Time last_state;

  // together, the Mavros state callback sets both under mutex_status_
  {
    std::scoped_lock lock(mutex_status_);

    connected  = connected_;
    last_state = mrs_lib::get_mutexed(mutex_last_mavros_state_time_, last_mavros_state_time_);
  }

  if (!connected) {
    attitude_no_subscriber_since_.reset();
    actuator_control_no_subscriber_since_.reset();
    return;
  }

  std::string no_subscriber;

  const auto check = [&no_subscriber, &last_state, this](auto &publisher_handler, std::optional<rclcpp::Time> &since, const std::string &plugin) {
    if (publisher_handler.getNumSubscribers() > 0) {
      since.reset();
      return;
    }

    if (!since) {
      since = last_state;
    }

    // aged at the last Mavros state: a dead Mavros is reported only as the connection
    if (last_state - *since > _topic_timeout_default_) {
      no_subscriber +=
          (no_subscriber.empty() ? "No Mavros subscriber on " : ", ") + publisher_handler.topicName() + " (is " + plugin + " in plugin_allowlist?)";
    }
  };

  if (_capabilities_.accepts_attitude_cmd || _capabilities_.accepts_attitude_rate_cmd) {
    check(ph_mavros_attitude_target_, attitude_no_subscriber_since_, "setpoint_raw");
  }

  if (_capabilities_.accepts_control_group_cmd) {
    check(ph_mavros_actuator_control_, actuator_control_no_subscriber_since_, "actuator_control");
  }

  if (!no_subscriber.empty()) {
    RCLCPP_WARN_THROTTLE(node_->get_logger(), *clock_, 1000, "%s", no_subscriber.c_str());
    error_publisher_->addGeneralError(error_type_t::no_mavros_subscriber, no_subscriber);
  }
}

//}

/* timeoutMavrosState() //{ */

void MrsUavPx4Api::timeoutMavrosState(void) {

  if (!is_initialized_) {
    return;
  }

  // the same text in the log and in the errorgraph
  const auto report = [this](const std::string &text) {
    RCLCPP_WARN_THROTTLE(node_->get_logger(), *clock_, 1000, "%s", text.c_str());
    error_publisher_->addGeneralError(error_type_t::not_receiving_mavros_state, text);
  };

  auto last_mavros_state_time = mrs_lib::get_mutexed(mutex_last_mavros_state_time_, last_mavros_state_time_);

  // before the first connected state the start of the main timer is the reference
  if (last_mavros_state_time.nanoseconds() == 0) {

    if ((clock_->now() - topics_since_).seconds() > _mavros_state_timeout_) {
      report("No Mavros state (Mavros not running or FCU not connected)");
    }

    return;
  }

  const auto time = clock_->now() - last_mavros_state_time;

  if (time.seconds() > _mavros_state_timeout_) {

    bool was_connected = false;

    {
      std::scoped_lock lock(mutex_status_);

      // a new state arrived meanwhile
      if (mrs_lib::get_mutexed(mutex_last_mavros_state_time_, last_mavros_state_time_) != last_mavros_state_time) {
        return;
      }

      was_connected = connected_;

      connected_ = false;
      offboard_  = false;
      armed_     = false;
      mode_      = "";
    }

    // publish once on the connected -> disconnected transition; HwApiManager republishes at 1 Hz afterwards
    if (was_connected) {

      mrs_msgs::msg::HwApiStatus status;

      {
        std::scoped_lock lock(mutex_status_);

        status.stamp     = clock_->now();
        status.armed     = armed_;
        status.offboard  = offboard_;
        status.connected = connected_;
        status.airborne  = airborne(status.connected);
        status.mode      = mode_;
      }

      common_handlers_->publishers.publishStatus(status);
    }
  }

  // connected_ is set false by the timeout above or by Mavros reporting connected=false
  if (!connected_) {

    report("FCU is not connected");

  } else if (!_simulation_ && time.seconds() > _mavros_state_warning_delay_) {

    RCLCPP_WARN_THROTTLE(node_->get_logger(), *clock_, 1000,
                         "--------------------------------------------------------------------------------------------------------------");
    RCLCPP_WARN_THROTTLE(node_->get_logger(), *clock_, 1000, "Not receiving Mavros state message for '%.3f s'! Setup the PixHawk SD card!!", time.seconds());
    RCLCPP_WARN_THROTTLE(node_->get_logger(), *clock_, 1000,
                         "This could be also caused by the not being PixHawk booted properly due to, e.g., antispark connector jerkiness.");
    RCLCPP_WARN_THROTTLE(node_->get_logger(), *clock_, 1000,
                         "The Mavros state should be supplied at 100 Hz to provide fast refresh rate on the state of the OFFBOARD mode.");
    RCLCPP_WARN_THROTTLE(node_->get_logger(), *clock_, 1000,
                         "If missing, the UAV could be disarmed by safety routines while not knowing it has switched to the MANUAL mode.");
    RCLCPP_WARN_THROTTLE(node_->get_logger(), *clock_, 1000,
                         "--------------------------------------------------------------------------------------------------------------");

    error_publisher_->addGeneralError(error_type_t::not_receiving_mavros_state, "Mavros state is delayed");
  }
}

//}

/* RCChannelToRange() //{ */

double MrsUavPx4Api::RCChannelToRange(const double &rc_value) {

  double tmp_0_to_1 = (rc_value - double(PWM_MIN)) / (double(PWM_RANGE));

  if (tmp_0_to_1 > 1.0) {
    tmp_0_to_1 = 1.0;
  } else if (tmp_0_to_1 < 0.0) {
    tmp_0_to_1 = 0.0;
  }

  return tmp_0_to_1;
}

//}

/* px4LocalToUtm() //{ */

geometry_msgs::msg::Point MrsUavPx4Api::px4LocalToUtm(const geometry_msgs::msg::Point &px4_position) {

  // The px4 Azimuthal Equidistant Projection of WGS84 is inconsistent with the UTM conversion is MRS system,
  // therefore, we convert it back to WGS84 frame and then convert correctly using mrs_lib.

  double lat, lon;

  // BEGIN PX4 CODE
  const double x_rad = (double)px4_position.y / 6371000.0;
  const double y_rad = (double)px4_position.x / 6371000.0;
  const double c     = sqrt(x_rad * x_rad + y_rad * y_rad);

  if (fabs(c) > 0) {
    const double sin_c = sin(c);
    const double cos_c = cos(c);

    const double lat_rad = asin(cos_c * _ref_sin_lat + (x_rad * sin_c * _ref_cos_lat) / c);
    const double lon_rad = (_ref_lon + atan2(y_rad * sin_c, c * _ref_cos_lat * cos_c - x_rad * _ref_sin_lat * sin_c));

    lat = RAD2DEG(lat_rad);
    lon = RAD2DEG(lon_rad);

  } else {
    lat = RAD2DEG(_ref_lat);
    lon = RAD2DEG(_ref_lon);
  }
  // END PX4 CODE

  geometry_msgs::msg::Point position = px4_position;

  mrs_lib::UTM(lat, lon, &position.x, &position.y);

  position.x -= _ref_utm_x;
  position.y -= _ref_utm_y;

  RCLCPP_DEBUG(node_->get_logger(), "position_px4_x: %f, position_px4_y: %f", px4_position.x, px4_position.y);
  RCLCPP_DEBUG(node_->get_logger(), "correct_mrs_x: %f, correct_mrs_y: %f", position.x, position.y);

  return position;
}

//}

// | ------------------------ callbacks ----------------------- |

/* //{ callbackMavrosState() */

void MrsUavPx4Api::callbackMavrosState(const mavros_msgs::msg::State::ConstSharedPtr msg) {

  if (!is_initialized_) {
    return;
  }

  RCLCPP_INFO_ONCE(node_->get_logger(), "getting Mavros state");

  // mavros sends one state with connected=false after losing the FCU link (its conn_timeout); report it the same way
  // as timeoutMavrosState() does, and don't refresh the last state time so the timeout keeps reporting the error
  if (!msg->connected) {

    {
      std::scoped_lock lock(mutex_status_);

      connected_ = false;
      offboard_  = false;
      armed_     = false;
      mode_      = "";
    }

    RCLCPP_WARN(node_->get_logger(), "Mavros reports the FCU as disconnected");

  } else {

    const rclcpp::Time now = clock_->now();

    std::scoped_lock lock(mutex_status_);

    if (!connected_) {
      connected_since_ = now;
    }

    offboard_  = msg->mode == "OFFBOARD";
    armed_     = msg->armed;
    connected_ = true;
    mode_      = msg->mode;

    mrs_lib::set_mutexed(mutex_last_mavros_state_time_, now, last_mavros_state_time_);
  }

  // | ----------------- publish the diagnostics ---------------- |

  mrs_msgs::msg::HwApiStatus status;

  {
    std::scoped_lock lock(mutex_status_);

    status.stamp     = clock_->now();
    status.armed     = armed_;
    status.offboard  = offboard_;
    status.connected = connected_;
    status.airborne  = airborne(status.connected);
    status.mode      = mode_;
  }

  common_handlers_->publishers.publishStatus(status);
}

//}

/* callbackOdometryLocal() //{ */

void MrsUavPx4Api::callbackOdometryLocal(const nav_msgs::msg::Odometry::ConstSharedPtr msg) {

  if (!is_initialized_) {
    return;
  }

  RCLCPP_INFO_ONCE(node_->get_logger(), "getting Mavros's local odometry");

  nav_msgs::msg::Odometry odom = *msg;

  {
    std::scoped_lock lock(mutex_orientation_);
    odom.pose.pose.orientation = orientation_;
  }
  {
    std::scoped_lock lock(mutex_angular_velocity_);
    odom.twist.twist.angular = angular_velocity_;
  }

  // PX4's local x/y re-projected to UTM, used by both the position and the odometry
  if (_capabilities_.produces_gnss && _ref_latlon_init) {
    odom.pose.pose.position = px4LocalToUtm(msg->pose.pose.position);
  }

  // | -------------------- publish position -------------------- |

  if (_capabilities_.produces_position) {

    geometry_msgs::msg::PointStamped position;

    position.header.stamp    = msg->header.stamp;
    position.header.frame_id = _uav_name_ + "/" + _world_frame_name_;
    position.point           = odom.pose.pose.position;

    common_handlers_->publishers.publishPosition(position);
  }

  // | -------------------- publish velocity -------------------- |

  if (_capabilities_.produces_velocity) {

    geometry_msgs::msg::Vector3Stamped velocity;

    velocity.header.stamp    = msg->header.stamp;
    velocity.header.frame_id = _uav_name_ + "/" + _body_frame_name_;
    velocity.vector          = msg->twist.twist.linear;

    common_handlers_->publishers.publishVelocity(velocity);
  }

  // | -------------------- publish odometry -------------------- |

  if (_capabilities_.produces_odometry) {
    common_handlers_->publishers.publishOdometry(odom);
  }
}

//}

/* callbackOdometryIn() //{ */

void MrsUavPx4Api::callbackOdometryIn(const nav_msgs::msg::Odometry::ConstSharedPtr msg) {

  if (!is_initialized_) {
    return;
  }

  RCLCPP_INFO_ONCE(node_->get_logger(), "getting Mavros's odometry in");

  auto odom = msg;

  {
    std::scoped_lock lock(mutex_orientation_);
    orientation_ = odom->pose.pose.orientation;
  }
  {
    std::scoped_lock lock(mutex_angular_velocity_);
    angular_velocity_ = odom->twist.twist.angular;
  }

  // | ------------------- publish orientation ------------------ |

  if (_capabilities_.produces_orientation) {

    geometry_msgs::msg::QuaternionStamped orientation;

    orientation.header.stamp    = odom->header.stamp;
    orientation.header.frame_id = _uav_name_ + "/" + _world_frame_name_;
    orientation.quaternion      = odom->pose.pose.orientation;

    common_handlers_->publishers.publishOrientation(orientation);
  }

  // | ---------------- publish angular velocity ---------------- |

  if (_capabilities_.produces_angular_velocity) {

    geometry_msgs::msg::Vector3Stamped angular_velocity;

    angular_velocity.header.stamp    = odom->header.stamp;
    angular_velocity.header.frame_id = _uav_name_ + "/" + _body_frame_name_;
    angular_velocity.vector          = odom->twist.twist.angular;

    common_handlers_->publishers.publishAngularVelocity(angular_velocity);
  }
}

//}

/* callbackNavsatFix() //{ */

void MrsUavPx4Api::callbackNavsatFix(const sensor_msgs::msg::NavSatFix::ConstSharedPtr msg) {

  if (!is_initialized_) {
    return;
  }

  RCLCPP_INFO_ONCE(node_->get_logger(), "getting NavSat fix");

  common_handlers_->publishers.publishGNSS(*msg);

  if (!_ref_latlon_init) {

    _ref_lat     = DEG2RAD(msg->latitude);
    _ref_lon     = DEG2RAD(msg->longitude);
    _ref_sin_lat = sin(_ref_lat);
    _ref_cos_lat = cos(_ref_lat);
    mrs_lib::UTM(msg->latitude, msg->longitude, &_ref_utm_x, &_ref_utm_y);
    _ref_latlon_init = true;
  }
}

//}

/* callbackDistanceSensor() //{ */

void MrsUavPx4Api::callbackDistanceSensor(const sensor_msgs::msg::Range::ConstSharedPtr msg) {

  if (!is_initialized_) {
    return;
  }

  RCLCPP_INFO_ONCE(node_->get_logger(), "getting distnace sensor");

  auto msg_out = *msg;

  msg_out.min_range = 0.001;

  common_handlers_->publishers.publishDistanceSensor(msg_out);
}

//}

/* callbackImu() //{ */

void MrsUavPx4Api::callbackImu(const sensor_msgs::msg::Imu::ConstSharedPtr msg) {

  if (!is_initialized_) {
    return;
  }

  RCLCPP_INFO_ONCE(node_->get_logger(), "getting IMU");

  sensor_msgs::msg::Imu new_imu_msg = *msg;
  new_imu_msg.header.frame_id       = _uav_name_ + "/" + _body_frame_name_;

  common_handlers_->publishers.publishIMU(new_imu_msg);
}

//}

/* callbackCompass() //{ */

void MrsUavPx4Api::callbackMagnetometer(const std_msgs::msg::Float64::ConstSharedPtr msg) {

  if (!is_initialized_) {
    return;
  }

  RCLCPP_INFO_ONCE(node_->get_logger(), "getting magnetometer heading");

  // Converting the value from MAVROS msg in NED degrees into ENU radians for consistency with other values.
  // The Mavros heading angle is given in degrees from 0.0 to 359.99 degrees in the North-East-Down coordinate frame.
  const auto global_heading_ned = mrs_lib::geometry::degrees::convert<mrs_lib::geometry::sradians>(msg->data).value();
  const auto global_heading_enu = mrs_lib::geometry::headingNEDtoENU(global_heading_ned);

  mrs_msgs::msg::Float64Stamped mag_out;
  mag_out.header.stamp    = clock_->now();
  mag_out.header.frame_id = _uav_name_ + "/" + _world_frame_name_;
  mag_out.value           = global_heading_enu;

  common_handlers_->publishers.publishMagnetometerHeading(mag_out);
}

//}

/* callbackMagneticField() //{ */

void MrsUavPx4Api::callbackMagneticField(const sensor_msgs::msg::MagneticField::ConstSharedPtr msg) {

  if (!is_initialized_) {
    return;
  }

  RCLCPP_INFO_ONCE(node_->get_logger(), "getting magnetic field");

  common_handlers_->publishers.publishMagneticField(*msg);
}

//}

/* callbackRC() //{ */

void MrsUavPx4Api::callbackRC(const mavros_msgs::msg::RCIn::ConstSharedPtr msg) {

  if (!is_initialized_) {
    return;
  }

  RCLCPP_INFO_ONCE(node_->get_logger(), "getting RC");

  if (_capabilities_.produces_rc_channels) {

    mrs_msgs::msg::HwApiRcChannels rc_out;

    rc_out.stamp = msg->header.stamp;

    for (size_t i = 0; i < msg->channels.size(); i++) {
      rc_out.channels.push_back(RCChannelToRange(msg->channels[i]));
    }

    common_handlers_->publishers.publishRcChannels(rc_out);
  }

  if (_capabilities_.produces_rc_rssi) {
    mrs_msgs::msg::HwApiRcRssi rssi_out;
    rssi_out.stamp = msg->header.stamp;
    rssi_out.rssi  = msg->rssi;
    common_handlers_->publishers.publishRcRssi(rssi_out);
  }
}

//}

/* callbackAltitude() //{ */

void MrsUavPx4Api::callbackAltitude(const mavros_msgs::msg::Altitude::ConstSharedPtr msg) {

  if (!is_initialized_) {
    return;
  }

  RCLCPP_INFO_ONCE(node_->get_logger(), "getting Altitude");

  mrs_msgs::msg::HwApiAltitude altitude_out;

  altitude_out.stamp = msg->header.stamp;
  altitude_out.amsl  = msg->amsl;

  common_handlers_->publishers.publishAltitude(altitude_out);
}

//}

/* callbackAltitude() //{ */

void MrsUavPx4Api::callbackGpsStatusRaw(const mavros_msgs::msg::GPSRAW::ConstSharedPtr msg) {

  if (!is_initialized_) {
    return;
  }

  RCLCPP_INFO_ONCE(node_->get_logger(), "getting Gps Status Raw");

  mrs_msgs::msg::GpsInfo gps_info_out;

  gps_info_out.stamp    = msg->header.stamp; // [GPS_FIX_TYPE] GPS fix type
  gps_info_out.fix_type = msg->fix_type;     // [GPS_FIX_TYPE] GPS fix type

  gps_info_out.lat                = double(msg->lat) / 10000000; // [deg] Latitude (WGS84, EGM96 ellipsoid)
  gps_info_out.lon                = double(msg->lon) / 10000000; // [deg] Longitude (WGS84, EGM96 ellipsoid)
  gps_info_out.alt                = float(msg->alt) / 1000;      // [m]  (MSL). Positive for up. Not WGS84 altitude.
  gps_info_out.eph                = msg->eph;                    // GPS HDOP horizontal dilution of position (unitless). If unknown, set to: UINT16_MAX
  gps_info_out.epv                = msg->epv;                    // GPS VDOP vertical dilution of position (unitless). If unknown, set to: UINT16_MAX
  gps_info_out.vel                = float(msg->vel) / 100;       // [m/s] GPS ground speed. If unknown, set to: UINT16_MAX
  gps_info_out.cog                = float(msg->cog) / 100;       // [deg] Course over ground (NOT heading, but direction of movement), 0.0..359.99 degrees.
  gps_info_out.satellites_visible = msg->satellites_visible;     // Number of satellites visible. If unknown, set to 255

  gps_info_out.alt_ellipsoid = float(msg->alt_ellipsoid) / 1000; // [m] Altitude (above WGS84, EGM96 ellipsoid). Positive for up.
  gps_info_out.h_acc         = float(msg->h_acc) / 1000;         // [m] Position uncertainty. Positive for up.
  gps_info_out.v_acc         = float(msg->v_acc) / 1000;         // [m] Altitude uncertainty. Positive for up.
  gps_info_out.vel_acc       = float(msg->vel_acc) / 1000;       // [m/s] Speed uncertainty. Positive for up.
  gps_info_out.hdg_acc       = float(msg->hdg_acc) / 1000;       // [deg] Heading / track uncertainty
  gps_info_out.yaw           = float(msg->yaw) / 100;            // [deg] Yaw in earth frame from north.
  gps_info_out.dgps_num_sats = msg->dgps_numch;                  // Number of DGPS satellites
  gps_info_out.dgps_age      = float(msg->dgps_age) / 1000;      // [s] Age of DGPS info
  gps_info_out.baseline_dist = 0;                                // [m] distance to the basestation, not supported by the GPSRAW message

  common_handlers_->publishers.publishGNSSStatus(gps_info_out);
}

//}

/* callbackBattery() //{ */

void MrsUavPx4Api::callbackBattery(const sensor_msgs::msg::BatteryState::ConstSharedPtr msg) {

  if (!is_initialized_) {
    return;
  }

  RCLCPP_INFO_ONCE(node_->get_logger(), "getting battery");

  common_handlers_->publishers.publishBatteryState(*msg);
}

//}

/* callbackGroundTruth() //{ */

void MrsUavPx4Api::callbackGroundTruth(const nav_msgs::msg::Odometry::ConstSharedPtr msg) {

  if (!is_initialized_) {
    return;
  }

  RCLCPP_INFO_ONCE(node_->get_logger(), "getting ground truth");

  // | ------------------ publish ground truth ------------------ |

  if (_capabilities_.produces_ground_truth) {

    nav_msgs::msg::Odometry gt = *msg;

    // if frame_id is "/world", "world", "/map" or "map" gazebo reports velocitites in global world frame so we need to transform them to body frame
    if (msg->header.frame_id == "/world" || msg->header.frame_id == "world" || msg->header.frame_id == "/map" || msg->header.frame_id == "map") {

      RCLCPP_INFO_ONCE(node_->get_logger(), "transforming Gazebo ground truth velocities from world to body frame");

      Eigen::Matrix3d R = mrs_lib::AttitudeConverter(msg->pose.pose.orientation);

      Eigen::Vector3d lin_vel_world(msg->twist.twist.linear.x, msg->twist.twist.linear.y, msg->twist.twist.linear.z);
      Eigen::Vector3d lin_vel_body = R.inverse() * lin_vel_world;

      Eigen::Vector3d angular_vel_world(msg->twist.twist.angular.x, msg->twist.twist.angular.y, msg->twist.twist.angular.z);
      Eigen::Vector3d angular_vel_body = R.inverse() * angular_vel_world;

      gt.twist.twist.linear.x = lin_vel_body[0];
      gt.twist.twist.linear.y = lin_vel_body[1];
      gt.twist.twist.linear.z = lin_vel_body[2];

      gt.twist.twist.angular.x = angular_vel_body[0];
      gt.twist.twist.angular.y = angular_vel_body[1];
      gt.twist.twist.angular.z = angular_vel_body[2];
    }

    common_handlers_->publishers.publishGroundTruth(gt);
  }

  if (_capabilities_.produces_rtk) {

    double lat;
    double lon;

    mrs_lib::UTMtoLL(msg->pose.pose.position.y + _sim_rtk_utm_y_, msg->pose.pose.position.x + _sim_rtk_utm_x_, _sim_rtk_utm_zone_, lat, lon);

    sensor_msgs::msg::NavSatFix gnss;

    gnss.header.stamp = msg->header.stamp;

    gnss.latitude  = lat;
    gnss.longitude = lon;
    gnss.altitude  = msg->pose.pose.position.z + _sim_rtk_amsl_;

    mrs_msgs::msg::RtkGps rtk;

    rtk.header.stamp    = msg->header.stamp;
    rtk.header.frame_id = "gps";

    rtk.gps.latitude      = lat;
    rtk.gps.longitude     = lon;
    rtk.gps.altitude      = msg->pose.pose.position.z + _sim_rtk_amsl_;
    rtk.gps.covariance[0] = std::pow(0.1, 2);
    rtk.gps.covariance[4] = std::pow(0.1, 2);
    rtk.gps.covariance[8] = std::pow(0.1, 2);

    rtk.fix_type.fix_type = rtk.fix_type.RTK_FIX;

    rtk.status.status = sensor_msgs::msg::NavSatStatus::STATUS_GBAS_FIX;

    common_handlers_->publishers.publishRTK(rtk);
  }
}

//}

/* /1* callbackRTK() //{ *1/ */

/* void MrsUavPx4Api::callbackRTK(const mrs_modules_msgs::msg::Bestpos::ConstSharedPtr msg) { */

/*   if (!is_initialized_) { */
/*     return; */
/*   } */

/*   ROS_INFO_ONCE("[MrsUavPx4Api]: getting rtk"); */

/*   mrs_msgs::msg::RtkGps rtk_msg_out; */

/*   rtk_msg_out.gps.latitude  = msg->latitude; */
/*   rtk_msg_out.gps.longitude = msg->longitude; */
/*   rtk_msg_out.gps.altitude  = msg->height; */

/*   rtk_msg_out.header.stamp    = clock_->now(); */
/*   rtk_msg_out.header.frame_id = _uav_name_ + "/" + _body_frame_name_; */

/*   if (msg->position_type == "L1_INT") { */
/*     rtk_msg_out.status.status     = sensor_msgs::msg::NavSatStatus::STATUS_GBAS_FIX; */
/*     rtk_msg_out.fix_type.fix_type = rtk_msg_out.fix_type.RTK_FIX; */

/*   } else if (msg->position_type == "L1_FLOAT") { */
/*     rtk_msg_out.status.status     = sensor_msgs::msg::NavSatStatus::STATUS_GBAS_FIX; */
/*     rtk_msg_out.fix_type.fix_type = rtk_msg_out.fix_type.RTK_FLOAT; */

/*   } else if (msg->position_type == "PSRDIFF") { */
/*     rtk_msg_out.status.status     = sensor_msgs::msg::NavSatStatus::STATUS_GBAS_FIX; */
/*     rtk_msg_out.fix_type.fix_type = rtk_msg_out.fix_type.DGPS; */

/*   } else if (msg->position_type == "SINGLE") { */
/*     rtk_msg_out.status.status     = sensor_msgs::msg::NavSatStatus::STATUS_GBAS_FIX; */
/*     rtk_msg_out.fix_type.fix_type = rtk_msg_out.fix_type.SPS; */

/*   } else if (msg->position_type == "NONE") { */
/*     rtk_msg_out.status.status     = sensor_msgs::msg::NavSatStatus::STATUS_NO_FIX; */
/*     rtk_msg_out.fix_type.fix_type = rtk_msg_out.fix_type.NO_FIX; */
/*   } */

/*   common_handlers_->publishers.publishRTK(rtk_msg_out); */
/* } */

/* //} */

/* timerMain() //{ */

void MrsUavPx4Api::timerMain() {

  if (!is_initialized_) {
    return;
  }

  RCLCPP_INFO_ONCE(node_->get_logger(), "timerMain() spinning");

  // with sim time the clock is valid only after the first /clock
  if (topics_since_.nanoseconds() == 0) {
    topics_since_ = clock_->now();
  }

  timeoutMavrosState();

  checkOutputs();

  checkInputs();
}

//}

} // namespace mrs_uav_px4_api

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(mrs_uav_px4_api::MrsUavPx4Api, mrs_uav_hw_api::MrsUavHwApi)
