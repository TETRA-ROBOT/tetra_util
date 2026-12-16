// 범퍼 접촉 도킹의 ROS 쪽 (include/tetra_docking/bumper_contact_tracker.hpp 설명)
#include "tetra_docking/bumper_contact_tracker.hpp"

#include <algorithm>

#include "nav2_util/node_utils.hpp"
#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace tetra_docking
{

namespace
{
// 마지막 기준 자세가 이보다 최근이면 접근 중이다 (도킹 서버 50 Hz, dock_offset.cpp kApproachWindow 와 같다).
// 목표 시작의 "이미 도킹됨"·언도킹의 "도크에 있음" 확인은 지난 접근의 값이라 지나침으로 멈추지 않는다
constexpr double kApproachWindow = 0.25;
}  // namespace

void BumperContactTracker::configure(
  const rclcpp_lifecycle::LifecycleNode::SharedPtr & node, const std::string & name,
  std::shared_ptr<tf2_ros::Buffer> tf, const std::string & base_frame)
{
  logger_ = node->get_logger();
  clock_ = node->get_clock();
  tf_ = tf;
  base_frame_ = base_frame;
  prefix_ = name + ".";
  // 충전 신호가 없는 도크는 도킹 방향 범퍼가 눌리는 것을 도착으로 본다. 관제가 도킹 위치 설정으로 목표마다 넣는다
  nav2_util::declare_parameter_if_not_declared(node, prefix_ + "bumper_as_contact", rclcpp::ParameterValue(false));
  nav2_util::declare_parameter_if_not_declared(node, prefix_ + "bumper_contact_window", rclcpp::ParameterValue(params_.window));
  nav2_util::declare_parameter_if_not_declared(
    node, prefix_ + "bumper_contact_overtravel", rclcpp::ParameterValue(params_.overtravel));
  nav2_util::declare_parameter_if_not_declared(node, prefix_ + "bumper_contact_hold", rclcpp::ParameterValue(params_.hold));
  // 충전 도크는 bumper_guard.cpp 가 먼저 선언한다. 작업대 도크는 여기서 선언한다 (비우면 이 기능을 못 쓴다)
  nav2_util::declare_parameter_if_not_declared(node, prefix_ + "bumper_topic", rclcpp::ParameterValue(std::string("")));
  nav2_util::declare_parameter_if_not_declared(node, prefix_ + "bumper_mask", rclcpp::ParameterValue(1));

  // 범위를 벗어난 YAML 값은 잘라 쓴다 (지나침 상한이 크면 도크를 끝없이 민다)
  params_.window = std::clamp(node->get_parameter(prefix_ + "bumper_contact_window").as_double(), 0.0, 0.5);
  params_.overtravel = std::clamp(node->get_parameter(prefix_ + "bumper_contact_overtravel").as_double(), 0.0, 0.15);
  params_.hold = std::clamp(node->get_parameter(prefix_ + "bumper_contact_hold").as_double(), 0.0, 1.0);
  bumper_topic_ = node->get_parameter(prefix_ + "bumper_topic").as_string();
  monitor_.setMask(static_cast<int>(node->get_parameter(prefix_ + "bumper_mask").as_int()));
  const bool requested = node->get_parameter(prefix_ + "bumper_as_contact").as_bool();
  enabled_ = requested && available();
  if (requested && !available()) {
    RCLCPP_WARN(logger_, "%sbumper_as_contact needs bumper_topic; staying off", prefix_.c_str());
  }
  if (available()) {
    sub_ = node->create_subscription<std_msgs::msg::Int32>(
      bumper_topic_, 10, [this](const std_msgs::msg::Int32::SharedPtr msg) {
        monitor_.update(msg->data, clock_->now().nanoseconds());
      });
  }
  param_handle_ = node->add_on_set_parameters_callback(
    [this](const std::vector<rclcpp::Parameter> & params) { return onParameters(params); });
}

bool BumperContactTracker::enabled() const
{
  return enabled_.load();
}

rcl_interfaces::msg::SetParametersResult BumperContactTracker::onParameters(
  const std::vector<rclcpp::Parameter> & params)
{
  rcl_interfaces::msg::SetParametersResult result;
  result.successful = true;
  for (const auto & param : params) {
    if (param.get_name() != prefix_ + "bumper_as_contact") {
      continue;
    }
    if (param.get_type() != rclcpp::ParameterType::PARAMETER_BOOL) {
      result.successful = false;
      result.reason = param.get_name() + " must be a bool";
      return result;
    }
    // 범퍼를 못 보는 인스턴스에서 켜면 도착 판정이 없어져 도크를 계속 민다. 이유와 함께 거부한다
    if (param.as_bool() && !available()) {
      result.successful = false;
      result.reason = prefix_ + "bumper_topic is empty: this dock cannot use the bumper as contact";
      return result;
    }
  }
  for (const auto & param : params) {
    if (param.get_name() == prefix_ + "bumper_as_contact") {
      enabled_ = param.as_bool();
      RCLCPP_INFO(logger_, "%sbumper_as_contact = %s", prefix_.c_str(), enabled_ ? "true" : "false");
    }
  }
  return result;
}

void BumperContactTracker::rememberReference(const geometry_msgs::msg::PoseStamped & pose)
{
  if (pose.header.frame_id.empty()) {
    return;
  }
  std::lock_guard<std::mutex> lock(reference_mutex_);
  reference_ = pose;
  reference_time_ = clock_->now();
}

bool BumperContactTracker::approaching(const rclcpp::Time & now) const
{
  return reference_time_.nanoseconds() != 0 && (now - reference_time_).seconds() < kApproachWindow;
}

BumperContactDecision BumperContactTracker::evaluate()
{
  geometry_msgs::msg::PoseStamped reference;
  bool is_approaching = false;
  const rclcpp::Time now = clock_->now();
  {
    std::lock_guard<std::mutex> lock(reference_mutex_);
    reference = reference_;
    is_approaching = approaching(now);
  }
  if (reference.header.frame_id.empty()) {
    return BumperContactDecision::kKeepApproaching;
  }
  try {
    const auto robot = tf_->lookupTransform(reference.header.frame_id, base_frame_, tf2::TimePointZero);
    last_axis_ = robotInDockAxis(
      robot.transform.translation.x, robot.transform.translation.y,
      reference.pose.position.x, reference.pose.position.y, tf2::getYaw(reference.pose.orientation));
  } catch (const tf2::TransformException & ex) {
    RCLCPP_WARN_THROTTLE(logger_, *clock_, 1000, "Bumper contact check skipped: %s", ex.what());
    return BumperContactDecision::kKeepApproaching;
  }
  const int64_t now_ns = now.nanoseconds();
  // 방금 눌렸다 풀린 것은 접근 중일 때만 도착으로 본다 (서 있다 받은 목표의 확인·언도킹은 지금 눌림만 본다)
  return decideBumperContact(
    last_axis_, monitor_.pressedFor(now_ns), is_approaching, params_, is_approaching && monitor_.tapped(now_ns));
}

}  // namespace tetra_docking
