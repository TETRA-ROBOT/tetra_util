// 관제가 충전 도킹 목표마다 넣는 접근 설정 (관리자 설정 → 도킹·충전 → 도킹 재시도, TetraSingleManagement dock-retry.ts)
// - lost_tag_continue: 태그를 놓쳐도 이번 도킹에서 확인한 도크 자세로 시간 제한 없이 계속 들어간다 (refined_pose.cpp decideLostTag)
// - push_until_contact: 접근 중에는 도크 자세에 닿아도 도착으로 보지 않고 접점 신호(docking_status)가 올 때까지 더 민다.
//   예전에는 자세가 docking_threshold(M 1 cm) 안이면 멈추고 접점을 5 초 기다리다 실패했다. 몇 mm 만 더 밀었으면 붙었다 (실기 M 2026-12-21).
//   도킹 서버는 isDocked 가 거짓인 동안 제어 목표를 도크 자세 0.25 m 너머에 두고 v_linear_min 으로 계속 밀므로 플러그인은 판정만 바꾼다.
//   멈추는 것: 접점(isDocked 맨 앞), 도크 자세를 push_until_contact_max 넘게 지남(아래), 범퍼 눌림 bumper_grace(bumper_guard.cpp 905)
#include "tetra_docking/tetra_charging_dock.hpp"

#include <algorithm>
#include <cmath>

#include "tetra_docking/dock_geometry.hpp"
#include "nav2_util/node_utils.hpp"

namespace tetra_docking
{

namespace
{
// 충전기 몸체·범퍼를 넘어 밀지 않도록 둔 상한
constexpr double kMaxPushMeters = 0.20;
// 마지막 getRefinedPose 가 이보다 최근이면 접근 중이다 (dock_offset.cpp kApproachWindow 와 같은 까닭: 목표 시작 때의
// "이미 도킹됨" 확인은 예전 판정을 쓴다. 충전기 위 로봇을 접점이 잠깐 끊긴 사이 도킹 안 됨으로 보지 않게)
constexpr int64_t kApproachWindowNs = 250000000;
// 도크 축에서 이보다 옆이면 미는 중으로 보지 않는다 (지난 도킹 자세가 남아 엉뚱한 곳을 미는 것 방지)
constexpr double kPushLateralWindow = 0.10;
// 접근에서 이어진 isCharging 호출로 보는 간격 (도킹 서버 50 Hz 면 20 ms 마다)
constexpr int64_t kActivityChainNs = 1000000000;
}  // namespace

void TetraChargingDock::configureApproachOptions(
  const rclcpp_lifecycle::LifecycleNode::SharedPtr & node, const std::string & name)
{
  approach_param_prefix_ = name + ".";
  nav2_util::declare_parameter_if_not_declared(node, name + ".lost_tag_continue", rclcpp::ParameterValue(false));
  nav2_util::declare_parameter_if_not_declared(node, name + ".push_until_contact", rclcpp::ParameterValue(false));
  nav2_util::declare_parameter_if_not_declared(node, name + ".push_until_contact_max", rclcpp::ParameterValue(0.10));
  lost_tag_continue_ = node->get_parameter(name + ".lost_tag_continue").as_bool();
  push_until_contact_ = node->get_parameter(name + ".push_until_contact").as_bool();
  push_until_contact_max_ = std::clamp(
    node->get_parameter(name + ".push_until_contact_max").as_double(), 0.0, kMaxPushMeters);
  // 도킹 서버와 모든 플러그인이 한 노드를 쓰므로 이 인스턴스의 이름만 보고 나머지는 그대로 통과시킨다
  approach_param_handle_ = node->add_on_set_parameters_callback(
    [this](const std::vector<rclcpp::Parameter> & params) { return onApproachOptionParameters(params); });
}

rcl_interfaces::msg::SetParametersResult TetraChargingDock::onApproachOptionParameters(
  const std::vector<rclcpp::Parameter> & params)
{
  rcl_interfaces::msg::SetParametersResult result;
  result.successful = true;
  const std::string lost = approach_param_prefix_ + "lost_tag_continue";
  const std::string push = approach_param_prefix_ + "push_until_contact";
  for (const auto & param : params) {
    const std::string & full = param.get_name();
    if (full != lost && full != push) {
      continue;
    }
    if (param.get_type() != rclcpp::ParameterType::PARAMETER_BOOL) {
      result.successful = false;
      result.reason = full + " must be a bool";
      return result;
    }
  }
  for (const auto & param : params) {
    if (param.get_name() == lost) {
      lost_tag_continue_ = param.as_bool();
    } else if (param.get_name() == push) {
      push_until_contact_ = param.as_bool();
    }
  }
  return result;
}

void TetraChargingDock::noteApproachActivity(bool start)
{
  const int64_t now_ns = node_->now().nanoseconds();
  if (start) {
    approach_activity_ns_.store(now_ns);
    return;
  }
  // 목표를 시작할 때의 확인 호출은 지난 접근과 이어지지 않으므로 늘리지 않는다
  const int64_t last_ns = approach_activity_ns_.load();
  if (last_ns != 0 && now_ns - last_ns < kActivityChainNs) {
    approach_activity_ns_.store(now_ns);
  }
}

bool TetraChargingDock::isPushingForContact() const
{
  if (!push_until_contact_.load() || !charge_requires_contact_ || dock_pose_.header.frame_id.empty()) {
    return false;
  }
  const int64_t last_ns = last_refine_ns_.load();
  return last_ns != 0 && node_->now().nanoseconds() - last_ns < kApproachWindowNs;
}

bool TetraChargingDock::dockAxisOffset(double & depth, double & lateral)
{
  try {
    const auto robot = tf2_buffer_->lookupTransform(
      dock_pose_.header.frame_id, base_frame_id_, tf2::TimePointZero);
    const double dock_yaw = tf2::getYaw(dock_pose_.pose.orientation);
    const double dx = robot.transform.translation.x - dock_pose_.pose.position.x;
    const double dy = robot.transform.translation.y - dock_pose_.pose.position.y;
    // 도크 축(도크 자세가 바라보는 방향, 충전기 쪽 +)으로 본 로봇 깊이. 0 이면 도크 자세 깊이, 음수면 아직 앞
    depth = std::cos(dock_yaw) * dx + std::sin(dock_yaw) * dy;
    lateral = -std::sin(dock_yaw) * dx + std::cos(dock_yaw) * dy;
    return true;
  } catch (const tf2::TransformException & ex) {
    RCLCPP_WARN(node_->get_logger(), "Dock axis lookup failed: %s", ex.what());
    return false;
  }
}

bool TetraChargingDock::isPushLimitReached()
{
  double depth = 0.0;
  double lateral = 0.0;
  if (!dockAxisOffset(depth, lateral)) {
    // 자세를 모르면 예전 판정으로 멈춘다 (안 보이는 채로 계속 밀지 않게)
    return docked_by_depth_ ? isDockDepthReached() : SimpleChargingDock::isDocked();
  }
  if (pushLimitReached(depth, lateral, push_until_contact_max_, kPushLateralWindow)) {
    RCLCPP_WARN(
      node_->get_logger(),
      "No charging contact %.3f m past the dock pose (limit %.2f m, %.3f m off the axis), stopping to wait for charge",
      depth, push_until_contact_max_, lateral);
    return true;
  }
  if (depth >= -docking_threshold_ && !push_logged_.exchange(true)) {
    RCLCPP_INFO(
      node_->get_logger(),
      "Dock pose reached without charging contact, pushing on until contact (up to %.2f m past it)",
      push_until_contact_max_);
  }
  return false;
}

}  // namespace tetra_docking
