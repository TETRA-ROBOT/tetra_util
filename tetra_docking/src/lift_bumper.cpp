// 범퍼 접촉 도킹 (작업대 도크): 충전 도크 bumper_contact.cpp 와 같은 판단 (bumper_contact.hpp).
// 작업대는 충전 신호가 없어 예전에는 자세(docking_threshold)·포트 깊이로만 멈췄다. 등록 자세가 몇 cm 틀리면 작업대 앞에 섰다.
// 관제가 작업대 위치 설정(dock_detection_config.bumper_contact)으로 목표 직전에 <plugin>.bumper_as_contact 를 넣는다.
// 작업대 도크에는 충전 도크의 bumper_guard 가 없어, 도크 앞 범위 밖에서 눌리면 여기서 바로 905 로 멈춘다.
#include "tetra_docking/tetra_lift_dock.hpp"
#include "opennav_docking_core/docking_exceptions.hpp"
#include "tetra_docking/heading_priority.hpp"
#include "nav2_util/node_utils.hpp"

#include <angles/angles.h>
#include <tf2/utils.h>

namespace tetra_docking
{

bool TetraLiftDock::getRefinedPose(geometry_msgs::msg::PoseStamped & pose, std::string id)
{
  bumper_contact_logged_ = false;
  // 도킹을 시작했다: 관제가 알려 준 언도킹 자리는 끝났다 (lift_pocket_stand.cpp)
  assume_docked_ = false;
  stopIfPressedEarly();
  const bool found = refineLiftPose(pose, id);
  if (found) {
    // 범퍼 접촉 판단의 기준은 옮기기 전 도크 자세다 (깊이·옆 오차를 그대로 잰다)
    bumper_contact_.rememberReference(pose);
    shapeMarkerFinalApproach(pose);
  }
  return found;
}

// 범퍼 판정 때 base 가 잰 뒤 벽에서 얼마인지 (벽 법선 방향). 마커 깊이는 도킹마다 몇 cm 씩 달라
// (실기 H 2026-12-22: 15:49 도크 자세 1.3 cm 앞에서 눌림, 16:47 같은 자리를 5 cm 지나도 안 눌림) 벽 기준 깊이를 잡을 실측값으로 남긴다
void TetraLiftDock::logWallDistance(const char * what)
{
  if (!wall_yaw_locked_ || registered_yaw_frame_.empty()) {
    return;
  }
  PocketPose robot;
  if (!lookupPose2d(registered_yaw_frame_, base_frame_id_, robot)) {
    return;
  }
  const double c = std::cos(wall_point_fixed_.yaw);
  const double s = std::sin(wall_point_fixed_.yaw);
  const double dx = wall_point_fixed_.x - robot.x;
  const double dy = wall_point_fixed_.y - robot.y;
  RCLCPP_INFO(
    node_->get_logger(), "Lift dock: bumper %s with base %.3f m from the measured back wall (footprint front %.3f m)",
    what, c * dx + s * dy, footprint_.front);
}

void TetraLiftDock::configureMarkerHeadingPriority(
  const rclcpp_lifecycle::LifecycleNode::SharedPtr & node, const std::string & name)
{
  nav2_util::declare_parameter_if_not_declared(node, name + ".marker_heading_priority_near", rclcpp::ParameterValue(0.0));
  nav2_util::declare_parameter_if_not_declared(node, name + ".marker_heading_priority_far", rclcpp::ParameterValue(0.0));
  node->get_parameter(name + ".marker_heading_priority_near", marker_heading_priority_near_);
  node->get_parameter(name + ".marker_heading_priority_far", marker_heading_priority_far_);
}

// 고정한 마커 도크 자세로 들어가는 마지막 구간만 (heading_priority.hpp). 실기 H 2026-12-22 15:49: 축에서 0.5 cm 옆으로 범퍼에 닿았지만
// graceful 제어기가 그 오차를 끝에서 몇 도 꺾음으로 바꿔 삐딱하게 섰다. 남은 옆 오차는 그대로 두고 곧게 들어간다
void TetraLiftDock::shapeMarkerFinalApproach(geometry_msgs::msg::PoseStamped & pose)
{
  if (!marker_locked_ || !isMarkerSource(detectionSource()) || marker_heading_priority_far_ <= marker_heading_priority_near_) {
    return;
  }
  PocketPose robot;
  if (!lookupPose2d(pose.header.frame_id, base_frame_id_, robot)) {
    return;
  }
  const auto shift = shiftTowardRobotLateral(
    pose.pose.position.x, pose.pose.position.y, tf2::getYaw(pose.pose.orientation), robot.x, robot.y,
    marker_heading_priority_near_, marker_heading_priority_far_);
  if (shift.weight > 0.0) {
    RCLCPP_INFO_THROTTLE(
      node_->get_logger(), *node_->get_clock(), 1000,
      "Lift dock: %.3f m before the dock pose, %.3f m off the axis, heading %.1f deg off; going straight (weight %.2f)",
      shift.remaining, shift.lateral, angles::to_degrees(angles::shortest_angular_distance(tf2::getYaw(pose.pose.orientation), robot.yaw)),
      shift.weight);
  }
}

void TetraLiftDock::stopIfPressedEarly()
{
  if (!bumper_contact_.enabled() || bumper_contact_.evaluate() != BumperContactDecision::kPressedEarly) {
    return;
  }
  stop_pub_->publish(geometry_msgs::msg::Twist());
  RCLCPP_ERROR(
    node_->get_logger(), "Bumper pressed %.3f m before the workstation dock pose (window %.3f m), stopping docking",
    -bumper_contact_.lastAxis().depth, bumper_contact_.params().window);
  throw opennav_docking_core::FailedToControl("Bumper pressed before the dock");
}

bool TetraLiftDock::isDockedByBumper()
{
  switch (bumper_contact_.evaluate()) {
    case BumperContactDecision::kDocked:
      stop_pub_->publish(geometry_msgs::msg::Twist());
      if (!bumper_contact_logged_.exchange(true)) {
        RCLCPP_INFO(
          node_->get_logger(), "Workstation bumper pressed %.3f m from the dock pose (lateral %.3f m): docked",
          bumper_contact_.lastAxis().depth, bumper_contact_.lastAxis().lateral);
        logWallDistance("pressed");
      }
      return true;
    case BumperContactDecision::kOvershot:
      stop_pub_->publish(geometry_msgs::msg::Twist());
      RCLCPP_ERROR(
        node_->get_logger(), "Bumper not pressed %.3f m past the workstation dock pose (limit %.3f m), stopping docking",
        bumper_contact_.lastAxis().depth, bumper_contact_.params().overtravel);
      logWallDistance("not pressed");
      throw opennav_docking_core::FailedToControl("Dock bumper not pressed past the dock pose");
    default:
      return false;
  }
}

}  // namespace tetra_docking
