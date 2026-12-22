// 범퍼 접촉 도킹 (작업대 도크): 충전 도크 bumper_contact.cpp 와 같은 판단 (bumper_contact.hpp).
// 작업대는 충전 신호가 없어 예전에는 자세(docking_threshold)·포트 깊이로만 멈췄다. 등록 자세가 몇 cm 틀리면 작업대 앞에 섰다.
// 관제가 작업대 위치 설정(dock_detection_config.bumper_contact)으로 목표 직전에 <plugin>.bumper_as_contact 를 넣는다.
// 작업대 도크에는 충전 도크의 bumper_guard 가 없어, 도크 앞 범위 밖에서 눌리면 여기서 바로 905 로 멈춘다.
#include "tetra_docking/tetra_lift_dock.hpp"
#include "opennav_docking_core/docking_exceptions.hpp"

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
    bumper_contact_.rememberReference(pose);
  }
  return found;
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
      }
      return true;
    case BumperContactDecision::kOvershot:
      stop_pub_->publish(geometry_msgs::msg::Twist());
      RCLCPP_ERROR(
        node_->get_logger(), "Bumper not pressed %.3f m past the workstation dock pose (limit %.3f m), stopping docking",
        bumper_contact_.lastAxis().depth, bumper_contact_.params().overtravel);
      throw opennav_docking_core::FailedToControl("Dock bumper not pressed past the dock pose");
    default:
      return false;
  }
}

}  // namespace tetra_docking
