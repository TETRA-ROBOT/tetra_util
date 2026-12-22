// 범퍼 접촉 도킹 (충전 도크): 충전 신호(docking_status)가 오지 않는 충전기는 도킹 방향 범퍼가 눌리는 것을 도착·충전으로 본다.
// 관제가 도킹 위치 설정(dock_detection_config.bumper_contact)으로 목표 직전에 <plugin>.bumper_as_contact 를 넣는다.
// - 도크 자세 bumper_contact_window 앞부터 눌림(bumper_contact_hold 이상)을 도착으로 보고 0 속도를 낸다. 자세 판정(docking_threshold·
//   docked_by_depth)은 쓰지 않는다: 자세에서 멈추면 범퍼까지 닿지 않는다. 접근 속도는 관제가 이 목표만 느리게 넣는다 (dock-bumper-contact.ts)
// - 그보다 앞에서 눌리면 다른 것에 닿은 것이라 예전처럼 bumper_guard.cpp 가 bumper_grace 뒤 905 로 멈춘다
// - 도크 자세를 bumper_contact_overtravel 넘게 지나도 안 눌리면 905 로 멈춘다 (도킹 서버는 목표를 0.25 m 더 안쪽에 둬 계속 민다)
// - 접점 신호가 오면 그것도 도착이다 (예전 판정)
// 휠 드라이버(bumper_stop)는 앞 범퍼가 눌린 동안 전진을 막으므로 눌린 뒤에는 더 밀리지 않는다. 언도킹은 후진이라 막히지 않는다
#include "tetra_docking/tetra_charging_dock.hpp"
#include "opennav_docking_core/docking_exceptions.hpp"
#include "tetra_docking/backward_projection.hpp"

namespace tetra_docking
{

bool TetraChargingDock::getRefinedPose(geometry_msgs::msg::PoseStamped & pose, std::string id)
{
  bumper_contact_logged_ = false;
  const bool found = refineDockPose(pose, id);
  if (found) {
    // 제어 목표(shapeFinalApproach)는 옆으로만 옮겨 도크 축 깊이는 그대로다
    bumper_contact_.rememberReference(pose);
    // 도착·범퍼 판정 기준을 남긴 뒤에 옮긴다: 서버에 주는 제어 목표만 Jazzy 후진 투영 버그를 상쇄한다
    compensateBackwardProjection(
      pose.pose.position.x, pose.pose.position.y, tf2::getYaw(pose.pose.orientation), jazzy_backward_fix_);
  }
  return found;
}

bool TetraChargingDock::isDockedByBumper()
{
  switch (bumper_contact_.evaluate()) {
    case BumperContactDecision::kDocked:
      if (contact_stop_pub_) {
        contact_stop_pub_->publish(geometry_msgs::msg::Twist());
      }
      if (!bumper_contact_logged_.exchange(true)) {
        RCLCPP_INFO(
          node_->get_logger(), "Dock bumper pressed %.3f m from the dock pose (lateral %.3f m): docked",
          bumper_contact_.lastAxis().depth, bumper_contact_.lastAxis().lateral);
      }
      return true;
    case BumperContactDecision::kOvershot:
      if (contact_stop_pub_) {
        contact_stop_pub_->publish(geometry_msgs::msg::Twist());
      }
      RCLCPP_ERROR(
        node_->get_logger(), "Bumper not pressed %.3f m past the dock pose (limit %.3f m), stopping docking",
        bumper_contact_.lastAxis().depth, bumper_contact_.params().overtravel);
      throw opennav_docking_core::FailedToControl("Dock bumper not pressed past the dock pose");
    default:
      return false;
  }
}

}  // namespace tetra_docking
