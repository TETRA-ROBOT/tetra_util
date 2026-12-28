// 충전 접점 유지 확인 (충전 도크): 접점이 contact_hold_time 동안 이어져야 도킹 성공으로 끝낸다 (계산·까닭은 contact_hold.hpp).
// 도킹 서버는 waitForCharge 에서 isCharging 이 참이 되기를 기다린다. 그동안 거짓을 돌려주면 도킹 목표가 끝나지 않아,
// 접점이 끊겼을 때 다시 앉히기(contact_reseat.cpp)와 서버의 재시도(max_retries)가 그대로 돈다.
#include "tetra_docking/tetra_charging_dock.hpp"

#include <algorithm>

#include "nav2_util/node_utils.hpp"

namespace tetra_docking
{

namespace
{
constexpr double kMaxHold = 10.0;
}  // namespace

void TetraChargingDock::configureContactHold(
  const rclcpp_lifecycle::LifecycleNode::SharedPtr & node, const std::string & name)
{
  // 기본 0(끔): wait_charge_timeout 을 같이 늘리지 않은 설정(시뮬레이션 등)이 갑자기 실패하지 않게 모델 YAML 에서 켠다
  nav2_util::declare_parameter_if_not_declared(node, name + ".contact_hold_time", rclcpp::ParameterValue(0.0));
  const double wanted = std::clamp(node->get_parameter(name + ".contact_hold_time").as_double(), 0.0, kMaxHold);
  double wait_charge_timeout = 0.0;
  if (node->has_parameter("wait_charge_timeout")) {
    node->get_parameter("wait_charge_timeout", wait_charge_timeout);
  }
  ContactHoldParams params;
  params.hold = fitHoldToTimeout(wanted, wait_charge_timeout);
  if (params.hold < wanted) {
    RCLCPP_WARN(
      node->get_logger(), "%s.contact_hold_time %.1f s does not fit in wait_charge_timeout %.1f s, using %.1f s",
      name.c_str(), wanted, wait_charge_timeout, params.hold);
  }
  contact_hold_.setParams(params);
}

// isCharging 마다. @returns 접점이 정한 시간만큼 이어졌으면 true
bool TetraChargingDock::isContactHeld()
{
  const bool was_counting = contact_hold_.counting();
  const double held_before = contact_hold_.held();
  const bool held = contact_hold_.step(
    static_cast<double>(node_->now().nanoseconds()) / 1e9, current_docking_status_ >= contact_status_val_);
  if (contact_hold_.params().hold > 0.0) {
    if (held) {
      RCLCPP_INFO(node_->get_logger(), "Charging contact held for %.1f s", contact_hold_.held());
    } else if (was_counting && !contact_hold_.counting()) {
      RCLCPP_WARN(
        node_->get_logger(), "Charging contact dropped after %.1f s (needs %.1f s), docking is not finished yet",
        held_before, contact_hold_.params().hold);
    }
  }
  return held;
}

}  // namespace tetra_docking
