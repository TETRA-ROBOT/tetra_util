// 접점이 붙었다 끊기면 다시 앉히기 (충전 도크): 접근 중 접점이 한 번 붙었는데 접점 기다림(waitForCharge) 동안 끊겨 있으면
// 도킹 방향으로 아주 천천히(contact_reseat_speed) 처음 접점 자리에서 contact_reseat_max 까지 더 들어가고, 접점이 돌아오면 바로 선다.
//
// 실기 M 2026-12-17·12-21·12-22: "Made contact" 다음 5 초 뒤 "Timed out waiting for charge" 가 여러 번 나왔고, 재시도에서 접점이
// 붙으면 4 초 안에 충전이 시작됐다(사람이 조그로 조금 밀어 넣은 적도 있다). 접점 정지(contact_stop.cpp)가 접점 가장자리에서
// 바로 0 을 내, 로봇이 접점이 닿았다 떨어지는 자리에 서는 것으로 본다. 밀어 넣기(push_until_contact)는 접점 없이 자세에 닿은
// 때만 돌아 이 경우를 다루지 못했다.
//
// 어디서 모나: contact_settle.cpp 와 같이 waitForCharge 의 isCharging 이 주기마다 한 걸음씩 몬다. 도킹 서버는 그동안 속도를 내지 않는다.
// 멈추는 것: 접점이 돌아옴(0 을 내고 충전으로 본다), contact_reseat_max 를 넘음, 도킹 방향 범퍼 눌림, isCharging 이 0.2 s 넘게 안 불림.
// 도킹 목표가 끝나면(시간 초과·취소) 휠 드라이버 cmd_vel_timeout(0.5 s) 동안 마지막 명령이 남아도 1 cm 아래다.
#include "tetra_docking/tetra_charging_dock.hpp"

#include <algorithm>
#include <cmath>

#include "nav2_util/node_utils.hpp"
#include "tetra_docking/backward_fix_option.hpp"

namespace tetra_docking
{

namespace
{
// contact_settle.cpp 와 같은 값: 이보다 오래 isCharging 이 안 불렸으면 그 도킹은 끝났다
constexpr int64_t kReseatAbandonNs = 200000000;
constexpr int64_t kReseatBumperFreshNs = 500000000;
}  // namespace

void TetraChargingDock::configureContactReseat(
  const rclcpp_lifecycle::LifecycleNode::SharedPtr & node, const std::string & name)
{
  nav2_util::declare_parameter_if_not_declared(node, name + ".contact_reseat", rclcpp::ParameterValue(true));
  nav2_util::declare_parameter_if_not_declared(node, name + ".contact_reseat_speed", rclcpp::ParameterValue(0.015));
  nav2_util::declare_parameter_if_not_declared(node, name + ".contact_reseat_max", rclcpp::ParameterValue(0.03));
  contact_reseat_ = node->get_parameter(name + ".contact_reseat").as_bool();
  reseat_speed_ = std::clamp(node->get_parameter(name + ".contact_reseat_speed").as_double(), 0.005, 0.03);
  reseat_max_ = std::clamp(node->get_parameter(name + ".contact_reseat_max").as_double(), 0.0, 0.05);
  // 도킹 서버 값: 뒤로 도킹(M)이면 들어가는 방향이 후진이다
  bool backwards = false;
  if (node->has_parameter("dock_backwards")) {
    node->get_parameter("dock_backwards", backwards);
  }
  reseat_sign_ = backwards ? -1.0 : 1.0;
  // Nav2 를 후진 도킹을 고친 판으로 올리면 꺼져야 한다 (backward_projection.hpp). YAML 에 적지 않으면 설치된 판을 보고 정한다
  jazzy_backward_fix_ = backwards && resolveBackwardFix(node, name + ".jazzy_backward_fix");
}

void TetraChargingDock::resetContactReseat()
{
  reseat_refine_ns_ = 0;
  reseat_moving_ = false;
  reseat_logged_ = false;
}

// 접근 중 접점이 처음 붙은 자리를 이번 접근(마지막 getRefinedPose 시각)마다 한 번 기억한다. isDocked 에서 부른다
void TetraChargingDock::noteFirstContact()
{
  const int64_t refine_ns = last_refine_ns_.load();
  if (!contact_reseat_ || refine_ns == 0 || refine_ns == reseat_refine_ns_ || !isApproachCoasting()) {
    return;
  }
  if (!lookupSettlePose(reseat_x0_, reseat_y0_, reseat_yaw0_)) {
    return;
  }
  reseat_refine_ns_ = refine_ns;
  contact_memory_.note(node_->now().nanoseconds());
  reseat_moving_ = false;
  reseat_logged_ = false;
  reseat_last_step_ns_ = 0;
}

void TetraChargingDock::stopReseat(const char * why)
{
  if (!reseat_moving_) {
    return;
  }
  publishSettleSpeed(0.0);
  reseat_moving_ = false;
  RCLCPP_INFO(node_->get_logger(), "Contact re-seat stopped: %s", why);
}

// isCharging 맨 앞에서 부른다: 새 도킹이면 지난 도킹의 첫 접점 자리를 잊는다 (까닭은 contact_memory.hpp)
void TetraChargingDock::forgetLastDockingContact()
{
  if (contact_memory_.isStale(node_->now().nanoseconds())) {
    resetContactReseat();
  }
}

// isCharging 마다 한 걸음. 접점이 있으면 서고, 없으면 처음 접점 자리에서 reseat_max_ 까지 천천히 들어간다
void TetraChargingDock::reseatAfterContactLoss()
{
  const int64_t now_ns = node_->now().nanoseconds();
  // 이번 접근에서 접점이 붙은 적이 없거나(지난 도킹 기억) 접근이 바뀌었으면 하지 않는다
  if (!contact_reseat_ || reseat_refine_ns_ == 0 || reseat_refine_ns_ != last_refine_ns_.load()) {
    return;
  }
  if (reseat_moving_ && now_ns - reseat_last_step_ns_ > kReseatAbandonNs) {
    reseat_moving_ = false;  // 도킹이 끝났다. 서버가 이미 0 을 냈다
  }
  reseat_last_step_ns_ = now_ns;
  if (current_docking_status_ >= contact_status_val_) {
    stopReseat("charging contact is back");
    return;
  }
  const bool bumper_fresh = now_ns - bumper_last_msg_ns_.load() <= kReseatBumperFreshNs;
  if (bumper_fresh && (bumper_last_data_.load() & bumper_mask_) != 0) {
    stopReseat("bumper pressed");
    return;
  }
  double x = 0.0, y = 0.0, yaw = 0.0;
  if (!lookupSettlePose(x, y, yaw)) {
    stopReseat("pose unknown");
    return;
  }
  // 처음 접점 자리의 앞 방향으로 잰 이동에 들어가는 방향 부호를 곱한다 (뒤로 도킹이면 후진이 +)
  const double into = reseat_sign_ * (std::cos(reseat_yaw0_) * (x - reseat_x0_) + std::sin(reseat_yaw0_) * (y - reseat_y0_));
  if (into >= reseat_max_) {
    stopReseat("reached the re-seat limit");
    return;
  }
  if (!reseat_logged_) {
    reseat_logged_ = true;
    RCLCPP_INFO(
      node_->get_logger(),
      "Charging contact dropped after touching, creeping %.3f m/s into the dock (up to %.0f mm past the first contact)",
      reseat_speed_, reseat_max_ * 1000.0);
  }
  reseat_moving_ = true;
  publishSettleSpeed(reseat_sign_ * reseat_speed_);
}

}  // namespace tetra_docking
