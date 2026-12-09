// 접점 뒤 범퍼 풀기 (충전 도크): 충전 접점이 붙은 뒤 도킹 방향 범퍼가 눌려 있으면 접점은 둔 채 범퍼가 풀릴 때까지 천천히 물러난다.
// contact_stop.cpp 가 접점 즉시 0 을 내도 바퀴가 1~2 cm 더 굴러 범퍼가 눌린 채 섰고(실기 H 2026-12), 웹에 범퍼 경고·LED 보라가 떴다.
//
// 어디서 모나: Jazzy 도킹 서버는 isDocked(접점) 뒤 waitForCharge 에서 controller_frequency 로 isCharging 만 부르고 속도를 내지 않는다.
// 그래서 isCharging 이 그 주기마다 한 걸음씩 몰고, 끝날 때까지 "아직 충전 아님"을 돌려준다. 끝나면 접점이 있을 때 충전이다.
// - 취소·선점이면 도킹 서버가 isCharging 을 더 부르지 않고 0 속도를 낸다. 0.2 s 넘게 안 불리면 다음 호출에서 그만둔다 (움직이지 않음)
// - 비상정지는 구동 보드·휠 드라이버가 막는다 (EmergencyHold). 휠 드라이버는 눌린 범퍼 쪽 명령을 막고 반대쪽(물러나기)은 허용한다
// - 상한: contact_backoff_max(3 cm), contact_backoff_timeout(4 s, wait_charge_timeout 보다 짧게), 되돌아가기는 처음 자리까지
// 관제 API 가 아니라 여기 둔 까닭: API 가 도킹 성공 뒤에 몰면 그 사이 도킹 서버가 성공을 알리고 관제는 범퍼 경고를 먼저 띄우며,
// 속도 경로·취소를 따로 맞춰야 한다. 여기서는 도킹 목표가 끝나기 전에 끝나 성공은 범퍼가 풀린 상태로만 알린다
#include "tetra_docking/tetra_charging_dock.hpp"

#include <algorithm>
#include <cmath>

#include "nav2_util/node_utils.hpp"

namespace tetra_docking
{

namespace
{
// 도킹 서버가 이보다 오래 isCharging 을 부르지 않았으면 그 도킹은 끝났다 (50 Hz 면 20 ms 마다)
constexpr int64_t kSettleAbandonNs = 200000000;
constexpr int64_t kBumperFreshNs = 500000000;
}  // namespace

void TetraChargingDock::configureContactSettle(
  const rclcpp_lifecycle::LifecycleNode::SharedPtr & node, const std::string & name)
{
  ContactSettleParams params;
  nav2_util::declare_parameter_if_not_declared(node, name + ".contact_backoff", rclcpp::ParameterValue(false));
  nav2_util::declare_parameter_if_not_declared(node, name + ".contact_backoff_speed", rclcpp::ParameterValue(params.speed));
  nav2_util::declare_parameter_if_not_declared(node, name + ".contact_backoff_max", rclcpp::ParameterValue(params.max_backoff));
  nav2_util::declare_parameter_if_not_declared(node, name + ".contact_backoff_timeout", rclcpp::ParameterValue(params.timeout));
  // 물러난 거리를 잴 프레임. map 은 AMCL 보정으로 튈 수 있다
  nav2_util::declare_parameter_if_not_declared(node, name + ".contact_backoff_frame", rclcpp::ParameterValue(std::string("odom")));
  contact_backoff_ = node->get_parameter(name + ".contact_backoff").as_bool();
  params.speed = std::clamp(node->get_parameter(name + ".contact_backoff_speed").as_double(), 0.01, 0.05);
  params.max_backoff = std::clamp(node->get_parameter(name + ".contact_backoff_max").as_double(), 0.0, 0.05);
  params.timeout = std::clamp(node->get_parameter(name + ".contact_backoff_timeout").as_double(), 1.0, 10.0);
  settle_frame_ = node->get_parameter(name + ".contact_backoff_frame").as_string();
  settle_.setParams(params);
  settle_sign_ = awayFromBumperSign(bumper_mask_);
  if (contact_backoff_ && (bumper_topic_.empty() || settle_sign_ == 0.0)) {
    RCLCPP_WARN(
      node->get_logger(), "%s.contact_backoff needs bumper_topic and a front(1)/rear(8) bumper_mask; staying off", name.c_str());
    contact_backoff_ = false;
  }
}

bool TetraChargingDock::lookupSettlePose(double & x, double & y, double & yaw)
{
  try {
    const auto tf = tf2_buffer_->lookupTransform(settle_frame_, base_frame_id_, tf2::TimePointZero);
    x = tf.transform.translation.x;
    y = tf.transform.translation.y;
    yaw = tf2::getYaw(tf.transform.rotation);
    return true;
  } catch (const tf2::TransformException & ex) {
    RCLCPP_WARN(node_->get_logger(), "Contact back-off pose lookup failed: %s", ex.what());
    return false;
  }
}

void TetraChargingDock::publishSettleSpeed(double linear)
{
  if (!contact_stop_pub_) {
    return;
  }
  geometry_msgs::msg::Twist cmd;
  cmd.linear.x = linear;
  contact_stop_pub_->publish(cmd);
}

// isCharging 마다 한 걸음. @returns 아직 끝나지 않았으면 true (그동안 충전으로 보지 않는다)
bool TetraChargingDock::settleAfterContact()
{
  if (!contact_backoff_) {
    return false;
  }
  const int64_t now_ns = node_->now().nanoseconds();
  if (settle_.active() && now_ns - settle_last_step_ns_ > kSettleAbandonNs) {
    settle_.abort();
    settle_active_ = false;
    RCLCPP_WARN(node_->get_logger(), "Contact back-off abandoned (docking ended or was cancelled)");
  }
  const bool contact = current_docking_status_ >= contact_status_val_;
  if (!settle_.active()) {
    // 이번 접근에서 한 번만, 접근 명령으로 막 구르던 때(contact_stop.cpp 와 같은 창)에만 시작한다.
    // 충전기에 서 있다가 받은 목표의 "이미 충전 중" 확인에서는 움직이지 않는다
    const int64_t refine_ns = last_refine_ns_.load();
    if (!contact || refine_ns == 0 || refine_ns == settle_refine_ns_ || !isApproachCoasting()) {
      return false;
    }
    settle_refine_ns_ = refine_ns;
    if (!lookupSettlePose(settle_x0_, settle_y0_, settle_yaw0_)) {
      return false;
    }
    settle_start_ns_ = now_ns;
    settle_travel_ = 0.0;
    settle_.start(0.0);
    settle_active_ = true;
  }
  settle_last_step_ns_ = now_ns;

  ContactSettleInput in;
  in.t = static_cast<double>(now_ns - settle_start_ns_) / 1e9;
  in.contact = contact;
  in.bumper_fresh = now_ns - bumper_last_msg_ns_.load() <= kBumperFreshNs;
  in.bumper_pressed = in.bumper_fresh && (bumper_last_data_.load() & bumper_mask_) != 0;
  double x = 0.0, y = 0.0, yaw = 0.0;
  if (!lookupSettlePose(x, y, yaw)) {
    settle_.abort();
    settle_active_ = false;
    publishSettleSpeed(0.0);
    return false;
  }
  // 시작 자세의 앞 방향으로 본 이동량에 범퍼 반대 방향 부호를 곱한다 (앞 범퍼면 후진이 +)
  settle_travel_ = settle_sign_ * (std::cos(settle_yaw0_) * (x - settle_x0_) + std::sin(settle_yaw0_) * (y - settle_y0_));
  in.travel = settle_travel_;

  const ContactSettleOutput out = settle_.step(in);
  publishSettleSpeed(settle_sign_ * out.speed_away);
  if (!out.done) {
    return true;
  }
  settle_active_ = false;
  if (out.result == SettleResult::kNotPressed) {
    return false;
  }
  RCLCPP_INFO(
    node_->get_logger(), "Contact back-off finished: %s (moved %.1f mm away, %.2f s, docking_status %d)",
    settleResultName(out.result), settle_travel_ * 1000.0, in.t, current_docking_status_.load());
  return false;
}

}  // namespace tetra_docking
