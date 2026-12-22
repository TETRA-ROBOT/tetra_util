// 계속 진입(lost_tag_continue) 중 마커를 놓쳤을 때: 멈춰서 다시 보고, 그래도 안 보이면 천천히 접점 신호까지 들어간다.
//
// 사용자 2026-12-22: "처음 도킹할 때 마커가 있었다는 건 충전 스테이션이 그 자리에 있다는 이야기다. 도킹하다 안 보이는 건
// 빛 때문일 수 있고, 마커가 카메라 화면보다 커서일 수 있다." 그래서 놓쳤다고 접근을 버리지 않는다.
//  1) 서서 다시 보기: 놓칠 때마다 한 번(도킹마다 kLostTagPausesPerDocking 번까지) 0 속도로 서서 kLostTagPauseSeconds 동안
//     태그 TF 를 다시 본다. 움직이며 흔들린 영상·잠깐의 반사는 서 있으면 다시 잡히는 일이 많다. 보이면 평소처럼 검출로 들어간다.
//     도크 바로 앞(blind_approach_distance 안)은 마커가 너무 가까워 원래 안 보이는 구간이라 서지 않는다.
//  2) 천천히 들어가기: 마지막 검출 도크 자세의 축 위, 로봇에서 kLostTagCreepLead 앞에 제어 목표를 둔다.
//     graceful 제어기는 남은 거리에 비례해 속도를 내므로(도킹 서버가 목표를 0.25 m 더 밀어도) 약 0.04 m/s 로 간다.
//     도크 자세를 지나서는 push_until_contact 가 접점 신호까지(최대 push_until_contact_max) 민다.
//
// 서는 동안은 getRefinedPose 안에서 기다린다 (lift_pocket_wait.cpp 와 같은 까닭: false 를 돌려주면 도킹 서버가 904 로 끝낸다).
// 그 사이 도킹 서버는 취소를 보지 못하지만 로봇은 서 있고, 길어야 kLostTagPauseSeconds 뒤에 처리된다.
#include "tetra_docking/tetra_charging_dock.hpp"

#include <chrono>
#include <cmath>
#include <thread>

#include "tetra_docking/tag_search_plan.hpp"

namespace tetra_docking
{

namespace
{
constexpr auto kPausePollPeriod = std::chrono::milliseconds(50);
}  // namespace

bool TetraChargingDock::isTagDetectionFresh() const
{
  return detected_dock_pose_.header.frame_id.size() > 0 &&
         node_->now() - rclcpp::Time(detected_dock_pose_.header.stamp) <=
         rclcpp::Duration::from_seconds(external_detection_timeout_);
}

bool TetraChargingDock::lastDockAxisOffset(double & depth, double & lateral)
{
  if (last_detected_dock_pose_.header.frame_id.empty()) {
    return false;
  }
  try {
    const auto robot = tf2_buffer_->lookupTransform(
      last_detected_dock_pose_.header.frame_id, base_frame_id_, tf2::TimePointZero);
    const double yaw = tf2::getYaw(last_detected_dock_pose_.pose.orientation);
    const double dx = robot.transform.translation.x - last_detected_dock_pose_.pose.position.x;
    const double dy = robot.transform.translation.y - last_detected_dock_pose_.pose.position.y;
    depth = std::cos(yaw) * dx + std::sin(yaw) * dy;
    lateral = -std::sin(yaw) * dx + std::cos(yaw) * dy;
    return true;
  } catch (const tf2::TransformException & ex) {
    RCLCPP_WARN(node_->get_logger(), "Lost tag pose lookup failed: %s", ex.what());
    return false;
  }
}

void TetraChargingDock::resetLostTagRecovery()
{
  lost_tag_pauses_ = 0;
  lost_tag_paused_for_ns_ = -1;
}

bool TetraChargingDock::pauseForLostTag(const std::string & tag_frame)
{
  double depth = 0.0;
  double lateral = 0.0;
  if (!lost_tag_continue_.load() || tag_frame.empty() || !lastDockAxisOffset(depth, lateral)) {
    return false;
  }
  const double remaining = std::hypot(depth, lateral);
  const int64_t loss_ns = last_detection_time_.nanoseconds();
  if (!shouldPauseForLostTag(lost_tag_pauses_, lost_tag_paused_for_ns_ == loss_ns, remaining, blind_approach_distance_)) {
    return false;
  }
  lost_tag_paused_for_ns_ = loss_ns;
  ++lost_tag_pauses_;
  RCLCPP_INFO(
    node_->get_logger(), "Dock tag lost %.2f m before the dock, stopping to look again (%d/%d)",
    remaining, lost_tag_pauses_, kLostTagPausesPerDocking);
  const auto deadline = std::chrono::steady_clock::now() +
    std::chrono::duration_cast<std::chrono::steady_clock::duration>(std::chrono::duration<double>(kLostTagPauseSeconds));
  while (rclcpp::ok() && std::chrono::steady_clock::now() < deadline) {
    publishSettleSpeed(0.0);
    // 서 있는 동안도 접근 중이다 (접점 정지·밀어 넣기·재시도 판단이 마지막 getRefinedPose 시각을 본다)
    last_refine_ns_.store(node_->now().nanoseconds());
    noteApproachActivity(true);
    updateDetectionFromTagTf(tag_frame);
    if (isTagDetectionFresh()) {
      RCLCPP_INFO(node_->get_logger(), "Dock tag seen again while standing, continuing the approach");
      return true;
    }
    std::this_thread::sleep_for(kPausePollPeriod);
  }
  RCLCPP_INFO(
    node_->get_logger(),
    "Dock tag still not visible, creeping slowly toward its last position until charging contact");
  return false;
}

void TetraChargingDock::creepTowardLastDock(geometry_msgs::msg::PoseStamped & pose)
{
  pose = last_detected_dock_pose_;
  double depth = 0.0;
  double lateral = 0.0;
  if (!lastDockAxisOffset(depth, lateral)) {
    return;
  }
  const double target = creepTargetDepth(depth, kLostTagCreepLead);
  const double yaw = tf2::getYaw(last_detected_dock_pose_.pose.orientation);
  pose.pose.position.x += std::cos(yaw) * target;
  pose.pose.position.y += std::sin(yaw) * target;
}

}  // namespace tetra_docking
