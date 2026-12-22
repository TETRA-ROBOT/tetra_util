// 도킹이 끝난 뒤 리프트 포트 안에 서 있는지 (TetraLiftDock, detection_source: lidar). 판단은 pocket_stage.hpp
//
// Jazzy UndockRobot 은 먼저 isDocked 를 보고 아니면 움직이지 않는다("Robot is not in the dock, no need to undock").
// 포트 깊이 판정(isDockedInPocket)은 도킹 중(getRefinedPose 가 막 불린 때)에만 맞아, 다리 사이에서 실패했거나 도착 뒤 시간이
// 지나면 관제의 언도킹 버튼·출발 전 후진이 듣지 않고 로봇이 포트 안에 남았다 (실기 M 2026-12-16).
#include "tetra_docking/tetra_lift_dock.hpp"

#include <chrono>
#include <cmath>

#include "tetra_docking/pocket_stage.hpp"

namespace tetra_docking
{

namespace
{
// lift_pocket.cpp kNewSessionGap 과 같은 값: getRefinedPose 가 이보다 최근에 불렸으면 도킹 중이다
constexpr double kDockingSessionGap = 2.0;
// 관제가 알려 준 언도킹에서 처음 자리에서 이만큼 물러나면 더는 도크 안으로 보지 않는다 (m). staging(1.4 m)보다 훨씬 짧다
constexpr double kAssumeRadius = 0.3;
// 관제가 알린 뒤 UndockRobot 이 isDocked 를 물을 때까지 (관제는 알리고 바로 보낸다)
constexpr std::chrono::seconds kAssumeArmTime{5};
// 언도킹 한 번이 끝날 시간 (관제 MAX_UNDOCKING_TIME_S 40 s + 여유)
constexpr std::chrono::seconds kAssumeUndockTime{45};
}  // namespace

// 도킹 중이 아닐 때(UndockRobot) 기억한 포트 안에 몸이 들어가 있으면 도크에 있는 것으로 본다 (pocket_stage.hpp).
// 도킹이 다리 사이에서 실패했거나 도착 뒤 시간이 지나도 관제의 언도킹으로 곧게 후진해 나올 수 있게
bool TetraLiftDock::standingInPocket()
{
  if (!pocket_valid_ || (node_->now() - last_pocket_refine_).seconds() <= kDockingSessionGap) {
    return false;
  }
  PocketPose robot_in_fixed;
  if (!lookupPose2d(pocket_frame_, base_frame_id_, robot_in_fixed)) {
    return false;
  }
  const PocketPose robot_in_pocket = composePose(invertPose(pocket_in_fixed_), robot_in_fixed);
  if (!robotInsidePocket(robot_in_pocket, footprint_, pocket_params_.inner_width, pocket_params_.leg_length)) {
    return false;
  }
  RCLCPP_INFO(
    node_->get_logger(), "Robot stands in the lift port (depth %.3f m, %.3f m off the axis); backing out along its axis",
    robot_in_pocket.x, robot_in_pocket.y);
  return true;
}

// 관제가 언도킹 직전에 <dock>.assume_docked 를 켜면, 처음 물은 자리에서 kAssumeRadius 안에 있는 동안 도크에 있는 것으로 본다.
// 실기 H 2026-12-22: 관제를 재시작한 뒤 작업대 다리 사이에 선 로봇은 도킹 기억이 없어 관제가 Nav2 BackUp 으로 빼려 했고,
// 다리가 외곽과 같은 costmap 칸에 찍혀 "Collision Ahead" 로 움직이지 않았다. UndockRobot 은 isDocked 가 거짓이면 움직이지 않는다.
// 다른 검출 방식·기억과 상관없다. 리프트 CN 은 보내지 않는다 (isDocked 가 그 전에 돌아간다). 도킹을 시작하면 꺼진다 (getRefinedPose)
bool TetraLiftDock::standingByRequest()
{
  if (!assume_docked_) {
    return false;
  }
  PocketPose robot;
  if (!lookupPose2d(pocket_frame_, base_frame_id_, robot)) {
    return false;
  }
  std::lock_guard<std::mutex> lock(assume_mutex_);
  // 남은 표시로 다음 DockRobot 이 "이미 도크에 있음"으로 끝나지 않게 시간을 둔다:
  // 알린 뒤 kAssumeArmTime 안에 언도킹이 시작되지 않았거나, 시작하고 kAssumeUndockTime 이 지나면 잊는다
  const auto now = std::chrono::steady_clock::now();
  if ((!assume_origin_valid_ && now - assume_set_at_ > kAssumeArmTime) ||
    (assume_origin_valid_ && now - assume_started_at_ > kAssumeUndockTime))
  {
    assume_docked_ = false;
    assume_origin_valid_ = false;
    return false;
  }
  if (!assume_origin_valid_) {
    assume_origin_ = robot;
    assume_origin_valid_ = true;
    assume_started_at_ = now;
    RCLCPP_INFO(node_->get_logger(), "Control service says the robot stands in the workstation; backing out along its heading");
    return true;
  }
  if (std::hypot(robot.x - assume_origin_.x, robot.y - assume_origin_.y) > kAssumeRadius) {
    // 빠져나오기 시작했다. 다음 언도킹은 다시 알려 줘야 한다
    assume_docked_ = false;
    assume_origin_valid_ = false;
    return false;
  }
  return true;
}

}  // namespace tetra_docking
