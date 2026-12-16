// 도킹이 끝난 뒤 리프트 포트 안에 서 있는지 (TetraLiftDock, detection_source: lidar). 판단은 pocket_stage.hpp
//
// Jazzy UndockRobot 은 먼저 isDocked 를 보고 아니면 움직이지 않는다("Robot is not in the dock, no need to undock").
// 포트 깊이 판정(isDockedInPocket)은 도킹 중(getRefinedPose 가 막 불린 때)에만 맞아, 다리 사이에서 실패했거나 도착 뒤 시간이
// 지나면 관제의 언도킹 버튼·출발 전 후진이 듣지 않고 로봇이 포트 안에 남았다 (실기 M 2026-12-16).
#include "tetra_docking/tetra_lift_dock.hpp"

#include "tetra_docking/pocket_stage.hpp"

namespace tetra_docking
{

namespace
{
// lift_pocket.cpp kNewSessionGap 과 같은 값: getRefinedPose 가 이보다 최근에 불렸으면 도킹 중이다
constexpr double kDockingSessionGap = 2.0;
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

}  // namespace tetra_docking
